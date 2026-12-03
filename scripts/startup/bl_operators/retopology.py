# SPDX-License-Identifier: GPL-2.0-or-later
"""Surface drawing tools for the native Retopology mode."""

import bmesh
from bpy.app.handlers import persistent
from math import ceil
from time import monotonic
import bpy
import gpu
import numpy as np
from bpy.props import BoolProperty, CollectionProperty, EnumProperty, FloatProperty, IntProperty, PointerProperty
from bpy.types import Menu, Operator, Panel, PropertyGroup, SpaceView3D
from bpy_extras import view3d_utils
from gpu_extras.batch import batch_for_shader
from mathutils import Vector, geometry
from mathutils.bvhtree import BVHTree
import retopology_geometry as topology
from . import retopology_pen as pen
from . import retopology_strokes as strokes
from . import retopology_patch as patch_tool
from . import retopology_polystrips as strips
from . import retopology_bevel as bevel_tool
from . import retopology_loops as loops
from .retopology_slide import RETOPOLOGY_OT_slide
from .retopology_select import RETOPOLOGY_OT_select_linked_pick, RETOPOLOGY_OT_select_paint
from . import retopology_settings as mesh_settings
from . import retopology_mirror as mirror
from .retopology_cleanup import RETOPOLOGY_OT_cleanup


TOOLS = (
    ("Select", "ops.retopology.select", "Click to select; drag a component to move it on the surface, or drag empty space to box select"),
    ("PolyPen", "ops.retopology.polypen", "Ctrl-click to insert from the selection. Click to select, Shift-click to toggle, drag geometry to move, or drag empty space to box select"),
    ("Contours", "ops.retopology.contours", "Drag across a limb to draw a closed section. Successive sections bridge to the selected ring"),
    ("PolyStrips", "ops.retopology.polystrips", "Drag to draw a strip; Ctrl-wheel changes count, Alt-wheel changes width"),
    ("Strokes", "ops.retopology.strokes", "Ctrl-drag to draw an edge strip or extrude a selected boundary. Ctrl-wheel adjusts the last stroke"),
    ("Patches", "ops.retopology.patches", "Draw patch boundaries, adjust divisions or pattern, and press Enter to create geometry"),
    ("Loops", "ops.retopology.loops", "Click for a centered loop cut, drag to offset, or Ctrl-wheel to change the number of cuts"),
    ("Knife", "ops.retopology.knife", "Click for connected cuts, drag across faces, or Ctrl-click to cut a loop. Esc cancels; Enter or right-click confirms"),
    ("Tweak", "ops.retopology.tweak", "Drag to move nearby points along the surface"),
    ("Relax", "ops.retopology.relax", "Brush over points to even out their spacing on the surface"),
)
_CACHE = {}
_WORLD_TREES = {}
_BRUSH_PIN = ".retopo_brush_pin"  # Point attribute carried through BMesh edits and .blend saves.
_HANDLERS = []
_PEN_CURSOR = None
_TOOL_PREVIEWS = {}
_KNIFE_ANCHORS = {}
_KNIFE_SESSIONS = {}  # Mesh session UID -> rollback guard for the active modal cut.



def clear_knife_anchor(workspace):
    _KNIFE_ANCHORS.pop(workspace.as_pointer(), None)


def knife_anchor(context):
    entry = _KNIFE_ANCHORS.get(context.workspace.as_pointer())
    obj = context.object
    if entry and obj:
        object_id, mesh_id, count, index, co = entry
        mesh = obj.data
        if (obj.session_uid == object_id and mesh.session_uid == mesh_id and
                len(mesh.vertices) == count and mesh.vertices[index].select and mesh.vertices[index].co[:] == co):
            return index
    return None


_PREVIEW = None


def active(context):
    obj = context.active_object
    return obj if obj and obj.mode == 'RETOPOLOGY' else None


def is_retopo(obj):
    return bool(obj and obj.type == 'MESH' and obj.get("_is_retopo_mesh"))


def valid_target(owner, obj):
    return bool(obj and obj.type == 'MESH' and obj != owner and obj.data != owner.data)


class Target:
    def __init__(self, obj):
        self.obj = obj
        self.world = obj.matrix_world.copy()
        self.inverse = self.world.inverted()
        linear = self.world.to_3x3()
        self.reflected = linear.determinant() < 0
        axes = list(linear.col)
        sizes = [v.length for v in axes]
        self.uniform = (max(sizes) - min(sizes) < 1e-6 * max(sizes) and
                        all(abs(axes[i].dot(axes[i - 1])) < 1e-6 * sizes[i] * sizes[i - 1] for i in range(3)))

    def nearest(self, world_point):
        if self.uniform:
            ok, p, normal, _ = self.obj.closest_point_on_mesh(self.inverse @ world_point)
            if ok:
                return self.world @ p, self.inverse.to_3x3().transposed() @ normal
        else:
            # World distance matters for scaled or sheared targets. A nearest
            # point in target-local space can lie on a different face.
            key = self.obj.original.session_uid
            cached = _WORLD_TREES.get(key)
            mesh = self.obj.data
            if cached is None or cached[0] != mesh.original.session_uid or cached[1] != self.world:
                tree = BVHTree.FromPolygons([self.world @ v.co for v in mesh.vertices],
                                            [p.vertices[:] for p in mesh.polygons])
                cached = _WORLD_TREES[key] = (mesh.original.session_uid, self.world.copy(), tree)
            p, normal, _, _ = cached[2].find_nearest(world_point)
            if p is not None:
                return p, -normal if self.reflected else normal
        return None


def mesh_array(elements, attribute, width, dtype):
    values = np.empty((len(elements), width), dtype=dtype)
    elements.foreach_get(attribute, values.ravel())
    return values


class Surface:
    def __init__(self, context, owner=None):
        owner = owner if owner is not None else active(context)
        self.offset = owner.retopology_surface_offset
        self.mirror_clip = mirror.clip_context(owner)
        depsgraph = context.evaluated_depsgraph_get()
        self.matrix = owner.evaluated_get(depsgraph).matrix_world.copy()
        self.inverse = self.matrix.inverted_safe()
        self.region = context.region
        self.view = context.region_data
        self.targets = []
        seen = set()
        visibility = {"view_layer": context.view_layer}
        if context.space_data and context.space_data.type == 'VIEW_3D':
            visibility["viewport"] = context.space_data
        for slot in owner.retopology_targets:
            obj = slot.object
            if not valid_target(owner, obj) or obj in seen or context.view_layer.objects.get(obj.name) != obj:
                continue
            seen.add(obj)
            if not obj.visible_get(**visibility):
                continue
            evaluated = obj.evaluated_get(depsgraph)
            if len(evaluated.data.polygons) and abs(evaluated.matrix_world.to_3x3().determinant()) > 1e-18:
                self.targets.append(Target(evaluated))

    def screen(self, co):
        return view3d_utils.location_3d_to_region_2d(self.region, self.view, self.matrix @ co)

    def ray(self, xy):
        origin = view3d_utils.region_2d_to_origin_3d(self.region, self.view, xy)
        direction = view3d_utils.region_2d_to_vector_3d(self.region, self.view, xy)
        return self.inverse @ origin, self.inverse.to_3x3() @ direction

    def _ray_hit(self, xy):
        origin, direction = self.ray(xy)
        origin = self.matrix @ origin
        direction = self.matrix.to_3x3() @ direction
        nearest = None
        distance = float("inf")
        for target in self.targets:
            ok, local, normal, face = target.obj.ray_cast(target.inverse @ origin, target.inverse.to_3x3() @ direction)
            if ok:
                world = target.world @ local
                d = (world - origin).length_squared
                if d < distance:
                    distance, nearest = d, (target, world, normal, face)
        return nearest

    def pick(self, xy):
        # Section cuts need the actual reference surface, including at nonzero offset.
        result = self._ray_hit(xy)
        return (result[0], self.inverse @ result[1]) if result else None

    def hit(self, xy):
        result = self._ray_hit(xy)
        if result is None:
            return None
        target, world, normal, _ = result
        if self.offset:
            world = world + (target.inverse.to_3x3().transposed() @ normal).normalized() * self.offset
        return self.mirror_clip.point(self.inverse @ world)

    def target_vertex(self, xy, radius=12):
        """Pick a visible evaluated target vertex, then offset along its vertex normal."""
        def face_vertices(sample):
            hit = self._ray_hit(sample)
            if hit is None:
                return []
            target, world, normal, face = hit
            mesh = target.obj.data
            return [(target, mesh.vertices[i]) for i in mesh.polygons[face].vertices
                    if not mesh.vertices[i].hide]

        candidates = face_vertices(xy)
        # Near silhouettes the pointer can miss the mesh altogether.
        if not any((p := self.screen(self.inverse @ (t.world @ v.co))) is not None
                   and (p-xy).length <= radius for t, v in candidates):
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(.7,.7),(-.7,.7),(.7,-.7),(-.7,-.7)):
                candidates.extend(face_vertices(xy + Vector((dx,dy))*radius*.85))
        best = None
        distance = radius
        for target, vertex in candidates:
            world = target.world @ vertex.co
            pixel = self.screen(self.inverse @ world)
            if pixel is None or (d := (pixel-xy).length) > distance:
                continue
            front = self._ray_hit(pixel)
            if front:
                # At an exact corner the ray can hit any incident polygon. Its
                # depth on long orthographic rays is less precise than the vertex.
                same_corner = (front[0] is target and vertex.index in target.obj.data.polygons[front[3]].vertices[:])
                if not same_corner and (front[1]-world).length > max(1e-6, target.obj.dimensions.length*1e-5):
                    continue
            normal = (target.inverse.to_3x3().transposed() @ vertex.normal).normalized()
            best = self.mirror_clip.point(self.inverse @ (world + self.offset*normal))
            distance = d
        return best

    def require_hit(self, xy):
        co = self.hit(xy)
        if co is None:
            raise ValueError("Draw on a visible target mesh")
        return co

    def nearest(self, co):
        world = self.matrix @ co
        candidates = ((target, target.nearest(world)) for target in self.targets)
        return min((item for item in candidates if item[1] is not None),
                   key=lambda item: (item[1][0] - world).length_squared, default=None)

    def project(self, co):
        hit = self.nearest(co)
        if hit is None:
            return co
        world, normal = hit[1]
        if self.offset:
            world = world + normal.normalized() * self.offset
        return self.mirror_clip.point(self.inverse @ world)

    def normal(self, co):
        hit = self.nearest(co)
        return (self.matrix.to_3x3().transposed() @ hit[1][1]).normalized() if hit else Vector((0, 0, 1))

    def on_target(self, co, target):
        if len(self.targets) == 1:
            return True
        hit = self.nearest(co)
        return hit is not None and hit[0] is target

    def visible(self, co):
        if self.offset:
            # Compare the source footpoint with the visible target, not an
            # intentionally raised (or inset) vertex with a zero-offset hit.
            nearest = self.nearest(co)
            if nearest:
                co = self.inverse @ nearest[1][0]
        xy = self.screen(co)
        if xy is None:
            return False
        picked = self.pick(xy)
        if picked is None:
            return True
        target, hit = picked
        tolerance = max(target.obj.dimensions.length * 0.003, 1e-5)
        return (self.matrix.to_3x3() @ (co - hit)).length < tolerance

    def near_vert(self, bm, xy):
        candidates = []
        for v in bm.verts:
            p = self.screen(v.co)
            if p is not None and (p - xy).length < 10 and self.visible(v.co):
                candidates.append(((p - xy).length, v))
        return min(candidates, key=lambda item: item[0])[1] if candidates else None

    def near_edge(self, bm, xy, boundary=False):
        best, picked = 12.0, None
        for e in bm.edges:
            if boundary and len(e.link_faces) >= 2:
                continue
            a, b = (self.screen(v.co) for v in e.verts)
            if a is None or b is None or (b - a).length_squared < 1e-8:
                continue
            t = max(0.0, min(1.0, (xy - a).dot(b - a) / (b - a).length_squared))
            d = (a.lerp(b, t) - xy).length
            if d < best and self.visible(self.project(e.verts[0].co.lerp(e.verts[1].co, t))):
                best, picked = d, (e, t)
        return picked


def draw_topology():
    obj = active(bpy.context)
    if not obj or not bpy.context.space_data.overlay.show_overlays:
        return
    mirror.draw_overlay(bpy.context)
    draw_mesh_topology(obj)
    # Geometry lines deliberately coincide with mesh edges. Draw the draft on
    # top of the cyan mesh overlay, also when the editable mesh is still empty.
    patch_tool.draw_overlay(bpy.context)


def draw_mesh_topology(obj):
    data = _PREVIEW.get("result") if _PREVIEW and _PREVIEW["object"] == obj else None
    key = (obj.data.session_uid, id(data))
    if _CACHE.get("key") != key:
        if data is None:
            mesh = obj.data
            if not len(mesh.vertices):
                return
            from _bpy import retopology_buffers
            positions, lines, triangles, tri_faces = retopology_buffers(mesh)
            verts = np.frombuffer(positions, np.float32).reshape(-1, 3)
            edges = np.frombuffer(lines, np.int32).reshape(-1, 2)
            tris = np.frombuffer(triangles, np.int32).reshape(-1, 3)
            selected = pen.mask(mesh, 0)
            edge_mask = pen.mask(mesh, 1)
            selected_edges = edges[edge_mask] if edge_mask.any() else ()
            face_mask = pen.mask(mesh, 2)
            selected_tris = tris[face_mask[np.frombuffer(tri_faces, np.int32)]] if face_mask.any() else ()
        else:
            coords, edge_indices, faces, selected_indices = data
            if not coords:
                return
            verts = np.asarray(coords, dtype=np.float32)
            edges = np.asarray(edge_indices, dtype=np.int32).reshape(-1, 2)
            selected = np.zeros(len(verts), dtype=np.bool_)
            selected[selected_indices] = True
            selected_edges = edges[selected[edges].all(axis=1)]
            if _PREVIEW["tool"] == 'Bevel':
                triangles = _PREVIEW["triangles"]
                tris = [tri for tri, _ in triangles]
                selected_tris = [tri for tri, face in triangles if face in _PREVIEW["faces"]]
            else:
                tris = [(f[0], f[i], f[i + 1]) for f in faces for i in range(1, len(f) - 1)]
                selected_tris = ()

        shader = gpu.shader.from_builtin('UNIFORM_COLOR')
        line_shader = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
        point_shader = gpu.shader.from_builtin('POINT_UNIFORM_COLOR_OUTLINE')
        batches = []
        layout = gpu.types.GPUVertFormat()
        layout.attr_add(id="pos", comp_type='F32', len=3, fetch_mode='FLOAT')
        geometry_buffer = gpu.types.GPUVertBuf(format=layout, len=len(verts))
        geometry_buffer.attr_fill(id="pos", data=verts)

        def add(sh, primitive, positions, indices, color):
            if positions is verts:
                if indices is None:
                    batch = gpu.types.GPUBatch(type=primitive, buf=geometry_buffer)
                else:
                    index_buffer = gpu.types.GPUIndexBuf(type=primitive, seq=indices)
                    batch = gpu.types.GPUBatch(type=primitive, buf=geometry_buffer, elem=index_buffer)
            else:
                batch = batch_for_shader(sh, primitive, {"pos": positions}, indices=indices)
            batches.append((sh, batch, color))

        if len(tris):
            add(shader, 'TRIS', verts, tris, (0.018, 0.55, 0.75, 0.52))
        if len(selected_tris):
            add(shader, 'TRIS', verts, selected_tris, (1.0, .39, .025, .35))
        if len(edges):
            add(line_shader, 'LINES', verts, edges, (0.025, 0.78, 0.96, 1))
            if len(selected_edges):
                add(line_shader, 'LINES', verts, selected_edges, (1.0, 0.82, 0.12, 1))
        # A ring leaves the point's ordinary selection color visible. During a
        # Tweak preview vertex order is unchanged; other tools may add or remove points.
        pins = None
        attr = obj.data.attributes.get(_BRUSH_PIN)
        if attr and (data is None or (_PREVIEW["tool"] == 'Tweak' and len(verts) == len(attr.data))):
            pinned = mesh_array(attr.data, "value", 1, np.bool_).ravel()
            hidden = obj.data.attributes.get(".hide_vert")
            if hidden:
                pinned &= ~mesh_array(hidden.data, "value", 1, np.bool_).ravel()
            if pinned.any():
                add(point_shader, 'POINTS', verts[pinned], None, (1.0, .23, .52, 1))
                pins = batches[-1][1]
        add(point_shader, 'POINTS', verts, None, (0.52, 0.94, 1.0, 1))
        if selected.any():
            add(point_shader, 'POINTS', verts[selected], None, (1.0, 0.86, 0.10, 1))
        _CACHE.update(key=key, data=data, batches=batches, line=line_shader, point=point_shader, pins=pins)
    depth, blend = gpu.state.depth_test_get(), gpu.state.blend_get()
    depth_mask = gpu.state.depth_mask_get()
    try:
        gpu.state.depth_test_set('LESS_EQUAL')
        gpu.state.depth_mask_set(False)
        gpu.state.blend_set('ALPHA')
        gpu.state.point_size_set(5)
        with gpu.matrix.push_pop(), gpu.matrix.push_pop_projection():
            gpu.matrix.multiply_matrix(obj.matrix_world)
            projection = gpu.matrix.get_projection_matrix()
            mirror.bias_projection(bpy.context, obj, projection, .000015)
            gpu.matrix.load_projection_matrix(projection)
            for shader, batch, color in _CACHE["batches"]:
                shader.bind()
                shader.uniform_float("color", color)
                if shader == _CACHE["line"]:
                    shader.uniform_float("viewportSize", gpu.state.viewport_get()[2:])
                    shader.uniform_float("lineWidth", 2.0)
                if shader == _CACHE["point"]:
                    gpu.state.program_point_size_set(True)
                    size = 14.0 if batch is _CACHE["pins"] else 8.0
                    shader.uniform_float("size", size * bpy.context.preferences.system.ui_scale)
                    shader.uniform_float("outlineWidth", 1.5)
                    shader.uniform_float("outlineColor", (0.035, 0.105, 0.15, 1))
                batch.draw(shader)
            gpu.state.program_point_size_set(False)
    finally:
        gpu.state.program_point_size_set(False)
        gpu.state.point_size_set(1)
        gpu.state.depth_mask_set(depth_mask)
        gpu.state.depth_test_set(depth)
        gpu.state.blend_set(blend)


def draw_stroke():
    context = bpy.context
    region_id = context.region.as_pointer()
    if strips.active(context) and context.space_data.overlay.show_overlays:
        strips.draw(context, Surface(context), _CACHE)
    if (not _PREVIEW and active(context) and context.scene.retopology_stroke_handles
            and context.space_data.overlay.show_overlays):
        tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        if tool and tool.idname == 'builtin.retopo_strokes':
            strokes.draw_controls(context.object.data, Surface(context), _CACHE)
    if not _PREVIEW or region_id != _PREVIEW["region"] or (
            _PREVIEW["tool"] in {'PolyPen', 'Select'} and _PREVIEW["gesture"] is None):
        hover = _TOOL_PREVIEWS.get(context.window.as_pointer())
        if hover and hover["region"] == region_id and hover["xy"] is not None:
            tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
            if active(context) and tool:
                draw_tool_cursor(context, tool, hover["xy"])
        return
    points = _PREVIEW["path"]
    if _PREVIEW["tool"] == 'Bevel':
        bevel_tool.draw_feedback(context,_PREVIEW)
        return
    if _PREVIEW["gesture"] == 'LOOP_CUT':
        loops.draw(Surface(context), context.object.data, _PREVIEW["ring"], _PREVIEW["values"])
        return
    if _PREVIEW["tool"] == 'Knife' and _PREVIEW["gesture"] == 'LOOP':
        draw_loop_cursor(context, Surface(context), points[-1])
        return
    if _PREVIEW["tool"] == 'Strokes':
        draw_stroke_cursor(context, points[-1], points[0] if len(points)>3 else None)
    if _PREVIEW["tool"] in {'Tweak', 'Relax'}:
        draw_brush_cursor(context, points[-1], tweak=_PREVIEW["tool"] == 'Tweak')
        return
    if _PREVIEW["tool"] in {'PolyPen', 'Select'}:
        gesture = _PREVIEW["gesture"]
        if gesture == 'DRAW':
            pen.draw_preview(Surface(bpy.context), _PREVIEW.get("proposal"))
            return
        if gesture in {'MOVE','HANDLE'}:
            guides = _PREVIEW.get("guides", ())
            pen.draw_guides(guides, [a for a, _ in guides], points[-1],
                            targets=[b for _, b in guides], snapped=_PREVIEW.get("snap_points", ()))
            return
        if gesture != 'BOX':
            return
    if _PREVIEW["tool"] in {'PolyPen','Select'} and len(points) > 1:
        a, b = points[0], points[-1]
        points = [a, Vector((b.x, a.y)), b, Vector((a.x, b.y)), a]
    elif _PREVIEW["tool"] == 'Contours':
        points = [points[0], points[-1]]
    if len(points) < 2:
        return
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    batch = batch_for_shader(shader, 'LINE_STRIP', {"pos": [(p.x, p.y, 0) for p in points]})
    shader.bind()
    shader.uniform_float("color", (1, 0.66, 0.12, 1))
    batch.draw(shader)


def selection(bm, s, path, extend):
    start, end = path[0], path[-1]
    if (end - start).length > 5:
        chosen = []
        for v in bm.verts:
            p = s.screen(v.co)
            if p is not None and all(min(a, b) <= x <= max(a, b) for x, a, b in zip(p, start, end)) and s.visible(v.co):
                chosen.append(v)
    else:
        v = s.near_vert(bm, end)
        pick = s.near_edge(bm, end) if v is None else None
        chosen = [v] if v is not None else list(pick[0].verts) if pick else []
    if extend:
        for v in chosen:
            v.select = not v.select
    else:
        topology.select(bm, chosen)


def draw_strip(bm, s, path, radius):
    steps = max(2, ceil(sum((a - b).length for a, b in zip(path, path[1:])) / (radius * 1.5)) + 1)
    # Fit cubic segments through arc-length control points, then space the rows
    # along the interpolated spline rather than the mouse event frequency.
    controls = topology.sample(path, max(2, (steps + 1) // 2))
    curve = []
    for i, (a, b) in enumerate(zip(controls, controls[1:])):
        left = a + (b - controls[max(i - 1, 0)]) / 6
        right = b - (controls[min(i + 2, len(controls) - 1)] - a) / 6
        segment = geometry.interpolate_bezier(a.to_3d(), left.to_3d(), right.to_3d(), b.to_3d(), 8)
        curve.extend(p.xy for p in (segment[1:] if i else segment))
    centers = topology.sample(curve, steps)
    rows = []
    for i, p in enumerate(centers):
        tangent = (centers[min(i + 1, steps - 1)] - centers[max(0, i - 1)]).normalized()
        side = Vector((-tangent.y, tangent.x)) * radius * 0.5
        row = []
        for xy in (p - side, p + side):
            v = s.near_vert(bm, xy) if i in (0, steps - 1) else None
            row.append(v if v is not None and all(v not in r for r in rows[-1:]) else bm.verts.new(s.require_hit(xy)))
        if rows:
            topology.bridge(bm, rows[-1], row, False, s.normal)
        rows.append(row)
    topology.select(bm, rows[-1])


def contour_stroke(bm, s, path, count):
    xy = (path[0] + path[-1]) / 2
    picked = s.pick(xy)
    if picked is None:
        raise ValueError("Draw across a visible target mesh")
    target, co = picked
    a = s.ray(path[0])
    b = s.ray(path[-1])
    n = (b[0] - a[0]).cross(a[1]) if s.view.is_perspective is False else a[1].cross(b[1])
    if n.length_squared < 1e-14:
        raise ValueError("Drag across the source to define a section")
    n.normalize()
    # A cut through a previously drawn tube subdivides its quad ring.
    # Require the entire connected ring to cross this section before splitting.
    crossings = {}
    for e in bm.edges:
        a, b = e.verts
        da, db = (a.co - co).dot(n), (b.co - co).dot(n)
        if da * db < 0 and s.on_target(a.co, target) and s.on_target(b.co, target):
            t = da / (da - db)
            crossings[e] = (e, a, t)
    if crossings:
        first = min(crossings, key=lambda e: (e.verts[0].co.lerp(e.verts[1].co, crossings[e][2]) - co).length_squared)
        family = [e for e, _, _ in topology.loop_crossings(first, first.verts[0], 0.5)]
        if len(family) >= 3 and all(e in crossings and len(e.link_faces) == 2 for e in family):
            topology.split_crossings(bm, [crossings[e] for e in family], s.project)
            return
    prior, ring = topology.selected_chain(bm)
    if ring and not any(s.on_target(v.co, target) for v in prior):
        topology.select(bm, ())
        ring = False
    to_owner = s.inverse @ target.world
    # A plane normal transforms as a covector.
    local_normal = to_owner.to_3x3().transposed() @ n
    points = [to_owner @ p for p in topology.contour(target.obj.data, to_owner.inverted() @ co,
                                                  local_normal.normalized(), len(prior) if ring else count)]
    if s.offset:
        # Keep every sample on the chosen cross section, even where another
        # target intersects it. Nearby unrelated targets must not steal the ring.
        for index, point in enumerate(points):
            found = target.nearest(s.matrix @ point)
            if found is not None:
                world, normal = found
                points[index] = s.inverse @ (world + normal.normalized() * s.offset)
    points = [s.mirror_clip.point(p) for p in points]
    topology.add_row(bm, points, True, s.normal)


def knife(bm, s, path, anchor_index=None):
    # Collect crossings for the full gesture before splitting. The entrance
    # and exit of a face may lie on different segments of a curved stroke.
    endpoints = []
    if len(path) == 1 or (len(path) == 2 and (path[1] - path[0]).length < 2):
        end = path[-1]
        bm.verts.ensure_lookup_table()
        anchor = bm.verts[anchor_index] if anchor_index is not None else None
        endpoint = s.near_vert(bm, end)
        if endpoint is None:
            picked = s.near_edge(bm, end)
            if picked:
                e, t = picked
                _, endpoint = bmesh.utils.edge_split(e, e.verts[0], t)
                endpoint.co = s.project(endpoint.co)
        if anchor is None or anchor == endpoint:
            if endpoint:
                topology.select(bm, [endpoint])
                bm.select_history.add(endpoint)
            return endpoint
        first = s.screen(anchor.co)
        if first is None:
            return
        endpoints = [anchor] + ([endpoint] if endpoint else [])
        path = [first, s.screen(endpoint.co) if endpoint else end]
    projected = []
    for e in bm.edges:
        a, b = (s.screen(v.co) for v in e.verts)
        if a is not None and b is not None and (b - a).length_squared > 1e-8:
            projected.append((e, a, b))
    cuts = {}
    for start, end in zip(path, path[1:]):
        segment = []
        for e, a, b in projected:
            if e in cuts:
                continue
            p = geometry.intersect_line_line_2d(start, end, a, b)
            if p is None:
                continue
            t = max(0.0, min(1.0, (p - a).dot(b - a) / (b - a).length_squared))
            if s.visible(s.project(e.verts[0].co.lerp(e.verts[1].co, t))):
                segment.append(((p - start).length, (e, e.verts[0], t)))
        for _, cut in sorted(segment, key=lambda item: item[0]):
            cuts[cut[0]] = cut
    if cuts or len(endpoints) == 2:
        vertices = topology.split_crossings(bm, cuts.values(), s.project, endpoints=endpoints)
        last = endpoints[-1] if len(endpoints) == 2 else vertices[-1]
        topology.select(bm, [last])
        bm.select_history.add(last)
        return last


def project_brush_vertices(mesh, surface):
    coords = mesh_array(mesh.vertices, "co", 3, np.float32)
    clip = np.asarray(surface.view.perspective_matrix @ surface.matrix, dtype=np.float32)
    projected = coords @ clip.T[:3] + clip[:, 3]
    screen = (projected[:, :2] / np.maximum(projected[:, 3:], 1e-12) + 1) * (
        surface.region.width * .5, surface.region.height * .5)
    screen[projected[:, 3] <= 0] = np.inf
    return screen


class TweakStroke:
    """Grab the visible brush footprint once and update only its vertices."""
    def __init__(self, mesh, surface, start, radius):
        screen = project_brush_vertices(mesh, surface)
        distances = np.linalg.norm(screen - start[:], axis=1)
        candidates = np.flatnonzero(distances < radius)
        pins = mesh.attributes.get(_BRUSH_PIN)
        self.points = []
        self.original = {}
        for index in candidates.tolist():
            vert = mesh.vertices[index]
            if vert.hide or (pins and pins.data[index].value) or not surface.visible(vert.co):
                continue
            self.original[index] = vert.co.copy()
            self.points.append((index, Vector(screen[index]), 1 - distances[index] / radius))

    def move(self, mesh, surface, delta):
        for index, start, weight in self.points:
            co = surface.hit(start + delta * weight)
            if co is not None:
                mesh.vertices[index].co = mirror.clip_movement(surface, co, self.original[index])


class RelaxCurvature:
    """Measure normal variation along each touched cage edge on the target, in world units."""
    def __init__(self, surface, amount):
        self.surface = surface
        self.amount = amount
        self.samples = {}
        self.edges = {}
        self.linear = surface.matrix.to_3x3()

    def sample(self, co):
        hit = self.surface.nearest(co)
        if hit is None:
            return None
        target, (point, normal) = hit
        if normal.length_squared == 0:
            return None
        return target.obj.original.session_uid, point, normal.normalized()

    def vertex(self, vert):
        if vert.index not in self.samples:
            self.samples[vert.index] = self.sample(vert.co)
        return self.samples[vert.index]

    def edge(self, edge):
        if edge.index not in self.edges:
            a, b = edge.verts
            length = (self.linear @ (b.co-a.co)).length
            start, end = self.vertex(a), self.vertex(b)
            curvature = 0.0
            if length > 1e-12 and start and end and start[0] == end[0]:
                mid = self.sample((a.co+b.co)*.5)
                if mid and mid[0] == start[0]:
                    distance = (start[1]-mid[1]).length + (mid[1]-end[1]).length
                    if distance > 1e-12:
                        turn = (start[2]-mid[2]).length + (mid[2]-end[2]).length
                        curvature = turn / distance
            self.edges[edge.index] = length, curvature
        return self.edges[edge.index]

    def average(self, vert, edges):
        metrics = [self.edge(edge) for edge in edges]
        spacing = sum(length for length, _ in metrics) / len(metrics)
        # Chord approximation error scales with curvature * edge_length^2.
        # Balance spacing in that metric, with a bounded bias at sharp folds.
        weights = [(1 + 16*self.amount*min(2., spacing*k))**.5 for _, k in metrics]
        return sum((e.other_vert(vert).co*w for e,w in zip(edges,weights)), Vector()) / sum(weights)


class RelaxStroke:
    """Keep connectivity for the stroke and only write coordinates inside each dab."""
    def __init__(self, mesh, surface, curvature=0.0):
        self.curvature = curvature
        self.bm = topology.from_mesh(mesh)
        if curvature:
            self.bm.edges.index_update()
        self.bm.verts.ensure_lookup_table()
        self.bm.verts.index_update()
        self.pins = self.bm.verts.layers.bool.get(_BRUSH_PIN)
        self.screen = project_brush_vertices(mesh, surface)

    def dab(self, mesh, surface, xy, radius, strength, original):
        delta = self.screen - xy[:]
        distances = np.einsum("ij,ij->i", delta, delta)
        changes = {}
        metric = RelaxCurvature(surface, self.curvature) if self.curvature else None
        for index in np.flatnonzero(distances < radius * radius):
            v = self.bm.verts[int(index)]
            if v.hide or (self.pins is not None and v[self.pins]) or not surface.visible(v.co):
                continue
            boundary = [e for e in v.link_edges if len(e.link_faces) < 2]
            if boundary and len(boundary) != 2:
                continue  # Keep open ends and branching boundaries in place.
            edges = boundary or v.link_edges
            if not edges:
                continue
            neighbors = [e.other_vert(v).co for e in edges]
            avg = metric.average(v, edges) if metric else sum(neighbors, Vector()) / len(neighbors)
            if boundary:
                # Slide along the existing outline instead of cutting corners.
                axis = max((co-v.co for co in neighbors),
                           key=lambda d: d.normalized().dot(avg-v.co))
                t = max(0, min(1, (avg-v.co).dot(axis) / max(axis.length_squared, 1e-16)))
                avg = v.co + axis * t
            falloff = 1 - (distances[index] ** .5) / radius
            p = mirror.clip_movement(surface, surface.project(v.co.lerp(avg, strength * falloff)), original.get(v.index, v.co))
            if (p-v.co).length_squared > 1e-18:
                changes[v.index] = p
        for index, co in changes.items():
            v = self.bm.verts[index]
            if index not in original:
                original[index] = v.co.copy()
            v.co = co
            mesh.vertices[index].co = co
            screen = surface.screen(co)
            self.screen[index] = screen[:] if screen is not None else np.inf
        return bool(changes)

    def close(self):
        self.bm.free()


def brush(bm, s, path, radius, relax):
    pins = bm.verts.layers.bool.get(_BRUSH_PIN)
    moved = False
    for a, b in zip(path, path[1:]):
        changes = {}
        for v in bm.verts:
            if v.hide or (pins is not None and v[pins]):
                continue
            p = s.screen(v.co)
            if p is None:
                continue
            weight = 1 - (p - a).length / radius
            if weight <= 0 or not s.visible(v.co):
                continue
            if relax:
                neighbors = [e.other_vert(v).co for e in v.link_edges]
                if neighbors:
                    avg = sum(neighbors, Vector((0, 0, 0))) / len(neighbors)
                    changes[v] = mirror.clip_movement(s, s.project(v.co.lerp(avg, weight * 0.45)), v.co)
            else:
                co = s.hit(p + (b - a) * weight)
                if co is not None:
                    changes[v] = mirror.clip_movement(s, co, v.co)
        for v, co in changes.items():
            v.co = co
        moved |= bool(changes)
    return moved


def strip_handle(bm, s, path, width, radius):
    # Each transverse edge is a spline row. Following opposite edges keeps
    # changes on the picked strip, including when another strip is nearby.
    candidates = []
    for e in bm.edges:
        center = s.screen((e.verts[0].co + e.verts[1].co) * 0.5)
        if center is None or (center - path[0]).length > radius:
            continue
        if not e.link_faces or any(len(f.verts) != 4 for f in e.link_faces):
            continue
        family = topology.loop_crossings(e, e.verts[0], 0.5)
        if not any(len(row.link_faces) == 2 for row, _, _ in family):
            continue
        if s.visible(s.project((e.verts[0].co + e.verts[1].co) * 0.5)):
            candidates.append(((center - path[0]).length, e, family, center))
    if not candidates:
        raise ValueError("Drag from a cross-edge midpoint on a strip")
    _, handle, family, center = min(candidates, key=lambda c: c[0])
    delta = path[-1] - path[0]
    cross_edges = {row for row, _, _ in family}
    # Cubic weights blend this handle into its neighboring rows.
    pending = [(handle, 0)]
    seen = {handle}
    updates = {}
    for row, distance in pending:
        t = distance / 3
        weight = (1 - t) ** 2 * (1 + 2 * t)
        a, b = (s.screen(v.co) for v in row.verts)
        if a is None or b is None:
            continue
        mid = (a + b) / 2
        for v, p in zip(row.verts, (a, b)):
            if width:
                axis = (b - a).normalized()
                factor = max(0.1, 1 + weight * 2 * delta.dot(axis) / max((b - a).length, 1))
                point = mid + (p - mid) * factor
            else:
                point = p + delta * weight
            co = s.hit(point)
            if co is not None:
                updates[v] = mirror.clip_movement(s, co, v.co)
        if distance < 2:
            for f in row.link_faces:
                for neighbor in f.edges:
                    if neighbor in cross_edges and neighbor not in seen:
                        seen.add(neighbor)
                        pending.append((neighbor, distance + 1))
    for v, co in updates.items():
        v.co = co
    topology.select(bm, handle.verts)


def edit(bm, s, tool, path, shift, ctrl, radius, spans, bridge_rows=1, mesh=None, knife_anchor_index=None, *, loop_at_cursor=False, cut_count=1):
    xy = path[-1]
    bm.verts.index_update()
    if tool == 'Select':
        selection(bm, s, path, shift)
    elif tool == 'PolyStrips':
        if shift or ctrl:
            strip_handle(bm, s, path, ctrl, radius)
        else:
            draw_strip(bm, s, path, radius)
    elif tool == 'Contours':
        contour_stroke(bm, s, path, spans)
    elif tool == 'Knife':
        return knife(bm, s, path, knife_anchor_index)
    elif tool == 'Loops':
        pointer = xy if loop_at_cursor else path[0]
        if mesh is not None:
            _, index, t = pen.pick(mesh, s, pointer)
            bm.edges.ensure_lookup_table()
            e = bm.edges[index] if index >= 0 else None
            pick = (e, t if e.verts[0].index == mesh.edges[index].vertices[0] else 1-t) if e else None
        else:
            pick = s.near_edge(bm, pointer)
        if pick:
            e, t = pick
            if loop_at_cursor:
                topology.split_crossings(bm, topology.loop_crossings(e, e.verts[0], min(.98, max(.02, t))), s.project)
            else:
                a, b = (s.screen(v.co) for v in e.verts)
                if a is not None and b is not None:
                    offset = loops.drag_offset(xy-path[0], b-a)
                    loops.split(bm, loops.trace(bm, e, e.verts[0]), loops.factors(cut_count, offset), s.project)
    elif tool in {'Relax', 'Tweak'}:
        brush(bm, s, path if len(path) > 1 else [xy, xy], radius, tool == 'Relax')


def draw_loop_cursor(context, surface, xy):
    mesh = context.object.data
    _, index, t = pen.pick(mesh, surface, xy)
    if index < 0:
        return
    # Cache the connected ring while sliding the cursor along the same edge.
    key = mesh.session_uid, index
    if _CACHE.get("loop_key") != key:
        bm = topology.from_mesh(mesh)
        try:
            bm.edges.ensure_lookup_table()
            bm.verts.ensure_lookup_table()
            a = bm.verts[mesh.edges[index].vertices[0]]
            ring = topology.loop_crossings(bm.edges[index], a, .5)
            pairs, faces = [], {}
            for i, (e, v, _) in enumerate(ring):
                pairs.append((v.index, e.other_vert(v).index))
                for f in e.link_faces:
                    faces.setdefault(f, []).append(i)
            segments = [tuple(indices) for indices in faces.values() if len(indices) == 2]
        finally:
            bm.free()
        _CACHE.update(loop_key=key, loop_pairs=pairs, loop_segments=segments)
    points = [surface.screen(surface.project(mesh.vertices[a].co.lerp(mesh.vertices[b].co, min(.98,max(.02,t)))))
              for a,b in _CACHE["loop_pairs"]]
    lines = [p for a,b in _CACHE["loop_segments"] if points[a] is not None and points[b] is not None
             for p in (points[a], points[b])]
    if lines:
        shader = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
        shader.bind()
        shader.uniform_float("viewportSize", gpu.state.viewport_get()[2:])
        shader.uniform_float("lineWidth", 2.0)
        shader.uniform_float("color", (1, .71, .04, 1))
        batch_for_shader(shader, 'LINES', {"pos": [(p.x,p.y,0) for p in lines]}).draw(shader)


def draw_brush_cursor(context, xy, *, tweak=False):
    from gpu_extras.presets import draw_circle_2d
    radius = context.scene.retopology_radius
    draw_circle_2d(xy, (.05,.12,.14,1), radius+1, segments=64)
    color = (.35, .76, 1, 1) if tweak else (.35, 1, .82, 1)
    draw_circle_2d(xy, color, radius, segments=64)


def draw_stroke_cursor(context, xy, first=None):
    from gpu_extras.presets import draw_circle_2d
    draw_circle_2d(xy, (.32,.83,1,1), context.scene.retopology_radius, segments=64)
    s = Surface(context)
    vi, _, _ = pen.pick(context.object.data, s, xy)
    snap = s.screen(context.object.data.vertices[vi].co) if vi >= 0 else None
    if first is not None and (xy-first).length < 12:
        snap = first
    if snap is not None:
        draw_circle_2d(snap, (1,.82,.06,1), 8, segments=32)


def draw_tool_cursor(context, tool, xy):
    if context.window.shift_held and tool.idname == 'builtin.retopo_patches':
        patch_tool.draw_smooth_cursor(context, xy)
    elif (context.window.shift_held and tool.idname != 'builtin.retopo_select_box') or tool.idname == 'builtin.retopo_relax':
        draw_brush_cursor(context, xy)
    elif tool.idname == 'builtin.retopo_select_paint':
        from gpu_extras.presets import draw_circle_2d
        radius = context.scene.retopology_radius
        color = (1, .3, .15, 1) if context.window.ctrl_held else (.35, .88, 1, 1)
        draw_circle_2d(xy, (.06, .12, .16, 1), radius+1, segments=64)
        draw_circle_2d(xy, color, radius, segments=64)
    elif tool.idname == 'builtin.retopo_tweak':
        draw_brush_cursor(context, xy, tweak=True)
    elif tool.idname == 'builtin.retopo_polystrips' and not strips._drawing:
        draw_brush_cursor(context, xy)
    elif tool.idname == 'builtin.retopo_strokes' and context.window.ctrl_held:
        draw_stroke_cursor(context, xy)
    elif tool.idname == 'builtin.retopo_loops':
        surface = Surface(context)
        mesh = context.object.data
        loops.draw(surface, mesh, loops.pick_ring(mesh, surface, xy, _CACHE),
                   loops.factors(context.scene.retopology_loop_cuts, 0))
    elif tool.idname == 'builtin.retopo_knife' and context.window.ctrl_held:
        draw_loop_cursor(context, Surface(context), xy)
    elif tool.idname == 'builtin.retopo_knife':
        mesh = context.object.data
        surface = Surface(context)
        vi, ei, t = pen.pick(mesh, surface, xy)
        point = pen.snap_position(mesh, (vi,ei,t), None)
        tip = surface.screen(point) if point is not None else xy
        index = knife_anchor(context)
        anchor = surface.screen(mesh.vertices[index].co) if index is not None else None
        if tip is not None:
            pen.draw_guides([(anchor,tip)] if anchor is not None else [], [anchor], tip,
                            snapped=[tip] if point is not None else [])
    elif tool.idname == 'builtin.retopo_polypen' and (context.window.ctrl_held or context.scene.retopology_pen_mode == 'VERTEX'):
        surface = Surface(context)
        pen.draw_preview(surface, pen.plan(context.object.data, surface, xy, context.scene.retopology_pen_mode, target_snap=context.window.ctrl_held))


def draw_pen_cursor(xy):
    context = bpy.context
    if not active(context) or not context.region_data:
        return
    tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
    if not tool:
        return
    region = context.region
    hover = _TOOL_PREVIEWS.get(context.window.as_pointer())
    if hover and hover["region"] == region.as_pointer():
        return  # In this region the event-driven preview draws directly in POST_PIXEL.
    if _PREVIEW and _PREVIEW["region"] == region.as_pointer() and (_PREVIEW.get("gesture") or _PREVIEW["tool"] in {'Tweak', 'Relax'}):
        return  # The modal overlay owns the preview while the button is down.
    local = Vector((xy[0] - region.x, xy[1] - region.y))
    with gpu.matrix.push_pop():
        gpu.matrix.translate((region.x, region.y, 0))
        draw_tool_cursor(context, tool, local)


class RETOPOLOGY_OT_refresh_cursor(Operator):
    """Track stationary modifier changes and cutting guides in the viewport overlay."""
    bl_idname = "retopology.refresh_cursor"
    bl_label = "Show Retopology Tool Preview"
    bl_options = {'INTERNAL'}

    @classmethod
    def poll(cls, context):
        return bool(active(context) and context.region_data and context.window.as_pointer() not in _TOOL_PREVIEWS)

    def invoke(self, context, event):
        tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        self.window_id = context.window.as_pointer()
        if not tool or self.window_id in _TOOL_PREVIEWS:
            return {'PASS_THROUGH'}
        self.region = context.region
        self.state = {"region": self.region.as_pointer(),
                      "xy": Vector((event.mouse_region_x, event.mouse_region_y))}
        _TOOL_PREVIEWS[self.window_id] = self.state
        self.region.tag_redraw()
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL', 'PASS_THROUGH'}

    def cancel(self, context):
        if _TOOL_PREVIEWS.get(self.window_id) is self.state:
            del _TOOL_PREVIEWS[self.window_id]
        if self.region:
            self.region.tag_redraw()

    def modal(self, context, event):
        tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        if (not tool
                or event.type == 'WINDOW_DEACTIVATE' or not active(context)
                or _TOOL_PREVIEWS.get(self.window_id) is not self.state):
            self.cancel(context)
            return {'FINISHED', 'PASS_THROUGH'}
        if event.type in {'MOUSEMOVE', 'INBETWEEN_MOUSEMOVE', 'LEFTMOUSE'}:
            xy = Vector((event.mouse_x - self.region.x, event.mouse_y - self.region.y))
            self.state["xy"] = xy if 0 <= xy.x < self.region.width and 0 <= xy.y < self.region.height else None
            if self.state["xy"] is None:
                self.cancel(context)
                return {'FINISHED', 'PASS_THROUGH'}
            # Retain the position for keyboard tool changes without redrawing idle selection tools.
            if (tool.idname in {'builtin.retopo_loops', 'builtin.retopo_knife', 'builtin.retopo_tweak',
                                'builtin.retopo_relax', 'builtin.retopo_patches', 'builtin.retopo_select_paint', 'builtin.retopo_polystrips'} or context.window.ctrl_held or context.window.shift_held):
                self.region.tag_redraw()
        elif event.type in {'LEFT_SHIFT', 'RIGHT_SHIFT', 'LEFT_CTRL', 'RIGHT_CTRL'}:
            self.region.tag_redraw()
        return {'PASS_THROUGH'}


class RETOPOLOGY_OT_select_loop(Operator):
    bl_idname = "retopology.select_loop"
    bl_label = "Select Retopology Loop"
    bl_description = "Double-click to select a loop, Shift to extend, Ctrl to deselect"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = active(context)
        if not (obj and obj.data.is_editable and context.area and context.area.type == 'VIEW_3D' and context.region_data):
            return False
        tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        return bool(tool and tool.idname == "builtin.retopo_select")

    def invoke(self, context, event):
        xy = Vector((event.mouse_region_x, event.mouse_region_y))
        if not pen.select_loop(context, Surface(context), xy, extend=event.shift, deselect=event.ctrl):
            return {'CANCELLED'}
        _CACHE.clear()
        context.area.tag_redraw()
        return {'FINISHED'}


class RETOPOLOGY_OT_select_path(Operator):
    bl_idname = "retopology.select_path"
    bl_label = "Select Shortest Path"
    bl_description = "Select the shortest mesh path from the last picked element to the cursor"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = active(context)
        return bool(obj and obj.data.is_editable and context.area and
                    context.area.type == 'VIEW_3D' and context.region_data)

    def invoke(self, context, event):
        xy = Vector((event.mouse_region_x, event.mouse_region_y))
        if not pen.select_path(context, Surface(context), xy):
            return {'CANCELLED'}
        _CACHE.clear()
        context.area.tag_redraw()
        return {'FINISHED'}


class RETOPOLOGY_OT_select_mode(Operator):
    bl_idname = "retopology.select_mode"
    bl_label = "Retopology Selection Mode"
    bl_options = {'UNDO'}

    domain: EnumProperty(items=[(d, d.title(), "") for d in pen.DOMAINS])
    extend: bpy.props.BoolProperty(options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return active(context) is not None

    def invoke(self, context, event):
        self.extend = event.shift
        return self.execute(context)

    def execute(self, context):
        modes = set(context.scene.retopology_select_mode)
        modes = modes ^ {self.domain} if self.extend else {self.domain}
        if not modes:
            return {'CANCELLED'}
        # A domain shortcut must leave plain click available for element selection.
        # In particular, a subsequent click in Knife would otherwise make another cut.
        tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        if tool and tool.idname not in {'builtin.retopo_select', 'builtin.retopo_polypen', 'builtin.retopo_strokes', 'builtin.retopo_polystrips', 'builtin.retopo_select_paint', 'builtin.retopo_select_box'}:
            bpy.ops.wm.tool_set_by_id(name="builtin.retopo_select", space_type='VIEW_3D')
        context.scene.retopology_select_mode = modes
        mesh = context.object.data
        old = pen.selection(mesh)
        groups = [group if domain in modes else set() for group,domain in zip(old,pen.DOMAINS)]
        if 'EDGE' in modes and not groups[1] and old[0]:
            groups[1] = {e.index for e in mesh.edges if not e.hide and set(e.vertices) <= old[0]}
        if 'FACE' in modes and not groups[2] and old[0]:
            groups[2] = {f.index for f in mesh.polygons if not f.hide and set(f.vertices) <= old[0]}
        pen.set_selection(mesh, old, pen.connected_selection(mesh, groups))
        mesh.update_gpu_tag()
        _CACHE.clear()
        if context.area:
            context.area.tag_redraw()
        return {'FINISHED'}


class RETOPOLOGY_OT_stroke(Operator):
    bl_idname = "retopology.stroke"
    bl_label = "Edit Retopo Mesh"
    bl_options = {'UNDO', 'BLOCKING'}

    tool: EnumProperty(items=[(name, name, desc) for name, _, desc in TOOLS])

    @classmethod
    def poll(cls, context):
        obj = active(context)
        return bool(obj and obj.data.is_editable and context.area and
                    context.area.type == 'VIEW_3D' and context.region_data)

    def invoke(self, context, event):
        global _PREVIEW
        current = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        if not self.properties.is_property_set("tool"):
            self.tool = ('Select' if current.idname in {'builtin.retopo_select_paint', 'builtin.retopo_select_box'} else
                         next(name for name, _, _ in TOOLS if current.idname == "builtin.retopo_" + name.lower()))
        self.path = [Vector((event.mouse_region_x, event.mouse_region_y))]
        self.stroke_handles = self.tool == 'Strokes' and context.scene.retopology_stroke_handles
        self.polypen = self.tool == 'PolyPen'
        if self.tool == 'PolyStrips' and not event.shift:
            return {'CANCELLED'}  # Drawing and handle edits have dedicated operators.
        if self.tool in {'Strokes','PolyStrips'}:
            self.tool = 'PolyPen'
        self.box_tool = current.idname == 'builtin.retopo_select_box'
        self.quick_relax = event.shift and not event.ctrl and not self.box_tool
        self.initial_tool = self.tool
        if self.quick_relax:
            self.tool = 'Relax'
        self.relax_stroke = None
        self.obj = active(context)
        if self.tool != 'Select' and not (self.tool == 'PolyPen' and not event.ctrl) and not Surface(context).targets:
            self.report({'INFO'}, "Add a visible mesh in Retopology Targets")
            return {'CANCELLED'}
        self.mesh = self.obj.data
        self.tweak_stroke = None
        self.knife_backup = None
        if self.tool == 'Knife':
            self.knife_uid = self.mesh.session_uid
            if self.knife_uid in _KNIFE_SESSIONS:
                return {'CANCELLED'}
            context.view_layer.update()
            self.knife_backup = topology.from_mesh(self.mesh)
            self.knife_guard = {"valid": True, "writing": False}
            _KNIFE_SESSIONS[self.knife_uid] = self.knife_guard
            self.knife_dirty = False
            self.knife_waiting = False
            self.knife_region = context.region
        self.shift = event.shift
        self.ctrl = event.ctrl
        self.target_snap = event.ctrl
        self.gesture = None
        self.hint_workspace = None
        self.original_coords = {}
        _PREVIEW = {"region": context.region.as_pointer(), "object": self.obj,
                    "path": self.path, "tool": self.tool, "gesture": None, "result": None}
        if self.tool == 'Relax':
            self.hint_workspace = context.workspace
            self.hint_workspace.status_text_set(bpy.app.translations.pgettext_iface(
                "Release to finish smoothing    Esc to cancel"))
            context.area.tag_redraw()
        if self.tool == 'Knife' and self.ctrl:
            _PREVIEW["gesture"] = 'LOOP'
        self.last_preview = 0.0
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def close_knife(self, context, *, rollback, select=False):
        if self.knife_backup is None:
            return
        try:
            if rollback and self.knife_dirty and self.knife_guard["valid"]:
                # Flush outstanding external edits before applying the snapshot.
                context.view_layer.update()
                if self.knife_guard["valid"]:
                    self.knife_guard["writing"] = True
                    self.knife_backup.to_mesh(self.mesh)
                    self.mesh.update()
                    context.view_layer.update()
                    _CACHE.clear()
        finally:
            _KNIFE_SESSIONS.pop(self.knife_uid, None)
            self.knife_backup.free()
            self.knife_backup = None
            clear_knife_anchor(context.workspace)
        if select and active(context):
            bpy.ops.wm.tool_set_by_id(name="builtin.retopo_select")

    def cancel(self, context):
        global _PREVIEW
        if self.knife_backup is not None:
            self.close_knife(context, rollback=True)
        if self.hint_workspace is not None:
            self.hint_workspace.status_text_set(None)
            self.hint_workspace = None
        if self.relax_stroke is not None:
            self.relax_stroke.close()
            self.relax_stroke = None
        if self.original_coords:
            for i, co in self.original_coords.items():
                self.mesh.vertices[i].co = co
            self.mesh.update()
            self.original_coords.clear()
            _CACHE.clear()
        hover = _TOOL_PREVIEWS.get(context.window.as_pointer()) if context.window else None
        if hover and context.region and hover["region"] == context.region.as_pointer():
            hover["xy"] = self.path[-1]
        _PREVIEW = None
        if context.area:
            context.area.tag_redraw()

    def classify_drag(self, context, surface):
        start = self.path[0]
        if self.tool == 'Select' or not self.ctrl:
            hit = pen.element_at(context, surface, start) if surface.targets and not self.box_tool else None
            if hit is None:
                self.gesture = 'BOX'
                if self.stroke_handles:
                    choices = [(start-handle, weights) for _,handle,weights in
                               strokes.curve_controls(self.mesh, surface, _CACHE) if (start-handle).length < 7]
                    if choices:
                        _, self.handle_weights = min(choices,key=lambda item:item[0].length_squared)
                        self.original_coords = {i:self.mesh.vertices[i].co.copy() for i in self.handle_weights}
                        self.gesture = 'HANDLE'
                        self.move_vertex = -1
            else:
                domain, index = hit
                self.move_selection = pen.selection(self.mesh)
                groups = [set(), set(), set()]
                groups[domain].add(index)
                hit_vertices = pen.connected_selection(self.mesh, groups)[0]
                self.move_vertex = index if domain == 0 else -1
                self.original_coords = {i: self.mesh.vertices[i].co.copy() for i in hit_vertices}
                self.gesture = 'MOVE'
        else:
            self.gesture = 'DRAW'
        _PREVIEW["gesture"] = self.gesture
        from bpy.app.translations import pgettext_iface as iface_
        hint = {
            'DRAW': "Release to insert    Esc to cancel",
            'MOVE': "Release to move    Esc to cancel",
            'HANDLE': "Release to move    Esc to cancel",
            'BOX': "Release to box select    Esc to cancel",
        }[self.gesture]
        self.hint_workspace = context.workspace
        self.hint_workspace.status_text_set(iface_(hint))

    def update_component_drag(self, context, *, commit=False):
        surface = Surface(context)
        if self.gesture is None:
            if (self.path[-1] - self.path[0]).length <= 5:
                return
            self.classify_drag(context, surface)

        if self.gesture == 'DRAW':
            _PREVIEW["proposal"] = pen.plan(self.mesh, surface, self.path[-1],
                                            context.scene.retopology_pen_mode, target_snap=True)
        elif self.gesture in {'MOVE','HANDLE'}:
            delta = self.path[-1] - self.path[0]
            snap = None
            snapped_co = target_co = None
            if self.move_vertex >= 0:
                anchor = surface.screen(self.original_coords[self.move_vertex])
                if anchor is not None:
                    target_co = surface.target_vertex(anchor + delta) if self.target_snap else None
                    candidate = pen.pick(self.mesh, surface, anchor + delta, exclude_vertex=self.move_vertex)
                    snapped_co = pen.snap_position(self.mesh, candidate, None)
                    if target_co is not None:
                        snapped_co = target_co
                    elif snapped_co is not None:
                        limited = surface.mirror_clip.point(snapped_co, self.original_coords[self.move_vertex])
                        # A weld target beyond a clipped plane cannot be reached by this drag.
                        if (limited - snapped_co).length_squared <= 1e-16:
                            delta = surface.screen(snapped_co) - anchor
                            snap = candidate
            updates = {}
            guides = []
            for i, co in self.original_coords.items():
                start = surface.screen(co)
                if i == self.move_vertex and (snap is not None or target_co is not None):
                    point = snapped_co
                else:
                    weight = self.handle_weights[i] if self.gesture == 'HANDLE' else 1
                    point = surface.hit(start + delta * weight) if start is not None else None
                if point is None:
                    if commit:
                        raise ValueError("Keep the moved vertices on a visible target")
                    return
                point = surface.mirror_clip.point(point, co)
                updates[i] = point
                guides.append((start, surface.screen(point)))
            for i, co in updates.items():
                self.mesh.vertices[i].co = co
            self.mesh.update()
            _CACHE.clear()
            _PREVIEW["guides"] = guides
            _PREVIEW["snap_points"] = [surface.screen(snapped_co)] if snapped_co is not None else []
            if commit:
                if snap is not None:
                    pen.weld_drag(self.mesh, self.move_vertex, snap, self.move_selection)
                self.original_coords.clear()  # The completed edit is now owned by Blender undo.

    def relax_to(self, context, end):
        surface = Surface(context)
        radius = context.scene.retopology_radius
        spacing = max(3.0, radius * 0.20)
        if self.relax_stroke is None:
            self.relax_stroke = RelaxStroke(self.mesh, surface, context.scene.retopology_relax_curvature)
            self.last_dab = self.path[0]
            self.relax_stroke.dab(self.mesh, surface, self.last_dab, radius,
                                  context.scene.retopology_strength, self.original_coords)
        distance = (end-self.last_dab).length
        direction = (end-self.last_dab).normalized()
        for _ in range(int(distance / spacing)):
            self.last_dab = self.last_dab + direction * spacing
            self.relax_stroke.dab(self.mesh, surface, self.last_dab, radius,
                                  context.scene.retopology_strength, self.original_coords)
        if self.original_coords:
            self.mesh.update()
            _CACHE.clear()

    def calculate(self, context, commit=False):
        surface = Surface(context)
        if self.tool == 'Tweak':
            if len(self.path) > 1:
                if self.tweak_stroke is None:
                    self.tweak_stroke = TweakStroke(self.mesh, surface, self.path[0], context.scene.retopology_radius)
                    self.original_coords = self.tweak_stroke.original.copy()
                self.tweak_stroke.move(self.mesh, surface, self.path[-1] - self.path[0])
                self.mesh.update_gpu_tag()
                _CACHE.clear()
                if commit:
                    self.mesh.update()
                    self.original_coords.clear()
            return
        if self.tool == 'Relax':
            if commit:
                if (self.relax_stroke is None and self.quick_relax and self.initial_tool in {'Select','PolyPen'}
                        and (self.path[-1]-self.path[0]).length < 3):
                    pen.select(context, surface, self.path, True)
                    _CACHE.clear()
                else:
                    self.relax_to(context, self.path[-1])
                    self.original_coords.clear()
            return
        if self.gesture in {'MOVE','HANDLE'}:
            return
        if self.tool == 'Select' or (self.tool == 'PolyPen' and not self.ctrl):
            if not commit:
                return
            if (self.polypen and self.gesture is None and not self.shift
                    and context.scene.retopology_pen_mode in {'VERTEX','MIXED'}):
                xy = self.path[-1]
                hit = pen.element_at(context, surface, xy)
                if hit is None or (context.scene.retopology_pen_mode == 'VERTEX' and hit[0] == 1):
                    proposal = pen.plan(self.mesh, surface, xy, 'VERTEX')
                    if proposal and proposal['new']:
                        pen.append(self.mesh, proposal)
                        _CACHE.clear()
                        return
            pen.select(context, surface, self.path, self.shift, force_box=self.gesture == 'BOX',
                       track_double=self.tool == 'Select' and not self.box_tool, add_only=self.box_tool)
            _CACHE.clear()
            return
        if self.tool == 'PolyPen':
            if not commit:
                return
            proposal = (_PREVIEW["proposal"] if self.gesture == 'DRAW' else
                        pen.plan(self.mesh, surface, self.path[-1], context.scene.retopology_pen_mode, target_snap=True))
            if proposal is None:
                raise ValueError("Draw on a visible target mesh")
            pen.append(self.mesh, proposal)
            _CACHE.clear()
            return
        bm = topology.from_mesh(self.mesh)
        try:
            bend = self.tool == 'PolyStrips' and context.scene.retopology_strip_action == 'BEND'
            loop_in_knife = self.tool == 'Knife' and self.ctrl
            endpoint = edit(bm, surface, 'Loops' if loop_in_knife else self.tool, self.path,
                            bend if self.tool == 'PolyStrips' else self.shift, self.ctrl and not loop_in_knife, context.scene.retopology_radius, context.scene.retopology_spans,
                            context.scene.retopology_bridge_rows, self.mesh,
                            knife_anchor(context) if self.tool == 'Knife' else None,
                            loop_at_cursor=loop_in_knife, cut_count=context.scene.retopology_loop_cuts)
            if commit:
                if endpoint is not None:
                    bm.verts.index_update()
                    index = endpoint.index
                if self.tool == 'Knife':
                    if loop_in_knife and len(bm.verts) == len(self.mesh.vertices):
                        return
                    if not loop_in_knife and endpoint is None:
                        return
                    self.knife_guard["writing"] = True
                    try:
                        topology.write_mesh(bm, self.mesh)
                        self.knife_dirty = True
                        context.view_layer.update()
                    finally:
                        self.knife_guard["writing"] = False
                    if loop_in_knife:
                        clear_knife_anchor(context.workspace)
                else:
                    topology.write_mesh(bm, self.mesh)
                if endpoint is not None:
                    _KNIFE_ANCHORS[context.workspace.as_pointer()] = (
                        self.obj.session_uid, self.mesh.session_uid, len(self.mesh.vertices),
                        index, self.mesh.vertices[index].co[:])
                _CACHE.clear()
            else:
                return topology.unpack(bm)
        finally:
            bm.free()

    def knife_modal(self, context, event):
        global _PREVIEW
        if active(context) != self.obj or self.obj.data != self.mesh or not self.knife_guard["valid"]:
            # An external action took ownership of the mesh. Never overwrite it.
            self.close_knife(context, rollback=False)
            self.cancel(context)
            return {'FINISHED', 'PASS_THROUGH'}
        current = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        if not current or current.idname != 'builtin.retopo_knife':
            self.close_knife(context, rollback=False)
            self.cancel(context)
            return {'FINISHED', 'PASS_THROUGH'}
        if event.type in {'ESC', 'WINDOW_DEACTIVATE'}:
            self.close_knife(context, rollback=True, select=event.type == 'ESC')
            self.cancel(context)
            return {'CANCELLED'}
        if not self.knife_waiting:
            return None
        if event.value != 'PRESS':
            return {'PASS_THROUGH'}
        if event.type in {'RET', 'NUMPAD_ENTER', 'RIGHTMOUSE', 'Q'}:
            self.close_knife(context, rollback=False, select=True)
            self.cancel(context)
            return {'FINISHED'}
        p = Vector((event.mouse_x-self.knife_region.x, event.mouse_y-self.knife_region.y))
        if (event.type == 'LEFTMOUSE' and not any((event.alt, event.shift, event.oskey)) and
                0 <= p.x < self.knife_region.width and 0 <= p.y < self.knife_region.height):
            self.path = [p]
            self.ctrl = event.ctrl
            self.knife_waiting = False
            _PREVIEW = {"region": self.knife_region.as_pointer(), "object": self.obj, "path": self.path,
                        "tool": 'Knife', "gesture": 'LOOP' if self.ctrl else None, "result": None}
            return {'RUNNING_MODAL'}
        if event.type in {'LEFT_CTRL','RIGHT_CTRL','LEFT_SHIFT','RIGHT_SHIFT','LEFT_ALT','RIGHT_ALT',
                          'MIDDLEMOUSE','WHEELUPMOUSE','WHEELDOWNMOUSE'}:
            return {'PASS_THROUGH'}
        # Finish before forwarding other shortcuts, toolbar clicks, or editing operations.
        self.close_knife(context, rollback=False)
        self.cancel(context)
        return {'FINISHED', 'PASS_THROUGH'}

    def modal(self, context, event):
        global _PREVIEW
        if self.tool == 'Knife':
            result = self.knife_modal(context, event)
            if result is not None:
                return result
        finish_cut = (self.tool == 'Knife' and event.type in {'RIGHTMOUSE', 'RET', 'NUMPAD_ENTER'}
                      and event.value == 'PRESS')
        if (event.type in {'ESC', 'WINDOW_DEACTIVATE'} or (event.type == 'RIGHTMOUSE' and not finish_cut)
                or active(context) != self.obj or self.obj.data != self.mesh):
            self.cancel(context)
            return {'CANCELLED'}
        if event.type == 'Q' and event.value == 'PRESS' and not any((event.ctrl, event.alt, event.shift, event.oskey)):
            if self.tool == 'Knife':
                self.close_knife(context, rollback=False, select=True)
                self.cancel(context)
                return {'FINISHED'}
            self.cancel(context)
            bpy.ops.wm.tool_set_by_id(name="builtin.retopo_select")
            return {'CANCELLED'}
        p = Vector((event.mouse_region_x, event.mouse_region_y))
        self.target_snap = event.ctrl
        if event.type in {'LEFT_CTRL', 'RIGHT_CTRL'} and self.gesture == 'MOVE':
            self.update_component_drag(context)
            context.area.tag_redraw()
            return {'RUNNING_MODAL'}
        if event.type == 'MOUSEMOVE' and self.tool == 'Tweak':
            self.path[1:] = [p]
            self.calculate(context)
            context.area.tag_redraw()
            return {'RUNNING_MODAL'}
        if event.type == 'MOUSEMOVE' and (p - self.path[-1]).length >= 3:
            self.path.append(p)
            if self.tool == 'Relax':
                self.relax_to(context, p)
            elif self.tool in {'PolyPen', 'Select'}:
                self.update_component_drag(context)
            elif monotonic() - self.last_preview > 0.075:
                try:
                    _PREVIEW["result"] = self.calculate(context)
                except (ValueError, RuntimeError):
                    _PREVIEW["result"] = None
                self.last_preview = monotonic()
            context.area.tag_redraw()
        shift_release = (self.quick_relax and event.type in {'LEFT_SHIFT','RIGHT_SHIFT'} and
                         event.value == 'RELEASE' and not context.window.shift_held)
        if not (shift_release or finish_cut) and (event.type != 'LEFTMOUSE' or event.value != 'RELEASE'):
            return {'RUNNING_MODAL'}
        if shift_release and self.relax_stroke is None:
            self.cancel(context)
            return {'CANCELLED'}
        if p != self.path[-1]:
            self.path.append(p)
        try:
            if self.tool in {'PolyPen', 'Select'} and (self.gesture or (p - self.path[0]).length > 5):
                self.update_component_drag(context, commit=True)
            self.calculate(context, commit=True)
            if self.tool == 'Knife':
                if finish_cut:
                    self.close_knife(context, rollback=False, select=True)
                else:
                    self.knife_waiting = True
                    _PREVIEW = None
                    context.area.tag_redraw()
                    return {'RUNNING_MODAL'}
        except (ValueError, RuntimeError) as err:
            self.report({'INFO'}, str(err))
            self.cancel(context)
            return {'CANCELLED'}
        except Exception:
            self.cancel(context)
            raise
        self.cancel(context)
        return {'FINISHED'}


class RETOPOLOGY_OT_knife_cancel(Operator):
    bl_idname = "retopology.knife_cancel"
    bl_label = "Cancel Knife Cut"
    bl_description = "Cancel cutting and return to selection"

    @classmethod
    def poll(cls, context):
        return RETOPOLOGY_OT_knife_finish.poll(context)

    def execute(self, context):
        clear_knife_anchor(context.workspace)
        return bpy.ops.wm.tool_set_by_id(name="builtin.retopo_select")


class RETOPOLOGY_OT_knife_finish(Operator):
    bl_idname = "retopology.knife_finish"
    bl_label = "Finish Knife Cut"
    bl_description = "Keep the cut and return to the selection tool"

    @classmethod
    def poll(cls, context):
        if not active(context) or not context.area or context.area.type != 'VIEW_3D':
            return False
        tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        return bool(tool and tool.idname == 'builtin.retopo_knife')

    def execute(self, context):
        clear_knife_anchor(context.workspace)
        return bpy.ops.wm.tool_set_by_id(name="builtin.retopo_select")


def dissolve_triangle_junction(bm, vert):
    """Remove a triangle at a three-way junction while keeping the two face rows."""
    if not vert.is_manifold or vert.is_boundary or len(vert.link_edges) != 3 or len(vert.link_faces) != 3:
        return False
    triangles = [f for f in vert.link_faces if len(f.verts) == 3]
    if len(triangles) != 1 or any(f.hide for f in vert.link_faces):
        return False
    corners = [v for v in triangles[0].verts if v != vert]
    ends = [e.other_vert(vert) for e in vert.link_edges]
    upstream = next(v for v in ends if v not in corners)
    axis = (vert.co - upstream.co).normalized()
    # Continue the incoming row toward the triangle corner that changes
    # direction least. Only collapse when this actually removes the triangle
    # and leaves intact polygons, with no additional shared neighbors.
    candidates = []
    for target in corners:
        if target.hide or any(v in ends and v not in corners for v in
                              (e.other_vert(target) for e in target.link_edges)):
            continue
        alignment = axis.dot((target.co - vert.co).normalized())
        if alignment <= 0:
            continue
        quads = 0
        for face in vert.link_faces:
            if face == triangles[0]:
                continue
            ring = [target if v == vert else v for v in face.verts]
            ring = [v for i,v in enumerate(ring) if v != ring[i-1]]
            if len(set(ring)) != len(ring) or len(ring) < 3:
                break
            old_normal = geometry.normal([v.co for v in face.verts])
            if geometry.normal([v.co for v in ring]).dot(old_normal) <= 0:
                break
            quads += len(ring) == 4
        else:
            candidates.append(((quads, alignment), target))
    if not candidates:
        return False
    target = max(candidates, key=lambda item: item[0])[1]
    bmesh.ops.weld_verts(bm, targetmap={vert: target})
    return True


def dissolve_selected(bm, domains):
    """Dissolve explicit components, excluding the edges and points implied by faces."""
    faces = {f for f in bm.faces if f.select and not f.hide} if 'FACE' in domains else set()
    edges = {e for e in bm.edges if e.select and not e.hide} if 'EDGE' in domains else set()
    verts = {v for v in bm.verts if v.select and not v.hide} if 'VERT' in domains else set()
    # A wire endpoint has no face fan to dissolve. Delete selected tips and
    # entire selected loose components, preserving unselected neighbors.
    loose = {v for v in verts if not v.link_faces and all(e.is_wire for e in v.link_edges)}
    remove = {v for v in loose if len(v.link_edges) != 2 and not any(e.hide for e in v.link_edges)}
    pending = loose.copy()
    while pending:
        seed = pending.pop()
        group = {seed}
        stack = [seed]
        whole = True
        while stack:
            v = stack.pop()
            for edge in v.link_edges:
                other = edge.other_vert(v)
                if edge.hide or other not in loose:
                    whole = False
                elif other in pending:
                    pending.remove(other)
                    group.add(other)
                    stack.append(other)
        if whole:
            remove.update(group)
    if 'VERT' in domains and verts:
        # A vertex loop has the same seam as an edge loop. Dissolving its
        # vertices individually instead joins faces along the length of the strip.
        implied = {e for v in verts for e in v.link_edges
                   if e.is_manifold and not e.hide and e.other_vert(v) in verts}
        while implied:
            pending = [implied.pop()]
            chain = set()
            while pending:
                edge = pending.pop()
                chain.add(edge)
                for vert in edge.verts:
                    for adjacent in vert.link_edges:
                        if adjacent in implied:
                            implied.remove(adjacent)
                            pending.append(adjacent)
            # Each adjacent quad must be consumed by only one seam edge.
            adjacent_faces = [f for e in chain for f in e.link_faces]
            if (len(set(adjacent_faces)) == len(adjacent_faces)
                    and all(len(f.verts) == 4 for f in adjacent_faces)
                    and all(sum(edge in chain for edge in v.link_edges) <= 2
                            for e in chain for v in e.verts)):
                edges.update(chain)
    verts.difference_update(v for e in edges for v in e.verts)
    verts.difference_update(v for f in faces for v in f.verts)
    edges.difference_update(e for f in faces for e in f.edges)

    if not (verts or edges or faces or remove):
        return False
    before = (len(bm.verts), len(bm.edges), len(bm.faces))
    if remove:
        bmesh.ops.delete(bm, geom=list(remove), context='VERTS')
        verts.difference_update(remove)
    if faces:
        bmesh.ops.dissolve_faces(bm, faces=list(faces), use_verts=False)
    shared = [e for e in edges if e.is_valid and e.is_manifold]
    if shared:
        seam = {v for edge in shared for v in edge.verts}
        bmesh.ops.dissolve_edges(bm, edges=shared, use_verts=False)
        redundant = [v for v in seam if v.is_valid and len(v.link_edges) == 2 and v.link_faces]
        if redundant:
            bmesh.ops.dissolve_verts(bm, verts=redundant, use_face_split=False, use_boundary_tear=False)
    # Simplify a selected wire chain through its interior points. Keep its ends
    # and junctions, including any connections to the surface.
    wires = {e for e in edges if e.is_valid and e.is_wire}
    verts.update(v for e in wires for v in e.verts
                 if len(v.link_edges) == 2 and all(other in wires for other in v.link_edges))
    bm.verts.index_update()
    ordered = sorted((v for v in verts if v.is_valid), key=lambda v: (v.is_boundary, v.index))
    for v in ordered:
        if not v.is_valid:
            continue
        if not v.link_faces:
            if not v.link_edges:
                bm.verts.remove(v)
                continue
            if len(v.link_edges) != 2:
                continue
        else:
            if not v.is_manifold or (len(v.link_faces) == 1 and len(v.link_faces[0].verts) == 3):
                continue
            if len(ordered) > 1 and v.is_boundary:
                # Keep outline corners when simplifying a whole region. Straight
                # intermediate vertices along the boundary can still dissolve.
                directions = [(e.other_vert(v).co-v.co).normalized() for e in v.link_edges if e.is_boundary]
                if len(directions) != 2 or directions[0].dot(directions[1]) > -0.9999:
                    continue
        if len(ordered) == 1 and dissolve_triangle_junction(bm, v):
            continue
        bmesh.ops.dissolve_verts(bm, verts=[v], use_face_split=False, use_boundary_tear=False)
    after = (len(bm.verts), len(bm.edges), len(bm.faces))
    return after != before and not (before[2] and not after[2])


def delete_retopology_faces(context, bm, faces):
    obj = context.object
    draft = patch_tool.read_draft(obj) if obj.retopo_patch_draft else None
    if draft:
        # Hold BMesh element references while deletion compacts the mesh indices.
        patch_tool.refresh_geometry(obj.data, draft['lines'])
        bound = patch_tool.bound_nodes(draft['lines'])
        held = {i for line in draft['lines'].values() for i in line.get('verts', ())}
        bm.verts.ensure_lookup_table()
        held = {i: bm.verts[i] for i in held.union(bound.values())}
    bmesh.ops.delete(bm, geom=faces, context='FACES')
    # Flush from faces so shared vertices cannot reselect a surviving neighbor.
    bm.select_mode = {'FACE'}
    bm.select_flush_mode()
    if draft:
        bm.verts.index_update()
        for line in draft['lines'].values():
            ids = line.get('verts', ())
            if ids:
                path = [held[i] for i in ids]
                if all(v.is_valid for v in path) and all(bm.edges.get((v, w)) for v, w in zip(path, path[1:])):
                    line['verts'] = [v.index for v in path]
                else:
                    # Retain the drawing when the mesh boundary it tracked was deleted.
                    del line['verts']
            line['anchors'] = {n: held[bound[n]].index for n in line['nodes']
                               if n in bound and held[bound[n]].is_valid}
    bm.normal_update()
    bm.to_mesh(obj.data)
    obj.data.update()
    if draft:
        patch_tool.persist(context, draft)


class RETOPOLOGY_OT_selection(Operator):
    bl_idname = "retopology.selection"
    bl_label = "Edit Retopology Selection"
    bl_options = {'UNDO'}

    action: EnumProperty(items=(('ALL', "Select All", ""), ('NONE', "Deselect All", ""),
                                ('DELETE_FACES', "Delete Faces", "Remove the selected faces"),
                                ('DELETE', "Delete or Dissolve", "Delete selected faces in face mode, or dissolve selected edges and vertices"),
                                ('DISSOLVE', "Dissolve Selected", "Dissolve topology while preserving the surface")))

    @classmethod
    def poll(cls, context):
        obj = active(context)
        return bool(obj and obj.data.is_editable)

    def execute(self, context):
        obj = active(context)
        bm = topology.from_mesh(obj.data)
        domains = context.scene.retopology_select_mode
        try:
            faces = ([f for f in bm.faces if f.select and not f.hide]
                     if self.action == 'DELETE_FACES' or (self.action == 'DELETE' and 'FACE' in domains) else [])
            if self.action == 'DELETE_FACES' and not faces:
                return {'CANCELLED'}
            if faces:
                try:
                    delete_retopology_faces(context, bm, faces)
                except ValueError as error:
                    self.report({'WARNING'}, str(error))
                    return {'CANCELLED'}
            else:
                if self.action in {'DELETE', 'DISSOLVE'}:
                    if not dissolve_selected(bm, domains):
                        return {'CANCELLED'}
                else:
                    topology.select(bm, bm.verts if self.action == 'ALL' else ())
                topology.write_mesh(bm, obj.data)
            clear_knife_anchor(context.workspace)
            _CACHE.clear()
        finally:
            bm.free()
        return {'FINISHED'}


def target_poll(slot, obj):
    owner = slot.id_data
    return valid_target(owner, obj) and not any(s.object == obj and s != slot for s in owner.retopology_targets)


class RetopologyTarget(PropertyGroup):
    object: PointerProperty(name="Target Mesh", type=bpy.types.Object, poll=target_poll)


class OBJECT_OT_retopo_mesh_add(Operator):
    bl_idname = "object.retopo_mesh_add"
    bl_label = "Retopo Mesh"
    bl_description = "Create an empty Retopo Mesh and use the selected meshes as snapping targets"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.collection is not None and context.collection.is_editable

    def execute(self, context):
        selected = list(context.selected_objects)
        previous = context.view_layer.objects.active
        mesh = bpy.data.meshes.new("Retopo Mesh")
        obj = None
        try:
            obj = bpy.data.objects.new("Retopo Mesh", mesh)
            obj["_is_retopo_mesh"] = True
            obj.color = (0.018, 0.55, 0.75, 1.0)
            context.collection.objects.link(obj)
            obj.location = context.scene.cursor.location
            for target in selected:
                if valid_target(obj, target):
                    obj.retopology_targets.add().object = target
                target.select_set(False)
            if context.space_data and context.space_data.type == 'VIEW_3D' and context.space_data.local_view:
                obj.local_view_set(context.space_data, True)
            context.view_layer.objects.active = obj
            obj.select_set(True)
            context.scene.retopology_select_mode = {'VERT','EDGE'}
            if bpy.ops.object.mode_set(mode='RETOPOLOGY') != {'FINISHED'}:
                raise RuntimeError("Could not enter Retopology mode")
        except Exception:
            if obj:
                bpy.data.objects.remove(obj, do_unlink=True)
            bpy.data.meshes.remove(mesh)
            context.view_layer.objects.active = previous
            for item in selected:
                item.select_set(True)
            raise
        return {'FINISHED'}


class RETOPOLOGY_OT_target_add(Operator):
    bl_idname = "retopology.target_add"
    bl_label = "Add Target"
    bl_description = "Add a target slot, then pick a mesh with the eyedropper"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return is_retopo(context.object) and context.object.is_editable

    def execute(self, context):
        context.object.retopology_targets.add()
        return {'FINISHED'}


class RETOPOLOGY_OT_target_remove(Operator):
    bl_idname = "retopology.target_remove"
    bl_label = "Remove Target"
    bl_options = {'UNDO'}
    index: IntProperty(min=0)

    @classmethod
    def poll(cls, context):
        return is_retopo(context.object) and context.object.is_editable

    def execute(self, context):
        slots = context.object.retopology_targets
        if self.index >= len(slots):
            return {'CANCELLED'}
        slots.remove(self.index)
        return {'FINISHED'}


def draw_targets(layout, obj):
    for i, slot in enumerate(obj.retopology_targets):
        row = layout.row(align=True)
        row.prop(slot, "object", text="")
        row.operator("retopology.target_remove", text="", icon='X').index = i
    layout.operator("retopology.target_add", icon='ADD')


class DATA_PT_retopology_targets(Panel):
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "data"
    bl_label = "Retopology Targets"

    @classmethod
    def poll(cls, context):
        return is_retopo(context.object)

    def draw(self, context):
        draw_targets(self.layout, context.object)


class VIEW3D_PT_retopology_targets(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'HEADER'
    bl_label = "Retopology Targets"

    def draw(self, context):
        draw_targets(self.layout, context.object)


class VIEW3D_PT_retopology_strokes(Panel):
    bl_label = "Strokes Settings"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'HEADER'

    def draw(self, context):
        col = self.layout.column()
        for prop in ("adapt", "smoothing", "spacing", "circle", "handles"):
            col.prop(context.scene, "retopology_stroke_" + prop)


class RETOPOLOGY_OT_brush_pin(Operator):
    bl_idname = "retopology.brush_pin"
    bl_label = "Pin Selected Vertices"
    bl_options = {'UNDO'}

    clear: BoolProperty(default=False, options={'SKIP_SAVE'})

    @classmethod
    def description(cls, context, properties):
        if properties.clear:
            return "Allow Relax and Tweak to move the selected vertices again"
        return "Keep the selected vertices in place when using Relax or Tweak"

    @classmethod
    def poll(cls, context):
        obj = active(context)
        return bool(obj and obj.data.is_editable)

    def execute(self, context):
        mesh = context.object.data
        selected = pen.mask(mesh, 0)
        hidden = mesh.attributes.get(".hide_vert")
        if hidden:
            selected &= ~mesh_array(hidden.data, "value", 1, np.bool_).ravel()
        if not selected.any():
            self.report({'INFO'}, "Select vertices to pin or unpin")
            return {'CANCELLED'}
        attr = mesh.attributes.get(_BRUSH_PIN)
        if attr is None:
            if self.clear:
                return {'CANCELLED'}
            attr = mesh.attributes.new(_BRUSH_PIN, 'BOOLEAN', 'POINT')
        values = mesh_array(attr.data, "value", 1, np.bool_).ravel()
        value = not self.clear
        if np.all(values[selected] == value):
            return {'CANCELLED'}
        values[selected] = value
        if values.any():
            attr.data.foreach_set("value", values)
        else:
            mesh.attributes.remove(attr)
        mesh.update()
        _CACHE.clear()
        return {'FINISHED'}


def draw_brush_pins(layout, *, compact=False):
    for clear, label, icon in ((False, "Pin Selected Vertices", 'PINNED'),
                               (True, "Unpin Selected Vertices", 'UNPINNED')):
        layout.operator("retopology.brush_pin", text="" if compact else label, icon=icon).clear = clear


class RETOPOLOGY_MT_context(Menu):
    bl_label = "Retopology"

    def draw(self, context):
        row = self.layout.row()
        row.operator_context = 'INVOKE_DEFAULT'
        row.operator("retopology.cleanup", icon='BRUSH_DATA')
        self.layout.operator("retopology.slide")
        bevel = self.layout.row()
        bevel.operator_context = 'INVOKE_DEFAULT'
        bevel.operator("retopology.bevel")
        draw_brush_pins(self.layout)
        if 'FACE' in context.scene.retopology_select_mode:
            self.layout.operator("retopology.selection", text="Delete Faces", icon='X').action = 'DELETE_FACES'
        self.layout.operator("retopology.selection", text="Dissolve Selected", icon='REMOVE').action = 'DISSOLVE'
        self.layout.operator("object.mode_set", text="Finish Retopology", icon='CHECKMARK').mode = 'OBJECT'


@persistent
def invalidate_geometry(scene, depsgraph):
    if _PREVIEW and _PREVIEW["tool"] == 'Bevel':
        mesh = _PREVIEW["object"].data
        if any(change.is_updated_geometry and change.id.original == mesh for change in depsgraph.updates):
            _PREVIEW["valid"] = False
    if _KNIFE_SESSIONS:
        for change in depsgraph.updates:
            if change.is_updated_geometry and isinstance(change.id, bpy.types.Mesh):
                guard = _KNIFE_SESSIONS.get(change.id.original.session_uid)
                if guard and not guard["writing"]:
                    guard["valid"] = False
    if not (_CACHE or _WORLD_TREES):
        return
    for change in depsgraph.updates:
        if not (change.is_updated_geometry or change.is_updated_transform):
            continue
        if isinstance(change.id, bpy.types.Object):
            _WORLD_TREES.pop(change.id.original.session_uid, None)
            if change.id.type == 'MESH' and is_retopo(change.id):
                _CACHE.clear()
        elif isinstance(change.id, bpy.types.Mesh):
            mesh_id = change.id.original.session_uid
            if _CACHE.get("key", (None,))[0] == mesh_id:
                _CACHE.clear()
            for key, cached in list(_WORLD_TREES.items()):
                if cached[0] == mesh_id:
                    del _WORLD_TREES[key]


@persistent
def reset_cache(*args):
    global _PREVIEW
    pen.clear_preceding_click()
    _CACHE.clear()
    _WORLD_TREES.clear()
    _TOOL_PREVIEWS.clear()
    _KNIFE_ANCHORS.clear()
    for guard in _KNIFE_SESSIONS.values():
        guard["valid"] = False
    _PREVIEW = None


classes = (RetopologyTarget, OBJECT_OT_retopo_mesh_add, RETOPOLOGY_OT_target_add,
           RETOPOLOGY_OT_target_remove, DATA_PT_retopology_targets, VIEW3D_PT_retopology_targets,
           RETOPOLOGY_OT_stroke, RETOPOLOGY_OT_refresh_cursor, RETOPOLOGY_OT_select_loop, RETOPOLOGY_OT_select_path, RETOPOLOGY_OT_select_mode, RETOPOLOGY_OT_selection, RETOPOLOGY_OT_knife_finish, RETOPOLOGY_OT_knife_cancel, RETOPOLOGY_OT_cleanup,
           strokes.RETOPOLOGY_OT_strokes_draw, strokes.RETOPOLOGY_OT_strokes_adjust, strokes.RETOPOLOGY_OT_strokes_radius,
           strips.RETOPOLOGY_OT_polystrip_insert, strips.RETOPOLOGY_OT_polystrip_handle, strips.RETOPOLOGY_OT_polystrip_adjust_last, strips.RETOPOLOGY_OT_polystrip_adjust,
           strips.RETOPOLOGY_OT_polystrip_controls, strips.VIEW3D_PT_polystrip_settings,
           RETOPOLOGY_OT_select_linked_pick, RETOPOLOGY_OT_select_paint,
           loops.RETOPOLOGY_OT_loop_count, loops.RETOPOLOGY_OT_loop_insert,
           bevel_tool.RETOPOLOGY_OT_bevel, RETOPOLOGY_OT_slide, VIEW3D_PT_retopology_strokes, RETOPOLOGY_OT_brush_pin, RETOPOLOGY_MT_context) + patch_tool.classes + mirror.classes + mesh_settings.classes


def saved_brush_radius(scene, value, is_set):
    if not is_set and scene.is_property_set("retopo_patch_brush_radius"):
        return scene.retopo_patch_brush_radius
    return value


def register():
    global _PEN_CURSOR
    patch_tool.register_props()
    mirror.register_props()
    mesh_settings.register_props()
    bpy.types.Scene.retopology_select_mode = EnumProperty(
        name="Selection Mode", items=[(d,d.title(),"",1 << i) for i,d in enumerate(pen.DOMAINS)],
        options={'ENUM_FLAG'}, default={'VERT','EDGE'})
    bpy.types.Object.retopology_targets = CollectionProperty(type=RetopologyTarget)
    bpy.app.handlers.depsgraph_update_post.append(invalidate_geometry)
    for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        handlers.append(reset_cache)
    bpy.types.Scene.retopology_pen_mode = EnumProperty(name="Insert", items=(
        ('MIXED', "Tri / Quad", "Create a triangle, then extend it into a quad"),
        ('QUAD', "Quad Insert", "Extend a boundary edge with a quad, snapping corners or bridging to another edge"),
        ('TRI', "Triangle Only", "Create one triangle per click from a selected edge"),
        ('EDGE', "Edge Only", "Draw a connected chain of edges"),
        ('VERTEX', "Vertex Only", "Insert individual vertices"),
    ))
    bpy.types.Scene.retopology_bridge_rows = IntProperty(name="Bridge Rows", default=1, min=1, max=64)
    bpy.types.Scene.retopology_relax_curvature = FloatProperty(
        name="Curvature Adaptivity", description="Concentrate existing vertices where the target surface bends; zero uses uniform relaxation",
        default=0., min=0., max=1., subtype='FACTOR')
    bpy.types.Scene.retopology_strength = FloatProperty(name="Strength", min=0, max=1, default=.45,
                                                       subtype='FACTOR')
    bpy.types.Scene.retopology_stroke_handles = BoolProperty(name="Curve Handles", default=True)
    bpy.types.Scene.retopology_stroke_method = EnumProperty(name="Count Method", items=strokes.COUNT_METHODS, default='AVERAGE')
    bpy.types.Scene.retopology_stroke_count = IntProperty(name="Count",default=4,min=0,max=256)
    bpy.types.Scene.retopology_stroke_length = FloatProperty(name="Length",default=.1,min=.000001,subtype='DISTANCE')
    bpy.types.Scene.retopology_stroke_adapt = BoolProperty(name="Adapt to Curvature",default=True)
    bpy.types.Scene.retopology_stroke_smoothing = FloatProperty(name="Smoothing",default=.5,min=0,max=1)
    bpy.types.Scene.retopology_stroke_spacing = FloatProperty(name="Spacing Bias",default=0,min=-2,max=2)
    bpy.types.Scene.retopology_stroke_circle = FloatProperty(name="Circularize",default=0,min=0,max=1)
    bpy.types.Scene.retopology_strip_handles = BoolProperty(name="Curve Handles", default=True)
    bpy.types.Scene.retopology_strip_angle = FloatProperty(name="Split Angle", default=1.04719755,
                                                          min=.01, max=3.14159, subtype='ANGLE')
    bpy.types.Scene.retopology_strip_size = EnumProperty(name="Size Method",items=(
        ('ATTACH',"From Face","Use the width of the attached edge"),('BRUSH',"Brush","Use the brush diameter"),
        ('WORLD',"Fixed Width","Use a distance in world space")))
    bpy.types.Scene.retopology_strip_width = FloatProperty(name="Width",default=.2,min=.000001,subtype='DISTANCE')
    bpy.types.Scene.retopology_strip_action = EnumProperty(name="Action", items=(
        ('DRAW', "Draw", "Draw a strip"), ('BEND', "Bend", "Move a strip handle")))
    bpy.types.Scene.retopology_radius = IntProperty(name="Brush Radius", default=30, min=4, max=300,
                                                   subtype='PIXEL', get_transform=saved_brush_radius)
    bpy.types.Scene.retopology_loop_cuts = IntProperty(name="Number of Cuts", default=1, min=1, max=64)
    bpy.types.Scene.retopology_spans = IntProperty(name="Vertices", default=12, min=3, max=128)
    if not bpy.app.background:
        _PEN_CURSOR = bpy.types.WindowManager.draw_cursor_add(draw_pen_cursor, (), 'VIEW_3D', 'WINDOW')
        for callback, stage in ((draw_topology, 'POST_VIEW'), (draw_stroke, 'POST_PIXEL')):
            _HANDLERS.append(SpaceView3D.draw_handler_add(callback, (), 'WINDOW', stage))


def unregister():
    global _PEN_CURSOR
    mesh_settings.unregister_props()
    mirror.unregister_props()
    patch_tool.unregister_props()
    if _PEN_CURSOR is not None:
        bpy.types.WindowManager.draw_cursor_remove(_PEN_CURSOR)
        _PEN_CURSOR = None
    del bpy.types.Scene.retopology_select_mode
    for handler in _HANDLERS:
        SpaceView3D.draw_handler_remove(handler, 'WINDOW')
    _HANDLERS.clear()
    _CACHE.clear()
    del bpy.types.Scene.retopology_loop_cuts
    del bpy.types.Scene.retopology_spans
    del bpy.types.Scene.retopology_pen_mode
    del bpy.types.Scene.retopology_bridge_rows
    del bpy.types.Scene.retopology_relax_curvature
    del bpy.types.Scene.retopology_strength
    for name in ("method","count","length","adapt","smoothing","spacing","circle","handles"):
        delattr(bpy.types.Scene, "retopology_stroke_"+name)
    del bpy.types.Scene.retopology_strip_handles
    del bpy.types.Scene.retopology_strip_angle
    del bpy.types.Scene.retopology_strip_size
    del bpy.types.Scene.retopology_strip_width
    del bpy.types.Scene.retopology_strip_action
    del bpy.types.Scene.retopology_radius
    bpy.app.handlers.depsgraph_update_post.remove(invalidate_geometry)
    for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        handlers.remove(reset_cache)
    reset_cache()
    del bpy.types.Object.retopology_targets
