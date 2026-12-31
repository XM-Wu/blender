# SPDX-License-Identifier: GPL-2.0-or-later
"""Draw and resample cross sections on the evaluated retopology target."""

from time import monotonic

import blf
import bmesh
import bpy
import numpy as np
from bpy.props import BoolProperty, FloatVectorProperty, IntProperty, StringProperty
from bpy.types import Operator
from mathutils import Vector

import retopology_geometry as topology


def constrained_end(start, cursor, shift):
    if not shift:
        return cursor
    dx, dy = cursor - start
    return Vector((cursor.x, start.y) if abs(dx) >= abs(dy) else (start.x, cursor.y))


def cutting_plane(surface, path):
    picked = surface.pick((path[0] + path[-1]) / 2)
    if picked is None:
        raise ValueError("Draw across a visible target mesh")
    target, origin = picked
    a, b = surface.ray(path[0]), surface.ray(path[-1])
    normal = a[1].cross(b[1]) if surface.view.is_perspective else (b[0] - a[0]).cross(a[1])
    if normal.length_squared < 1e-14:
        raise ValueError("Drag across the source to define a section")
    return target, origin, normal.normalized()


def closed_rings(edges):
    """Separate disconnected loops. Never take a sub-loop of a branched boundary."""
    pending = set(edges)
    while pending:
        group = [pending.pop()]
        for edge in group:
            for v in edge.verts:
                for other in v.link_edges:
                    if other in pending:
                        pending.remove(other)
                        group.append(other)
        row, closed = topology.chain(group)
        if closed and not any(v.hide for v in row):
            yield row


def tube_ends(bm, selected=()):
    """Find complete outer rows of quad strips, optionally starting at an inserted loop."""
    if selected:
        # Follow opposite edges through quads from an inserted contour or
        # either end, so a neighboring tube cannot take the stroke.
        _, closed = topology.chain(selected)
        if not closed or any(e.hide or not (e.is_boundary or e.is_manifold) for e in selected):
            return
        edges = set(selected)
        stack = list(selected)
        while stack:
            edge = stack.pop()
            for loop in edge.link_loops:
                if loop.face.hide or len(loop.face.verts) != 4:
                    continue
                opposite = loop.link_loop_next.link_loop_next.edge
                if not opposite.hide and opposite not in edges:
                    edges.add(opposite)
                    stack.append(opposite)
    else:
        edges = bm.edges
    for row in closed_rings(e for e in edges if e.is_boundary and not e.hide):
        if selected and len(row) != len(selected):
            continue
        if any(len(v.link_edges) != 3 or len(v.link_faces) != 2 or
               any(f.hide or len(f.verts) != 4 for f in v.link_faces) for v in row):
            continue
        # Each boundary vertex must lead to one distinct vertex in the next row.
        rim = set(row)
        inner = [e.other_vert(v) for v in row for e in v.link_edges if e.other_vert(v) not in rim and not e.hide]
        if len(inner) != len(row) or len(set(inner)) != len(row) or any(v.hide for v in inner):
            continue
        if all(bm.edges.get((inner[i - 1], v)) for i, v in enumerate(inner)):
            yield row, inner


def matching_end(ends, points, surface, target, *, same_count=False):
    """Only extend a nearby, coaxial tube outwards. Ambiguous gaps stay open."""
    if not ends:
        return []
    linear = surface.matrix.to_3x3()
    center = sum(points, Vector()) / len(points)
    radius = sum((linear @ (p - center)).length for p in points) / len(points)
    match = []
    for row, inner in ends:
        if same_count and len(row) != len(points):
            continue
        middle = sum((v.co for v in row), Vector()) / len(row)
        axis = linear @ (middle - sum((v.co for v in inner), Vector()) / len(inner))
        gap = linear @ (center - middle)
        outward = axis.normalized()
        height = gap.dot(outward)
        if height <= 0 or height < .8 * gap.length:
            continue
        spacing = sum((linear @ (v.co - row[i - 1].co)).length for i, v in enumerate(row)) / len(row)
        if height > max(2 * axis.length, 1.5 * spacing) or (gap - height * outward).length > .35 * radius:
            continue
        old_radius = sum((linear @ (v.co - middle)).length for v in row) / len(row)
        if not .7 * old_radius <= radius <= 1.3 * old_radius:
            continue
        if any((linear @ (p - middle)).dot(outward) <= 0 for p in points):
            continue
        if not all(surface.on_target(v.co, target) for v in row):
            continue
        if match:
            return []
        match = row
    return match


class Cage:
    """Read the unchanged editable mesh once per drag. Only commit modifies the BMesh."""

    def __init__(self, bm, mesh=None):
        self.bm = bm
        prior, closed = topology.selected_chain(bm)
        self.selected = prior if closed else []
        selected = [e for e in bm.edges if e.select]
        self.ends = list(tube_ends(bm, selected)) if selected or not any(v.select for v in bm.verts) else []
        bm.edges.ensure_lookup_table()
        if mesh is None:
            bm.verts.index_update()
            self.points = np.asarray([v.co[:] for v in bm.verts], dtype=np.float32).reshape(-1, 3)
            self.edges = np.asarray([(e.verts[0].index, e.verts[1].index) for e in bm.edges],
                                    dtype=np.int32).reshape(-1, 2)
        else:
            from .retopology import mesh_array
            self.points = mesh_array(mesh.vertices, "co", 3, np.float32)
            self.edges = mesh_array(mesh.edges, "vertices", 2, np.int32)

    def crossings(self, surface, target, origin, normal):
        # Consider only edges which straddle the plane. Check the whole quad
        # strip before interpreting a stroke as an insertion into a tube.
        if not len(self.edges):
            return []
        distances = np.einsum('ij,j->i', self.points - np.asarray(origin, np.float32),
                              np.asarray(normal, np.float32))
        d0, d1 = distances[self.edges.T]
        cuts = {}
        for i in np.flatnonzero(d0 * d1 < 0):
            edge = self.bm.edges[int(i)]
            a, b = edge.verts
            if surface.on_target(a.co, target) and surface.on_target(b.co, target):
                da, db = distances[a.index], distances[b.index]
                cuts[edge] = (edge, a, float(da / (da - db)))
        if not cuts:
            return []
        first = min(cuts, key=lambda e: (e.verts[0].co.lerp(e.verts[1].co, cuts[e][2]) - origin).length_squared)
        family = [e for e, _, _ in topology.loop_crossings(first, first.verts[0], .5)]
        if len(family) < 3 or any(e not in cuts or len(e.link_faces) != 2 for e in family):
            return []
        return [cuts[e] for e in family]

    def section(self, surface, target, origin, normal):
        self.cuts = self.crossings(surface, target, origin, normal)
        self.bridge = False
        if self.cuts:
            return
        self.prior = self.selected if any(surface.on_target(v.co, target) for v in self.selected) else []
        to_owner = surface.inverse @ target.world
        local_normal = to_owner.to_3x3().transposed() @ normal
        section = topology.contour_section(target.obj.data, to_owner.inverted() @ origin, local_normal.normalized())
        self.path = section
        self.to_owner = to_owner
        if self.ends:
            probe = [to_owner @ p for p in topology.sample(section, 16, True)]
            # Drawing back past the first end should not bridge from a
            # selected far end across the entire tube.
            self.prior = matching_end(self.ends, probe, surface, target) or self.prior
        self.bridge = bool(self.prior)

    def sample(self, surface, target, count):
        if self.cuts:
            return len(self.cuts)
        count = len(self.prior) if self.bridge else count
        points = [self.to_owner @ p for p in topology.sample(self.path, count, True)]
        if surface.offset:
            # Keep the offset on this target, even where another one overlaps.
            for i, co in enumerate(points):
                found = target.nearest(surface.matrix @ co)
                if found is not None:
                    world, normal = found
                    points[i] = surface.inverse @ (world + normal.normalized() * surface.offset)
        self.row = [surface.mirror_clip.point(p) for p in points]
        return count

    def preview(self, surface):
        if self.cuts:
            points, faces = [], {}
            for i, (edge, a, t) in enumerate(self.cuts):
                b = edge.other_vert(a)
                p = a.co if t < .001 else b.co if t > .999 else surface.project(a.co.lerp(b.co, t))
                points.append(p[:])
                for f in edge.link_faces:
                    faces.setdefault(f, []).append(i)
            segments = [tuple(pair) for pair in faces.values() if len(pair) == 2]
            return points, segments, [], list(range(len(points)))
        # The existing cage keeps its GPU buffers. Only the new ring and
        # the strip between the two sections need a dynamic preview.
        bm = bmesh.new()
        try:
            # Preview triangles are double-sided. Resolve winding on commit.
            def normal(_):
                return Vector()

            if self.bridge:
                topology.add_row(bm, [v.co for v in self.prior], True, normal)
            topology.add_row(bm, self.row, True, normal)
            return topology.unpack(bm)
        finally:
            bm.free()

    def commit(self, surface):
        if self.cuts:
            topology.split_crossings(self.bm, self.cuts, surface.project)
        else:
            if self.prior != self.selected:
                # add_row reads the BMesh selection again. Pass it the very
                # same endpoint used by the preview, not the interior loop.
                topology.select(self.bm, self.prior if self.bridge else ())
            topology.add_row(self.bm, self.row, True, surface.normal)


def count_label(preview):
    text = "{} vertices (matched)" if preview["matched"] else "{} vertices"
    return bpy.app.translations.pgettext_iface(text).format(preview["count"])


def draw_count(context, preview):
    scale = context.preferences.system.ui_scale
    x, y = preview["path"][-1]
    text = count_label(preview)
    blf.size(0, 14 * scale)
    w, h = blf.dimensions(0, text)
    pad = 12 * scale
    blf.position(0, max(pad, min(x + pad, context.region.width - w - pad)),
                 max(pad, min(y + pad, context.region.height - h - pad)), 0)
    blf.enable(0, blf.SHADOW)
    try:
        blf.shadow(0, 6, 0, 0, 0, 1)
        blf.shadow_offset(0, 0, 0)
        blf.color(0, 1, .85, .28, 1)
        blf.draw(0, text)
    finally:
        blf.disable(0, blf.SHADOW)


def bridge_selected(bm, surface):
    """Repair an already drawn loose contour without moving or duplicating either ring."""
    invalid = "Select a loose contour or two open rings with matching vertex counts"
    edges = [e for e in bm.edges if e.select and not e.hide]
    if not edges:
        edges = [e for e in bm.edges if not e.hide and all(v.select for v in e.verts)]
    rings = list(closed_rings(edges))
    if (len(rings) not in {1, 2} or sum(map(len, rings)) != len(edges) or
            any(len(e.link_faces) > 1 for e in edges)):
        raise ValueError(invalid)
    row = rings[0]
    if len(rings) == 1:
        if any(len(v.link_edges) != 2 or v.link_faces for v in row):
            raise ValueError(invalid)
        hit = surface.nearest(row[0].co)
        if not hit or not all(surface.on_target(v.co, hit[0]) for v in row):
            raise ValueError("No unambiguous matching boundary nearby")
        prior = matching_end(list(tube_ends(bm)), [v.co for v in row], surface, hit[0], same_count=True)
        if not prior:
            raise ValueError("No unambiguous matching boundary nearby")
    else:
        prior = rings[1]
        existing = set(prior)
        if len(prior) != len(row) or any(e.other_vert(v) in existing for v in row for e in v.link_edges):
            raise ValueError(invalid)
    topology.bridge(bm, prior, row, True, surface.normal)
    if (any(f.calc_area() == 0 for v in row for f in v.link_faces) or
            any(e.is_manifold and not e.is_contiguous for v in row + prior for e in v.link_edges)):
        raise ValueError(invalid)
    topology.select(bm, row)


class RETOPOLOGY_OT_contour_bridge(Operator):
    bl_idname = "retopology.contour_bridge"
    bl_label = "Bridge Contour Rings"
    bl_description = "Connect a loose contour to the nearest matching open ring, or bridge two selected rings"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, ctx):
        return bool(ctx.mode == 'RETOPOLOGY' and ctx.object and ctx.object.data.is_editable)

    def execute(self, ctx):
        from . import retopology as rt
        mesh = ctx.object.data
        bm = topology.from_mesh(mesh)
        try:
            bridge_selected(bm, rt.Surface(ctx))
            topology.write_mesh(bm, mesh)
        except (ValueError, RuntimeError) as error:
            self.report({'INFO'}, str(error))
            return {'CANCELLED'}
        finally:
            bm.free()
        rt._CACHE.clear()
        return {'FINISHED'}


class ContourTool:
    @classmethod
    def poll(cls, ctx):
        if ctx.mode != 'RETOPOLOGY' or not ctx.region_data or not ctx.object.data.is_editable:
            return False
        tool = ctx.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        return bool(tool and tool.idname == 'builtin.retopo_contours')


class RETOPOLOGY_OT_contour_draw(ContourTool, Operator):
    bl_idname = "retopology.contour_draw"
    bl_label = "Draw Contour"
    bl_options = {'REGISTER', 'UNDO', 'BLOCKING'}

    count: IntProperty(name="Vertices", min=3, max=128, default=12, options={'SKIP_SAVE'})
    owner_key: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})
    target_id: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})
    origin: FloatVectorProperty(size=3, options={'HIDDEN', 'SKIP_SAVE'})
    normal: FloatVectorProperty(size=3, options={'HIDDEN', 'SKIP_SAVE'})
    matched: BoolProperty(options={'HIDDEN', 'SKIP_SAVE'})

    def draw(self, context):
        if self.matched:
            self.layout.label(text="Bridged contours match the existing ring", icon='LOCKED')
        else:
            self.layout.prop(self, "count")

    def invoke(self, ctx, event):
        from . import retopology as rt
        if not rt.Surface(ctx).targets:
            self.report({'INFO'}, "Add a visible mesh in Retopology Targets")
            return {'CANCELLED'}
        self.owner = ctx.object
        self.mesh = self.owner.data
        self.owner_key = f"{self.owner.session_uid}/{self.mesh.session_uid}"
        self.count = ctx.scene.retopology_spans
        self.start = self.cursor = Vector((event.mouse_region_x, event.mouse_region_y))
        self.cage = Cage(topology.from_mesh(self.mesh), self.mesh)
        self.last_preview = 0.
        self.timer = None
        self.sampled_end = None
        self.preview = {"region": ctx.region.as_pointer(), "object": self.owner, "tool": "Contours",
                        "gesture": "DRAW", "path": [self.start], "count": self.count, "matched": False,
                        "valid": True, "contour": None}
        rt._PREVIEW = self.preview
        self.workspace = ctx.workspace
        self.workspace.status_text_set(bpy.app.translations.pgettext_iface(
            "Shift: Horizontal / Vertical    Ctrl-Wheel: Vertices    Esc: Cancel"))
        ctx.window_manager.modal_handler_add(self)
        ctx.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def cancel(self, ctx):
        from . import retopology as rt
        if self.timer is not None:
            ctx.window_manager.event_timer_remove(self.timer)
            self.timer = None
        if self.cage is not None:
            self.cage.bm.free()
            self.cage = None
        if rt._PREVIEW is self.preview:
            rt._PREVIEW = None
        self.preview = None
        self.workspace.status_text_set(None)
        if ctx.area:
            ctx.area.tag_redraw()

    def update(self, ctx, end, step, commit):
        from . import retopology as rt
        surface = rt.Surface(ctx)
        if self.sampled_end != end:
            self.sampled_end = None
            target, origin, normal = cutting_plane(surface, (self.start, end))
            self.cage.section(surface, target, origin, normal)
            self.origin, self.normal = origin, normal
            self.target_id = str(target.obj.original.session_uid)
            self.sampled_end = end
        else:
            target = next((t for t in surface.targets if str(t.obj.original.session_uid) == self.target_id), None)
            if target is None:
                raise ValueError("Draw across a visible target mesh")
        self.matched = bool(self.cage.cuts or self.cage.bridge)
        if not self.matched:
            self.count += step
        actual = self.cage.sample(surface, target, self.count)
        if commit:
            self.write(ctx, self.cage, surface)
        else:
            self.preview.update(contour=self.cage.preview(surface), count=actual, matched=self.matched)

    def modal(self, ctx, event):
        from . import retopology as rt
        if (event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or ctx.object != self.owner or
                self.owner.data != self.mesh or not self.poll(ctx) or rt._PREVIEW is not self.preview or
                not self.preview["valid"]):
            self.cancel(ctx)
            return {'CANCELLED'}
        if event.type == 'Q' and event.value == 'PRESS' and not any((event.ctrl, event.alt, event.shift, event.oskey)):
            self.cancel(ctx)
            bpy.ops.wm.tool_set_by_id(name="builtin.retopo_select")
            return {'CANCELLED'}
        release = event.type == 'LEFTMOUSE' and event.value == 'RELEASE'
        tick = event.type == 'TIMER'
        step = 0
        if tick:
            # TIMER events are shared and expose no timer handle. The window
            # manager advances our timer's duration before queuing its first tick.
            if self.timer is None or self.timer.time_duration == 0:
                return {'PASS_THROUGH'}
        elif event.ctrl and event.type in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE'} and event.value == 'PRESS':
            step = 1 if event.type == 'WHEELUPMOUSE' else -1
        elif release or event.type == 'MOUSEMOVE':
            self.cursor = Vector((event.mouse_region_x, event.mouse_region_y))
        elif event.type not in {'LEFT_SHIFT', 'RIGHT_SHIFT'}:
            return {'RUNNING_MODAL'}
        # Keep the last mouse event's axis constraint on the deferred update.
        end = self.preview['path'][-1] if tick else constrained_end(self.start, self.cursor, event.shift)
        ongoing = {'PASS_THROUGH'} if tick else {'RUNNING_MODAL'}
        self.preview['path'] = [self.start, end]
        ctx.area.tag_redraw()
        # Coalesce motion, including the final event before the pointer stops.
        remaining = 1 / 60 - (monotonic() - self.last_preview)
        if event.type == 'MOUSEMOVE' and remaining > 0:
            if self.timer is None:
                self.timer = ctx.window_manager.event_timer_add(max(.001, remaining), window=ctx.window)
            return {'RUNNING_MODAL'}
        if self.timer is not None:
            ctx.window_manager.event_timer_remove(self.timer)
            self.timer = None
        if not release and (end - self.start).length < 3:
            self.count += step
            self.preview.update(contour=None, count=self.count, matched=False)
            return ongoing
        if not release and not step and self.sampled_end == end and self.preview['contour'] is not None:
            return ongoing
        self.last_preview = monotonic()
        try:
            self.update(ctx, end, step, release)
        except (ValueError, RuntimeError) as err:
            self.preview.update(contour=None, count=self.count, matched=False)
            if release:
                self.report({'INFO'}, str(err))
                return {'CANCELLED'}
        except Exception:
            if not release:
                self.cancel(ctx)
            raise
        finally:
            if release:
                self.cancel(ctx)
        return {'FINISHED'} if release else ongoing

    def write(self, ctx, cage, surface):
        from . import retopology as rt
        cage.commit(surface)
        topology.write_mesh(cage.bm, ctx.object.data)
        if not self.matched:
            ctx.scene.retopology_spans = self.count
        rt._CACHE.clear()

    def execute(self, ctx):
        # Redo in the original cutting plane, even after a viewport change.
        from . import retopology as rt
        mesh = ctx.object.data
        if self.owner_key != f"{ctx.object.session_uid}/{mesh.session_uid}":
            return {'CANCELLED'}
        surface = rt.Surface(ctx)
        target = next((t for t in surface.targets if str(t.obj.original.session_uid) == self.target_id), None)
        if target is None:
            return {'CANCELLED'}
        bm = topology.from_mesh(mesh)
        try:
            cage = Cage(bm, mesh)
            cage.section(surface, target, Vector(self.origin), Vector(self.normal))
            cage.sample(surface, target, self.count)
            self.write(ctx, cage, surface)
        except (ValueError, RuntimeError) as err:
            self.report({'INFO'}, str(err))
            return {'CANCELLED'}
        finally:
            bm.free()
        return {'FINISHED'}


class RETOPOLOGY_OT_contour_count(ContourTool, Operator):
    bl_idname = "retopology.contour_count"
    bl_label = "Adjust Contour Vertices"
    bl_options = {'INTERNAL'}
    step: IntProperty(default=1, min=-1, max=1)

    def execute(self, ctx):
        from .retopology_pen import mask
        op = ctx.active_operator
        mesh = ctx.object.data
        history = ctx.window_manager.operators
        if (op and op.bl_idname == 'RETOPOLOGY_OT_contour_draw' and history and history[-1] == op and
                op.owner_key == f"{ctx.object.session_uid}/{mesh.session_uid}" and bpy.ops.ed.undo_redo.poll()):
            if op.matched:
                self.report({'INFO'}, "Bridged contours match the existing ring")
                return {'CANCELLED'}
            elif len(mesh.vertices) >= op.count and mask(mesh, 0)[-op.count:].all():
                before = op.count
                op.properties.count = before + self.step
                if op.count == before:
                    return {'CANCELLED'}
                return bpy.ops.ed.undo_redo('EXEC_DEFAULT', True)
        ctx.scene.retopology_spans += self.step
        ctx.area.tag_redraw()
        return {'FINISHED'}
