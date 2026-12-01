# SPDX-License-Identifier: GPL-2.0-or-later
"""Draw and edit surface-conforming, one-quad-wide strips."""
import json
from math import ceil, radians
import blf
import bpy
import bmesh
import gpu
from bpy.props import FloatProperty, IntProperty, StringProperty, BoolProperty
from bpy.types import Operator
from gpu_extras.batch import batch_for_shader
from gpu_extras.presets import draw_circle_2d
from mathutils import Vector, geometry
from mathutils.kdtree import KDTree
import retopology_geometry as geom
from . import retopology_pen as pen, retopology_strokes as strokes

TAG = ".retopo_polystrip"
CORNER = ".retopo_strip_corner"
_drawing = None
_handle_preview = None
TANGENT = ".retopo_strip_tangent"


def handle_loops(mesh, rows):
    """One outgoing handle per side of a cross edge, even after strip order reverses."""
    index = {tuple(sorted(row)): i for i, row in enumerate(rows)}
    result = {}
    for f in mesh.polygons:
        if not f.select or f.hide:
            continue
        hits = []
        for loop in f.loop_indices:
            pair = tuple(sorted(mesh.edges[mesh.loops[loop].edge_index].vertices))
            if pair in index:
                hits.append((index[pair], loop))
        if len(hits) == 2:
            (a, first), (b, last) = sorted(hits)
            result[a, 1] = first
            result[b, -1] = last
    return result


def active(ctx):
    return (ctx.mode == 'RETOPOLOGY' and ctx.area and ctx.area.type == 'VIEW_3D' and ctx.region_data
            and ctx.workspace.tools.from_space_view3d_mode('RETOPOLOGY').idname == 'builtin.retopo_polystrips')


def cross_sections(path, radius):
    rows = []
    for i, co in enumerate(path):
        a = (co - path[max(0, i - 1)]).normalized()
        b = (path[min(i + 1, len(path) - 1)] - co).normalized()
        tangent = (a + b).normalized()
        side = Vector((-tangent.y, tangent.x)) * (radius / max(.5, tangent.dot(b if b.length else a)))
        rows.append((co - side, co + side))
    return rows


def cap(ctx, surface, path):
    """Trim the part drawn inside the endpoint face, then start at its open edge."""
    from mathutils.geometry import intersect_line_line_2d
    mesh = ctx.object.data
    face = pen.face_at(ctx, mesh, surface, path[0]) if mesh.polygons else -1
    if face < 0:
        return None, path
    sides = []
    for loop in mesh.polygons[face].loop_indices:
        edge = mesh.edges[mesh.loops[loop].edge_index]
        a, b = (surface.screen(mesh.vertices[i].co) for i in edge.vertices)
        if a is not None and b is not None:
            sides.append((edge, a, b))
    for i, (start, end) in enumerate(zip(path, path[1:])):
        exits = []
        for edge, a, b in sides:
            hit = intersect_line_line_2d(start, end, a, b)
            if hit is not None:
                exits.append(((hit - start).length, edge.index))
        if exits:
            edge = mesh.edges[min(exits)[1]]
            if edge.face_count != 1 or edge.hide:
                raise ValueError("Draw out through an open face edge")
            a, b = (mesh.vertices[j].co for j in edge.vertices)
            mid = surface.screen((a + b) * .5)
            rest = [p for p in path[i + 1:] if (p - mid).length > .001]
            if rest:
                return list(edge.vertices), [mid, *rest]
    raise ValueError("Extend the stroke beyond the boundary of the face")


class Tool:
    @classmethod
    def poll(cls, context):
        return active(context) and context.object.data.is_editable


class RETOPOLOGY_OT_polystrip_insert(Tool, Operator):
    bl_idname = "retopology.polystrip_insert"
    bl_label = "Insert PolyStrip"
    bl_description = "Drag to draw quads or extend an open face edge. Adjust Count, Width and Split Angle with F9"
    bl_options = {'REGISTER', 'UNDO', 'BLOCKING'}
    count: IntProperty(name="Count", default=8, min=1, max=256)
    width: FloatProperty(name="Width", default=.2, min=.000001, subtype='DISTANCE')
    angle: FloatProperty(name="Split Angle", default=radians(60), min=.01, max=3.14159, subtype='ANGLE')
    gesture: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})
    owner_key: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})
    strip_id: IntProperty(options={'HIDDEN', 'SKIP_SAVE'})

    def invoke(self, ctx, event):
        global _drawing
        self.path = [Vector((event.mouse_region_x, event.mouse_region_y))]
        self.owner = ctx.object
        self.owner_key = f"{ctx.object.session_uid}/{ctx.object.data.session_uid}"
        self.angle = ctx.scene.retopology_strip_angle
        self.count_delta = 0
        self.width_scale = 1.0
        self.pending = None
        self.hits = {}
        self.error = ""
        self.bm = geom.from_mesh(self.owner.data)
        self.bm.verts.ensure_lookup_table()
        self.bm.verts.index_update()
        from .retopology import Surface
        self.boundary = boundary_tree(self.bm, Surface(ctx))
        self.preview = {"rows": [], "cursor": self.path[-1]}
        _drawing = (ctx.region.as_pointer(), self.preview)
        ctx.window_manager.modal_handler_add(self)
        ctx.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def cancel(self, ctx):
        global _drawing
        _drawing = None
        self.bm.free()
        ctx.area.tag_redraw()

    def specification(self, ctx, s):
        first, path = cap(ctx, s, self.path)
        last, backwards = cap(ctx, s, path[::-1])
        path = backwards[::-1]
        caps = [first, last]
        radius = ctx.scene.retopology_radius
        rails = cross_sections(path, radius)
        def hit(pixel):
            key = tuple(pixel)
            if key not in self.hits:
                self.hits[key] = s.require_hit(pixel)
            return self.hits[key]
        pairs = [[hit(p) for p in row] for row in rails]
        linear = s.matrix.to_3x3()
        width = (linear @ (pairs[0][1] - pairs[0][0])).length
        cap_widths = [None, None]
        for i, ids in zip((0, -1), caps):
            if ids:
                ends = [ctx.object.data.vertices[v].co.copy() for v in ids]
                if (ends[1] - ends[0]).dot(pairs[i][1] - pairs[i][0]) < 0:
                    ends.reverse()
                    ids.reverse()
                pairs[i] = ends
                edge_width = (linear @ (ends[1] - ends[0])).length
                cap_widths[i] = edge_width
        inherit = ctx.scene.retopology_strip_size == 'ATTACH'
        if inherit:
            width = cap_widths[0] or cap_widths[1] or width
        self.width = self.width_scale * (ctx.scene.retopology_strip_width if ctx.scene.retopology_strip_size == 'WORLD' else width)
        corners = strokes.corners(path, self.angle)
        self.count = min(256, max(1, self.count_delta + max(len(corners)+1, round(strokes.length(path)/(2*radius)))))
        return dict(owner=ctx.object.data.session_uid, path=[p[:] for p in path],
                                       pairs=[[v[:] for v in row] for row in pairs], caps=caps,
                                       end_scale=(cap_widths[1] or width) / width if inherit else 1)

    def update(self, ctx):
        from .retopology import Surface
        s = Surface(ctx)
        try:
            spec = self.specification(ctx, s)
            rows, refs = plan_rows(self.bm, s, spec, self.count, self.width, self.angle, self.boundary)
            self.preview["rows"] = [[s.screen(v.co if v is not None else co) for v, co in zip(pair, coords)]
                                    for pair, coords in zip(refs, rows)]
            self.pending = spec
            self.error = ""
        except (ValueError, RuntimeError) as error:
            self.preview["rows"] = []
            self.pending = None
            self.error = str(error)
        ctx.area.tag_redraw()

    def modal(self, ctx, event):
        if event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or ctx.object != self.owner:
            self.cancel(ctx)
            return {'CANCELLED'}
        xy = Vector((event.mouse_region_x,event.mouse_region_y))
        wheel = event.type in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE'} and event.value == 'PRESS'
        if wheel and (event.ctrl or event.alt):
            step = 1 if event.type == 'WHEELUPMOUSE' else -1
            if event.ctrl:
                if not self.pending or 1 <= self.count + step <= 256:
                    self.count_delta += step
            else:
                self.width_scale = min(100., max(.01, self.width_scale * 1.12**step))
        release = event.type == 'LEFTMOUSE' and event.value == 'RELEASE'
        if event.type == 'MOUSEMOVE' or release:
            self.preview["cursor"] = xy
            if (xy-self.path[-1]).length >= (0.1 if release else 2):
                self.path.append(xy)
                if len(self.path)>1:
                    self.update(ctx)
        elif wheel and len(self.path)>1:
            self.update(ctx)
        if not release:
            return {'RUNNING_MODAL'}
        self.cancel(ctx)
        if len(self.path)<2:
            return select_strip(ctx, xy)
        if self.pending is None:
            if self.error:
                self.report({'INFO'}, self.error)
            return {'CANCELLED'}
        self.gesture = json.dumps(self.pending)
        return self.execute(ctx)

    def execute(self, ctx):
        from .retopology import Surface, _CACHE
        spec = json.loads(self.gesture)
        mesh = ctx.object.data
        if spec['owner'] != mesh.session_uid:
            return {'CANCELLED'}
        s = Surface(ctx)
        bm = geom.from_mesh(mesh)
        try:
            self.strip_id = build(bm, s, spec, self.count, self.width, self.angle)
            bm.normal_update()
            bm.to_mesh(mesh)
            mesh.update()
            _CACHE.clear()
        except ValueError as err:
            self.report({'INFO'}, str(err))
            return {'CANCELLED'}
        finally:
            bm.free()
        return {'FINISHED'}


def boundary_tree(bm, s):
    points = [(p, v.index) for v in bm.verts if not v.hide and any(e.is_boundary and not e.hide for e in v.link_edges)
              if (p := s.screen(v.co)) is not None]
    if not points:
        return None
    tree = KDTree(len(points))
    for p,i in points:
        tree.insert(p.to_3d(), i)
    tree.balance()
    return tree


def fit_rows(s, path, pairs, count, bends, width=None, end_scale=1):
    """Resample the entire strip between corners, retaining the edited width profile if no width is set."""
    cuts = [0, *sorted(bends[:max(0, count - 1)]), len(path) - 1]
    counts = [1] * (len(cuts) - 1)
    lengths = [strokes.length(path[a:b + 1]) for a, b in zip(cuts, cuts[1:])]
    for _ in range(count - len(counts)):
        j = max(range(len(counts)), key=lambda i: lengths[i] / counts[i])
        counts[j] += 1
    # Sample both rails at the same centerline parameter, including a row
    # exactly at each corner. Width is measured in world units.
    rows = []
    for n, a, b in zip(counts, cuts, cuts[1:]):
        section = pairs[a:b + 1]
        # Fit each smooth section independently so the fitted cubic cannot round
        # over a user-defined split. Sparse tablet samples retain their endpoints.
        if len(section) > 2 and n > 1:
            controls = min(len(section), max(3, ceil(n / 3) + 1))
            rails = []
            for side in (0, 1):
                rail = geom.sample([pair[side] for pair in section], controls)
                fitted = []
                for j, (u, v) in enumerate(zip(rail, rail[1:])):
                    h1 = u + (v - rail[max(0, j - 1)]) / 6
                    h2 = v - (rail[min(len(rail) - 1, j + 2)] - u) / 6
                    span = geometry.interpolate_bezier(u, h1, h2, v, 9)
                    fitted.extend(span[1:] if fitted else span)
                rails.append(fitted)
            section = list(zip(*rails))
        points = [(pair[0] + pair[1]) * .5 for pair in section]
        distances = [0.]
        for u, v in zip(points, points[1:]):
            distances.append(distances[-1] + (s.matrix.to_3x3() @ (v - u)).length)
        import bisect
        for i in range(1 if rows else 0, n + 1):
            d = distances[-1] * i / n
            j = min(len(points) - 2, max(0, bisect.bisect_right(distances, d) - 1))
            t = (d - distances[j]) / max(1e-12, distances[j + 1] - distances[j])
            left, right = [section[j][k].lerp(section[j + 1][k], t) for k in (0, 1)]
            center = (left + right) * .5
            axis = right - left
            size = (s.matrix.to_3x3() @ axis).length
            if size < 1e-10:
                raise ValueError("Strip width collapses on the target")
            fraction = len(rows) / count
            if width is None:
                rows.append([s.project(left), s.project(right)])
            else:
                axis *= .5 * width * (1 + fraction * (end_scale - 1)) / size
                rows.append([s.project(center - axis), s.project(center + axis)])
    return rows


def plan_rows(bm, s, spec, count, width, angle, boundary=None):
    bm.verts.ensure_lookup_table()
    bm.verts.index_update()
    path = list(map(Vector, spec['path']))
    pairs = [[Vector(v) for v in pair] for pair in spec['pairs']]
    rows = fit_rows(s, path, pairs, count, strokes.corners(path, angle), width, spec.get('end_scale', 1))
    tree = boundary if boundary is not None else boundary_tree(bm, s)
    refs = [[None, None] for row in rows]
    for k in (0, 1):
        candidates = []
        for row in rows:
            p = s.screen(row[k])
            found = tree.find(p.to_3d()) if tree is not None and p is not None else (None, None, None)
            v = bm.verts[found[1]] if found[1] is not None and found[2] < 10 else None
            candidates.append(v if v is not None and s.visible(v.co) else None)
        for i, (u, v) in enumerate(zip(candidates, candidates[1:])):
            if u is not None and v is not None and u != v:
                edge = bm.edges.get((u, v))
                if edge and edge.is_boundary:
                    refs[i][k], refs[i + 1][k] = u, v
    for i, ids in zip((0, -1), spec['caps']):
        if ids:
            refs[i] = [bm.verts[j] for j in ids]
    return rows, refs


def build(bm, s, spec, count, width, angle):
    rows, refs = plan_rows(bm,s,spec,count,width,angle)
    geom.select(bm, [])
    tag = bm.faces.layers.int.get(TAG) or bm.faces.layers.int.new(TAG)
    group = max((f[tag] for f in bm.faces), default=0) + 1
    previous = None
    for pair, anchors in zip(rows, refs):
        row = [v if v is not None else bm.verts.new(co) for v, co in zip(anchors, pair)]
        if previous:
            vs = [*previous, *reversed(row)]
            if len(set(vs)) != 4 or bm.faces.get(vs) or any(
                    (e := bm.edges.get((v, vs[i - 1]))) and len(e.link_faces) >= 2 for i, v in enumerate(vs)):
                raise ValueError("Strip overlaps existing topology")
            f = geom.face(bm, vs, s.normal)
            if f.calc_area() < 1e-16:
                raise ValueError("Strip contains a collapsed quad")
            f[tag] = group
            f.select_set(True)
        previous = row
    return group


def selected_rows(mesh, cache):
    key = (mesh.session_uid, len(mesh.vertices), len(mesh.polygons))
    if cache.get('strip_key') == key:
        return cache['strip_rows']
    faces = [f for f in mesh.polygons if f.select and not f.hide]
    rows = []
    if faces and all(len(f.vertices) == 4 for f in faces):
        sides = {f.index: [tuple(sorted((v, f.vertices[(i + 1) % 4])))
                           for i, v in enumerate(f.vertices)] for f in faces}
        owners = {}
        for f, edges in sides.items():
            for e in edges:
                owners.setdefault(e, []).append(f)
        adj = {f: [(e, next(i for i in owners[e] if i != f))
                   for e in edges if len(owners[e]) == 2] for f, edges in sides.items()}
        ends = [i for i, links in adj.items() if len(links) <= 1]
        if ends and max(map(len, adj.values())) <= 2:
            f = ends[0]
            exit_edge = adj[f][0][0] if adj[f] else sides[f][0]
            edge = sides[f][(sides[f].index(exit_edge) + 2) % 4]
            rows = [edge]
            while True:
                edges = sides[f]
                following = edges[(edges.index(edge) + 2) % 4]
                a, b = rows[-1]
                c, d = following
                rows.append((c, d) if tuple(sorted((a, c))) in edges else (d, c))
                nxt = [other for e, other in adj[f] if e == following]
                if not nxt:
                    break
                edge, f = following, nxt[0]
            if len(rows) != len(faces) + 1:
                rows = []
    cache.update(strip_key=key, strip_rows=rows)
    return rows


def control_positions(ctx, s, rows):
    mids = [s.screen((ctx.object.data.vertices[a].co + ctx.object.data.vertices[b].co) * .5) for a, b in rows]
    if not mids or any(p is None for p in mids):
        return [], [], []
    keys = [0, *sorted(strokes.corners(mids, ctx.scene.retopology_strip_angle)), len(rows) - 1]
    # Include controls on long smooth arcs without requiring a sharp corner.
    for a, b in list(zip(keys, keys[1:])):
        if b - a >= 12:
            keys.extend(range(a + 6, b - 2, 6))
    override = ctx.object.data.attributes.get(CORNER)
    if override:
        by_pair = {tuple(sorted(edge.vertices)): override.data[edge.index].value for edge in ctx.object.data.edges}
        for i, row in enumerate(rows[1:-1], 1):
            mode = by_pair.get(tuple(sorted(row)), 0)
            if mode > 0 and i not in keys:
                keys.append(i)
            if mode < 0 and i in keys:
                keys.remove(i)
    keys.sort()
    mesh = ctx.object.data
    tangents = mesh.attributes.get(TANGENT)
    loops = handle_loops(mesh, rows) if tangents else {}
    handles = []
    for i, k in enumerate(keys):
        for step in (-1, 1):
            if 0 <= i + step < len(keys):
                span = abs(keys[i + step] - k)
                neighbor = mids[k + step * max(1, span // 4)]
                length = strokes.length(mids[min(k, keys[i + step]):max(k, keys[i + step]) + 1])
                p = mids[k] + (neighbor - mids[k]).normalized() * max(10, length / 3)
                loop = loops.get((k, step))
                if loop is not None and tangents.data[loop].vector.length_squared > 1e-16:
                    a, b = rows[k]
                    co = (mesh.vertices[a].co + mesh.vertices[b].co) * .5
                    saved = s.screen(co + tangents.data[loop].vector)
                    if saved is not None:
                        p = saved
                if _handle_preview and _handle_preview[:3] == (mesh.session_uid, k, step):
                    p = _handle_preview[3]
                handles.append((k, step, p))
    return mids, keys, handles


def lines(path, color, width, dashed=False):
    points = []
    traveled = 0.
    for a, b in zip(path, path[1:]):
        d = (b - a).length
        if dashed:
            j = -(traveled % 8)
            while j < d:
                lo, hi = max(0., j), min(d, j + 4)
                if hi > lo:
                    points.extend((a.lerp(b, lo/d), a.lerp(b, hi/d)))
                j += 8
            traveled += d
        else:
            points.extend((a, b))
    if points:
        sh = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
        sh.bind()
        sh.uniform_float('color', color)
        sh.uniform_float('lineWidth', width)
        sh.uniform_float('viewportSize', gpu.state.viewport_get()[2:])
        batch_for_shader(sh, 'LINES', {'pos': [p.to_3d() for p in points]}).draw(sh)


def dot(p, r, color):
    sh = gpu.shader.from_builtin('UNIFORM_COLOR')
    from math import cos, sin, tau
    vertices = [(p.x + r * cos(i * tau / 24), p.y + r * sin(i * tau / 24), 0) for i in range(24)]
    sh.bind()
    sh.uniform_float('color', color)
    batch_for_shader(sh, 'TRI_FAN', {'pos': vertices}).draw(sh)


def draw(ctx, s, cache):
    if _drawing and _drawing[0] == ctx.region.as_pointer():
        preview = _drawing[1]
        rows = preview["rows"]
        if rows and all(a is not None and b is not None for a,b in rows):
            center = [(a+b)*.5 for a,b in rows]
            lines(center, (1,.92,.04,1), 2.4, True)
            outline = [a for a,b in rows] + [b for a,b in reversed(rows)] + [rows[0][0]]
            lines(outline, (1,.91,.52,1), 1.2, True)
            radius = (rows[-1][0]-rows[-1][1]).length*.5
            draw_circle_2d(center[-1], (1,.96,.75,1), max(1,radius), segments=48)
        else:
            draw_circle_2d(preview["cursor"], (1,.96,.75,1), ctx.scene.retopology_radius, segments=48)
        return
    if not ctx.scene.retopology_strip_handles:
        return
    rows = selected_rows(ctx.object.data, cache)
    mids, keys, handles = control_positions(ctx, s, rows)
    if not mids:
        return
    lines(mids, (1, .92, .04, 1), 2, True)
    for k, step, p in handles:
        lines((mids[k], p), (.95, .95, .86, 1), 1.4)
        dot(p, 5, (.12, .12, .1, 1))
        draw_circle_2d(p, (1, 1, 1, 1), 5, segments=24)
    for k in keys:
        dot(mids[k], 5, (1, 1, 1, 1))
    p = mids[len(mids) // 2]
    blf.position(0, p.x + 9, p.y + 8, 0)
    blf.size(0, 13)
    blf.color(0, 1, .9, .1, 1)
    blf.draw(0, "Strip: " + str(len(rows) - 1))


def movable(mesh, rows):
    ids = {v for row in rows for v in row}
    for f in mesh.polygons:
        if not f.select:
            ids.difference_update(f.vertices)
    for e in mesh.edges:
        if e.is_loose:
            ids.difference_update(e.vertices)
    return ids


def select_strip(ctx, xy):
    from .retopology import Surface, _CACHE
    mesh=ctx.object.data
    face=pen.face_at(ctx,mesh,Surface(ctx),xy)
    if face<0:
        return {'CANCELLED'}
    tag=mesh.attributes.get(TAG)
    group=tag.data[face].value if tag else 0
    faces={f.index for f in mesh.polygons if not f.hide and tag.data[f.index].value==group} if group else {face}
    pen.set_selection(mesh,pen.selection(mesh),pen.connected_selection(mesh,[set(),set(),faces]))
    mesh.update_gpu_tag()
    _CACHE.clear()
    ctx.area.tag_redraw()
    return {'FINISHED'}


class RETOPOLOGY_OT_polystrip_handle(Tool, Operator):
    bl_idname = "retopology.polystrip_handle"
    bl_label = "Edit PolyStrip Curve"
    bl_options = {'UNDO', 'BLOCKING'}

    def invoke(self, ctx, event):
        from .retopology import Surface, _CACHE
        self.mesh = ctx.object.data
        self.rows = selected_rows(self.mesh, _CACHE)
        s = Surface(ctx)
        self.mids, self.keys, handles = control_positions(ctx, s, self.rows)
        self.start = Vector((event.mouse_region_x, event.mouse_region_y))
        hits = [((p - self.start).length, k, step) for k, step, p in handles]
        hits.extend(((self.mids[k] - self.start).length, k, 0) for k in self.keys)
        if not ctx.scene.retopology_strip_handles or not hits or min(hits)[0] > 9:
            return {'PASS_THROUGH'}
        _, self.k, self.step = min(hits)
        self.handle_start = next((p for k, step, p in handles if (k, step) == (self.k, self.step)), self.start)
        corners = self.mesh.attributes.get(CORNER)
        edge = next((e for e in self.mesh.edges if set(e.vertices) == set(self.rows[self.k])), None)
        override = corners.data[edge.index].value if corners and edge else 0
        self.sharp = override > 0 or (
            not override and self.k in strokes.corners(
                self.mids, ctx.scene.retopology_strip_angle))
        self.width = event.alt and not event.shift
        self.rotate = event.alt and event.shift
        ids = movable(self.mesh, self.rows)
        self.vertex_count = len(self.mesh.vertices)
        self.original = {v: self.mesh.vertices[v].co.copy() for v in ids}
        self.screen = {v: s.screen(co) for v, co in self.original.items()}
        ctx.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, ctx, event):
        from .retopology import Surface, _CACHE
        global _handle_preview
        cancel = event.type in {'ESC', 'RIGHTMOUSE',
                                'WINDOW_DEACTIVATE'} or not ctx.object or ctx.object.data != self.mesh
        if len(self.mesh.vertices) != self.vertex_count:
            _handle_preview = None
            return {'CANCELLED'}
        if cancel:
            for v, co in self.original.items():
                self.mesh.vertices[v].co = co
        elif event.type == 'MOUSEMOVE':
            from math import cos, sin
            delta = Vector((event.mouse_region_x, event.mouse_region_y)) - self.start
            s = Surface(ctx)
            k = self.k
            if self.step and not (self.width or self.rotate):
                _handle_preview = (self.mesh.session_uid, k, self.step, self.handle_start + delta)
            j = self.keys.index(k)
            lo = self.keys[max(0, j - 1)]
            hi = self.keys[min(len(self.keys) - 1, j + 1)]
            for i in range(lo, hi + 1):
                side = 1 if i > k else -1
                span = (hi - k if side == 1 else k - lo)
                u = abs(i - k) / max(1, span)
                influence = (1 - u) if self.sharp else (1 - u)**2 * (1 + 2 * u)
                if self.step:
                    influence = 3 * (1 - u)**2 * u if side == self.step else 0
                for v in self.rows[i]:
                    if v not in self.original or self.screen[v] is None:
                        continue
                    offset = self.screen[v] - self.mids[i]
                    if self.width:
                        shift = offset * (max(.05, 1 + delta.x / 60) - 1) * influence
                    elif self.rotate:
                        theta = delta.x * .018 * influence
                        shift = Vector(
                            (offset.x * cos(theta) - offset.y * sin(theta),
                             offset.x * sin(theta) + offset.y * cos(theta))) - offset
                    else:
                        shift = delta * influence
                    if shift.length_squared < 1e-10:
                        self.mesh.vertices[v].co = self.original[v]
                    else:
                        point = s.hit(self.screen[v] + shift)
                        if point is not None:
                            self.mesh.vertices[v].co = s.mirror_clip.point(point, self.original[v])
        elif event.type != 'LEFTMOUSE' or event.value != 'RELEASE':
            return {'RUNNING_MODAL'}
        if event.type != 'MOUSEMOVE' or cancel:
            if _handle_preview and not cancel:
                from bpy_extras.view3d_utils import region_2d_to_location_3d
                s = Surface(ctx)
                a, b = self.rows[self.k]
                center = (self.mesh.vertices[a].co + self.mesh.vertices[b].co) * .5
                world = region_2d_to_location_3d(ctx.region, ctx.region_data, _handle_preview[3], s.matrix @ center)
                loop = handle_loops(self.mesh, self.rows).get((self.k, self.step))
                if loop is not None:
                    attr = self.mesh.attributes.get(TANGENT) or self.mesh.attributes.new(
                        TANGENT, 'FLOAT_VECTOR', 'CORNER')
                    attr.data[loop].vector = s.inverse @ world - center
            _handle_preview = None
        self.mesh.update()
        _CACHE.clear()
        ctx.area.tag_redraw()
        if cancel:
            return {'CANCELLED'}
        return {'RUNNING_MODAL'} if event.type == 'MOUSEMOVE' else {'FINISHED'}


class RETOPOLOGY_OT_polystrip_adjust_last(Tool, Operator):
    """Change the actual Insert PolyStrip operator, just like its redo panel."""
    bl_idname = "retopology.polystrip_adjust_last"
    bl_label = "Adjust Insert PolyStrip"
    bl_options = {'INTERNAL'}

    step: IntProperty(default=1)
    width: BoolProperty(default=False)

    @classmethod
    def poll(cls, ctx):
        if not super().poll(ctx):
            return False
        op = ctx.active_operator
        if not op or op.bl_idname != 'RETOPOLOGY_OT_polystrip_insert':
            return False
        mesh = ctx.object.data
        if op.owner_key != f"{ctx.object.session_uid}/{mesh.session_uid}" or not bpy.ops.ed.undo_redo.poll():
            return False
        groups = mesh.attributes.get(TAG)
        selected = [face.index for face in mesh.polygons if face.select and not face.hide]
        return bool(groups and len(selected) == op.count and
                    all(groups.data[i].value == op.strip_id for i in selected))

    def execute(self, ctx):
        props = ctx.active_operator.properties
        prop = "width" if self.width else "count"
        prior = getattr(props, prop)
        # RNA applies the exact same bounds and units as the panel.
        setattr(props, prop, prior * 1.12**self.step if self.width else prior + self.step)
        if getattr(props, prop) == prior:
            return {'CANCELLED'}
        return bpy.ops.ed.undo_redo('EXEC_DEFAULT', True)


class RETOPOLOGY_OT_polystrip_adjust(Tool, Operator):
    bl_idname = "retopology.polystrip_adjust"
    bl_label = "Adjust Selected Strip"
    bl_options = {'UNDO'}
    step: IntProperty(default=1)
    width: BoolProperty(default=False)
    corner: BoolProperty(default=False)

    def invoke(self, ctx, event):
        from .retopology import Surface, _CACHE
        mesh = ctx.object.data
        rows = selected_rows(mesh, _CACHE)
        if not rows:
            return {'PASS_THROUGH'}
        bm = geom.from_mesh(mesh)
        try:
            bm.verts.ensure_lookup_table()
            s = Surface(ctx)
            available = movable(mesh, rows)
            pairs = [tuple(bm.verts[i] for i in pair) for pair in rows]
            center = [(a.co + b.co) * .5 for a, b in pairs]
            if self.corner:
                xy = Vector((event.mouse_region_x, event.mouse_region_y))
                candidates = [((s.screen(p) - xy).length, i)
                              for i, p in enumerate(center[1:-1], 1) if s.screen(p) is not None]
                if not candidates or min(candidates)[0] > 14:
                    return {'CANCELLED'}
                _, i = min(candidates)
                layer = bm.edges.layers.int.get(CORNER) or bm.edges.layers.int.new(CORNER)
                e = bm.edges.get(pairs[i])
                is_corner = i in control_positions(ctx, s, rows)[1]
                e[layer] = -1 if is_corner else 1
                if is_corner and all(v.index in available for v in pairs[i]):
                    delta = (center[i - 1] + center[i + 1]) * .5 - center[i]
                    for v in pairs[i]:
                        v.co = s.mirror_clip.point(s.project(v.co + delta), v.co)
            elif self.width:
                for co, row in zip(center, pairs):
                    for v in row:
                        if v.index in available:
                            v.co = s.mirror_clip.point(s.project(co + (v.co - co) * 1.12**self.step), v.co)
            else:
                if any(v not in available for pair in rows[1:-1] for v in pair):
                    raise ValueError("Strip sides are attached to other geometry")
                count = len(rows) - 1 + self.step
                if not 1 <= count <= 256:
                    return {'CANCELLED'}
                path = [s.screen(co) for co in center]
                if any(p is None for p in path):
                    raise ValueError("Bring the strip into view to change its count")
                bends = strokes.corners(path, ctx.scene.retopology_strip_angle)
                layer = bm.edges.layers.int.get(CORNER)
                if layer:
                    manual = [bm.edges.get(pair)[layer] for pair in pairs]
                    bends = ([i for i in range(1, len(rows)-1) if manual[i] > 0]
                             + [i for i in bends if manual[i] == 0])
                layout = fit_rows(s, path, [[v.co.copy() for v in pair] for pair in pairs], count, bends)
                locked = {v for pair in pairs for v in pair if v.index not in available}
                tag = bm.faces.layers.int.get(TAG) or bm.faces.layers.int.new(TAG)
                group = max((f[tag] for f in bm.faces), default=0) + 1
                for f in bm.faces:
                    if f.select:
                        f[tag] = group
                if self.step > 0:
                    i = max(range(len(rows) - 1), key=lambda n: (center[n + 1] - center[n]).length)
                    edges = [bm.edges.get((v, w)) for v, w in zip(pairs[i], pairs[i + 1])]
                    if any(len(e.link_faces) != 1 for e in edges):
                        raise ValueError("Strip sides are attached to other geometry")
                    face = edges[0].link_faces[0]
                    if face != edges[1].link_faces[0]:
                        raise ValueError("The selected faces do not form one strip")
                    middle = [bmesh.utils.edge_split(edge, v, .5)[1] for edge, v in zip(edges, pairs[i])]
                    new_face, _ = bmesh.utils.face_split(face, *middle)
                    new_face[tag] = group
                    pairs.insert(i+1, middle)
                else:
                    if len(rows) <= 2:
                        return {'CANCELLED'}
                    _, controls, _ = control_positions(ctx, s, rows)
                    candidates = [n for n in range(1,len(rows)-1) if n not in controls]
                    i = min(candidates or range(1,len(rows)-1), key=lambda n: (center[n+1]-center[n-1]).length)
                    vs = pairs.pop(i)
                    bmesh.ops.dissolve_edges(bm, edges=[bm.edges.get(vs)], use_verts=False)
                    bmesh.ops.dissolve_verts(bm, verts=[v for v in vs if v.is_valid],
                                             use_face_split=False, use_boundary_tear=False)
                for pair, coords in zip(pairs, layout):
                    for v, co in zip(pair, coords):
                        if v not in locked:
                            v.co = s.mirror_clip.point(co, v.co)
                geom.select(bm, [])
                for f in bm.faces:
                    if f[tag] == group:
                        f.select_set(True)
            bm.normal_update()
            bm.to_mesh(mesh)
            mesh.update()
            _CACHE.clear()
            ctx.area.tag_redraw()
        except (RuntimeError, ValueError) as err:
            self.report({'INFO'}, str(err))
            return {'CANCELLED'}
        finally:
            bm.free()
        return {'FINISHED'}


class RETOPOLOGY_OT_polystrip_controls(Tool, Operator):
    bl_idname = "retopology.polystrip_controls"
    bl_label = "Toggle Strip Handles"

    def execute(self, ctx):
        ctx.scene.retopology_strip_handles = not ctx.scene.retopology_strip_handles
        ctx.area.tag_redraw()
        return {'FINISHED'}


class VIEW3D_PT_polystrip_settings(bpy.types.Panel):
    bl_label = "PolyStrip Settings"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'HEADER'

    def draw(self, ctx):
        col = self.layout.column(align=True)
        col.prop(ctx.scene, 'retopology_strip_size')
        if ctx.scene.retopology_strip_size == 'WORLD':
            col.prop(ctx.scene, 'retopology_strip_width')
        col.prop(ctx.scene, 'retopology_strip_angle')
        col.prop(ctx.scene, 'retopology_strip_handles')
        col.separator()
        for text in ("Drag    Draw / Extend Strip", "Ctrl Wheel    Segment Count", "Alt Wheel    Width",
                     "Alt Drag    Scale Width", "Alt Shift Drag    Rotate", "V    Toggle Corner",
                     "Alt C    Curve Handles", "Shift V    Slide Vertices or Edges"):
            col.label(text=text)
