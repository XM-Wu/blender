# SPDX-License-Identifier: GPL-2.0-or-later
"""Retopology Strokes: sampled edge strips, boundary extrusions and loop bridges."""

import json
from math import atan2, ceil, cos, pi, sin
from time import monotonic
from collections import deque
import bmesh
import bpy
import numpy as np
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty
from bpy.types import Operator
from mathutils import Quaternion, Vector, geometry
import retopology_geometry as topology

COUNT_METHODS = (
    ('BRUSH', "Brush", "Space segments using the brush diameter"),
    ('FIXED', "Fixed", "Specify a segment count; zero keeps only endpoints and sharp corners"),
    ('AVERAGE', "Average", "Use the mean world-space length of selected boundary edges"),
    ('LENGTH', "Length", "Space segments by a distance in world units"),
)


def length(path, closed=False):
    return sum((b - a).length for a, b in zip(path, path[1:])) + ((path[-1] - path[0]).length if closed else 0)


def corners(screen, split_angle=pi * .23):
    """Simplify tablet jitter before measuring turns in screen space."""
    keep = {0, len(screen) - 1}
    todo = [(0, len(screen) - 1)]
    while todo:
        a, b = todo.pop()
        if b - a < 2:
            continue
        axis = screen[b] - screen[a]
        denom = max(axis.length_squared, 1e-12)

        def deviation(i):
            t = max(0, min(1, (screen[i] - screen[a]).dot(axis) / denom))
            return (screen[i] - screen[a] - t * axis).length_squared
        i = max(range(a + 1, b), key=deviation)
        if deviation(i) > 16:
            keep.add(i)
            todo.extend(((a, i), (i, b)))
    turns = []
    indices = sorted(keep)
    for a, i, b in zip(indices, indices[1:], indices[2:]):
        angle = (screen[a] - screen[i]).angle(screen[b] - screen[i], pi)
        if pi - angle > split_angle:
            turns.append((angle, i))
    return [i for _, i in sorted(turns)]


def sample_corners(points, spans, bends, closed):
    path = points + ([points[0]] if closed else [])
    cuts = [0] + sorted(i for i in bends if 0 < i < len(path) - 1) + [len(path) - 1]
    parts = [path[a:b + 1] for a, b in zip(cuts, cuts[1:]) if length(path[a:b + 1]) > 1e-8]
    if not parts:
        raise ValueError("Draw a longer stroke")
    lengths = [length(part) for part in parts]
    counts = [1] * len(parts)
    for _ in range(max(0, spans - len(parts))):
        i = max(range(len(parts)), key=lambda i: lengths[i] / counts[i])
        counts[i] += 1
    result = []
    for part, n in zip(parts, counts):
        result.extend(topology.sample(part, n + 1)[:-1])
    if not closed:
        result.append(path[-1])
    return result


def circle_fit(points, amount):
    if not amount or len(points) < 3:
        return points
    data = np.asarray(points, dtype=float)
    center = Vector(data.mean(axis=0))
    _, _, axes = np.linalg.svd(data - center[:], full_matrices=False)
    normal = Vector(axes[-1])
    u = points[0] - center
    u = (u - normal * u.dot(normal)).normalized()
    if not u.length_squared:
        return points
    v = normal.cross(u)
    if sum((a - center).cross(b - center).dot(normal) for a, b in zip(points, points[1:] + points[:1])) < 0:
        v.negate()
    radius = sum((p - center).length for p in points) / len(points)
    return [p.lerp(center + radius * (u * cos(2 * pi * i / len(points)) + v * sin(2 * pi * i / len(points))), amount)
            for i, p in enumerate(points)]


def boundary_route(start, end, blocked):
    if end is None:
        return []
    todo = deque([start])
    parent = {start: None}
    while todo:
        v = todo.popleft()
        if v == end:
            route = []
            while v is not None:
                route.append(v)
                v = parent[v]
            return list(reversed(route))
        for e in v.link_edges:
            other = e.other_vert(v)
            if len(e.link_faces) < 2 and not e.hide and not other.hide and other not in parent and other not in blocked:
                parent[other] = v
                todo.append(other)
    return []


def destination_row(endpoint, prior, pivot, closed, twist):
    """Follow the boundary through the end of an I stroke, preserving the anchor correspondence."""
    if endpoint is None:
        return [], False
    blocked = set(prior)
    todo = [endpoint]
    seen = {endpoint}
    edges = set()
    while todo:
        v = todo.pop()
        for e in v.link_edges:
            other = e.other_vert(v)
            if e.hide or other.hide or other in blocked or len(e.link_faces) >= 2:
                continue
            edges.add(e)
            if other not in seen:
                seen.add(other)
                todo.append(other)
    line, ring = topology.chain(edges)
    n = len(prior)
    if closed and ring and len(line) != n:
        raise ValueError("Both boundary loops need the same vertex count to bridge with quads")
    if not line or len(line) < n or (closed and not ring):
        return [], False
    k = line.index(endpoint)
    options = []
    for sign in (-1, 1):
        indices = [k + sign * (i - pivot) for i in range(n)]
        if ring:
            indices = [i % len(line) for i in indices]
        elif min(indices) < 0 or max(indices) >= len(line):
            continue
        options.append(indices)
    if not options:
        return [], False
    indices = min(options, key=lambda row: sum((a.co - line[i].co).length_squared for a, i in zip(prior, row)))
    return [line[(i + twist) % len(line)] if ring else line[i] for i in indices], ring


def aligned(prior, points, closed):
    options = [prior, list(reversed(prior))]
    if closed:
        options = [row[k:] + row[:k] for row in options for k in range(len(row))]
    return min(options, key=lambda row: sum((v.co - p).length_squared for v, p in zip(row, points)))


def subdivide_rail(bm, route, spans, surface):
    """Reuse the existing side and split its longest intervals when more rows are requested."""
    if len(route) == spans + 1:
        return route
    lengths = [(surface.matrix.to_3x3() @ (b.co - a.co)).length for a, b in zip(route, route[1:])]
    counts = [1] * len(lengths)
    for _ in range(spans - len(counts)):
        i = max(range(len(counts)), key=lambda i: lengths[i] / counts[i])
        counts[i] += 1
    out = [route[0]]
    for a, b, count in zip(route, route[1:], counts):
        edge = bm.edges.get((a, b))
        previous = a
        for remaining in range(count, 1, -1):
            _, v = bmesh.utils.edge_split(edge, previous, 1 / remaining)
            v.co = surface.project(v.co)
            out.append(v)
            edge = bm.edges.get((v, b))
            previous = v
        out.append(b)
    return out


def extrusion_chain(bm):
    """Return the existing boundary that will become the first row of quads."""
    edges = [e for e in bm.edges if e.select and not e.hide]
    if edges:
        # A selected face region includes its internal edges. Its outside loop
        # can be extended, but a path through two-sided edges cannot.
        if any(len(e.link_faces) > 1 and not any(f.select for f in e.link_faces) for e in edges):
            raise ValueError("Choose a loose or boundary edge path to extend")
        edges = [e for e in edges if len(e.link_faces) < 2]
        if not edges:
            raise ValueError("The selected edges already have faces on both sides")
        ordered, closed = topology.chain(edges)
    else:
        verts = {v for v in bm.verts if v.select and not v.hide}
        if len(verts) < 2:
            return [], False
        ordered, closed = topology.chain(e for e in bm.edges if not e.hide and len(e.link_faces) < 2
                                         and all(v in verts for v in e.verts))
        if set(ordered) != verts:
            raise ValueError("Select vertices along one continuous loose or boundary edge path")
    if not ordered:
        raise ValueError("Select one connected edge path without branches")
    return ordered, closed


def curve_controls(mesh, surface, cache):
    """Fit tangent handles to short runs of the selected boundary."""
    if cache.get("stroke_mesh") != mesh.session_uid:
        bm = topology.from_mesh(mesh)
        try:
            try:
                chain, ring = extrusion_chain(bm)
            except ValueError:
                chain, ring = [], False
            ids = [v.index for v in chain]
            if ring and ids:
                ids.append(ids[0])
            segments = len(ids) - 1
            controls = []
            if segments >= 2:
                spans = max(2 if ring else 1, ceil(segments / 6))
                knots = [round(i * segments / spans) for i in range(spans + 1)]
                for a, b in zip(knots, knots[1:]):
                    if b - a >= 2:
                        controls.append(ids[a:b + 1])
            cache.update(stroke_mesh=mesh.session_uid, stroke_controls=controls)
        finally:
            bm.free()
    for ids in cache['stroke_controls']:
        coords = [surface.screen(mesh.vertices[i].co) for i in ids]
        if any(p is None for p in coords):
            continue
        for reverse in (False, True):
            run = list(reversed(ids)) if reverse else ids
            points = list(reversed(coords)) if reverse else coords
            tangent = (points[1] - points[0]).normalized()
            width = length(points)
            if not tangent.length_squared or width < 24:
                continue
            # Keep the diamond off the edge so the edge itself remains pickable.
            handle = points[0] + tangent * (width / 3) + Vector((-tangent.y, tangent.x)) * 18
            weights = {}
            dist = 0
            for j in range(1, len(run) - 1):
                dist += (points[j] - points[j - 1]).length
                t = dist / width
                weights[run[j]] = 3 * (1 - t)**2 * t
            yield points[0], handle, weights


def draw_controls(mesh, surface, cache):
    import gpu
    from gpu_extras.batch import batch_for_shader
    lines, diamonds = [], []
    for anchor, handle, _ in curve_controls(mesh, surface, cache):
        lines.extend((anchor, handle))
        corners = [handle + Vector(d) for d in ((0, 4), (4, 0), (0, -4), (-4, 0))]
        diamonds.extend(corners[i] for i in (0, 1, 2, 0, 2, 3))
    if not lines:
        return
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    shader.bind()
    for kind, pts, color in (('LINES', lines, (.35, .75, 1, 1)), ('TRIS', diamonds, (1, .74, .20, 1))):
        shader.uniform_float('color', color)
        batch_for_shader(shader, kind, {"pos": [(p.x, p.y, 0) for p in pts]}).draw(shader)


def make_gesture(surface, mesh, path):
    from . import retopology_pen as pen
    if len(path) < 2 or length(path) < 5:
        raise ValueError("Ctrl-drag on a target surface to draw a stroke")
    co = [surface.require_hit(p) for p in path]
    ends = [pen.pick(mesh, surface, p)[0] for p in (path[0], path[-1])]
    return dict(points=[p[:] for p in co], pixels=[p[:] for p in path], ends=ends,
                closed=len(path) > 3 and (path[0] - path[-1]).length < 12 and length(path) > 32)


def build(bm, surface, gesture, options):
    """Build entirely in a private BMesh; a failed or cancelled stroke never modifies the output."""
    bm.verts.ensure_lookup_table()
    prior, ring = extrusion_chain(bm)
    start, end = (bm.verts[i] if 0 <= i < len(bm.verts) else None for i in gesture['ends'])
    points = [Vector(co) for co in gesture['points']]
    pixels = [Vector(p) for p in gesture['pixels']]
    closed = gesture['closed']
    if closed and (pixels[-1] - pixels[0]).length < 1 and len(points) > 3:
        points.pop()
        pixels.pop()
    if start:
        points[0] = start.co.copy()
    if end and not closed:
        points[-1] = end.co.copy()
    world = surface.matrix
    inverse = world.inverted_safe()

    def project_world(p):
        return surface.project(inverse @ p)
    path = [world @ p for p in points]
    bends = corners(pixels)
    if not prior or (closed and not ring) or (ring and not closed and start not in prior):
        kind = 'Loop' if closed else 'Edge Strip'
    elif closed:
        kind = 'Equals Loop'
    elif start not in prior:
        kind = 'Equals Strip'
    elif not ring and len(bends) >= 2 and {start, end} == {prior[0], prior[-1]}:
        kind = 'C Strip'
    elif ring:
        kind = 'T Loop'
    else:
        kind = 'I Strip' if end is not None and end not in prior else 'T Strip'
        if kind == 'I Strip' and bends and start in (prior[0], prior[-1]):
            far = prior[-1] if start == prior[0] else prior[0]
            side = boundary_route(far, end, set(prior) - {far})
            if len(side) > 1:
                kind = 'L Strip'

    standalone = kind in {'Edge Strip', 'Loop'}
    travel = length(path, closed)
    screen_travel = length(pixels, closed)
    if not standalone and kind.startswith('Equals'):
        dest = topology.sample(path, len(prior), closed)
        row = aligned(prior, [inverse @ p for p in dest], closed)
        travel = sum(((world @ v.co) - p).length for v, p in zip(row, dest)) / len(row)
        distances = [(q - r).length for v, p in zip(row, dest)
                     if (q := surface.screen(v.co)) is not None and (r := surface.screen(inverse @ p)) is not None]
        screen_travel = sum(distances) / len(distances) if distances else screen_travel
    method = options.method
    if method == 'FIXED':
        spans = options.fixed
    elif method == 'LENGTH':
        spans = round(travel / max(options.world_length, 1e-9))
    elif method == 'AVERAGE' and prior:
        avg = length([world @ v.co for v in prior], ring) / (len(prior) if ring else len(prior) - 1)
        spans = round(travel / max(avg, 1e-9))
    else:
        spans = round(screen_travel / max(2 * options.radius, 1))
    minimum = 3 if standalone and closed else 1
    if standalone:
        minimum = max(minimum, len(bends) + 1)
    spans = max(minimum, min(256, max(minimum, spans) + options.offset))

    if standalone:
        samples = sample_corners(path, spans, bends, closed)
        if closed:
            samples = circle_fit(samples, options.circle)
        verts = [(start if i == 0 and start else end if not closed and i == len(samples) - 1 and end else
                  bm.verts.new(project_world(p))) for i, p in enumerate(samples)]
        for a, b in zip(verts, verts[1:] + (verts[:1] if closed else [])):
            if a != b:
                topology.edge(bm, a, b)
        topology.select(bm, verts)
        return kind, False

    # L and C strokes define the two ends of a patch explicitly. For L the
    # undrawn side follows the existing connected boundary.
    rails = [None, None]
    bound = [None, None]
    last_row = None
    can_twist = False
    if kind in {'L Strip', 'C Strip'}:
        if prior[-1] == start:
            prior = list(reversed(prior))
        if kind == 'C Strip':
            i, j = sorted(bends[:2])
            rails = [path[:i + 1], list(reversed(path[j:]))]
            cap = path[i:j + 1]
        else:
            i = bends[0]
            side = boundary_route(prior[-1], end, set(prior[:-1]))
            rails = [path[:i + 1], [world @ v.co for v in side]]
            bound[1] = side
            cap = path[i:]
            spans = max(spans, len(side) - 1)
        top = topology.sample(cap, len(prior))
    elif kind.startswith('Equals'):
        top = topology.sample(path, len(prior), closed)
        if closed:
            top = circle_fit(top, options.circle)
        prior = aligned(prior, [inverse @ p for p in top], closed)
        if not closed:
            for k, idx, v in ((0, 0, start), (1, -1, end)):
                if v and v not in prior:
                    route = boundary_route(prior[idx], v, set(prior) - {prior[idx]})
                    direct = (world.to_3x3() @ (v.co - prior[idx].co)).length
                    if route and length([world @ u.co for u in route]) <= 3 * direct:
                        bound[k] = route
    else:
        pivot = prior.index(start)
        last_row, can_twist = destination_row(
            end, prior, pivot, ring, options.twist) if end not in prior else (
            [], False)
        top = [world @ v.co for v in last_row] if last_row else None

    spans = max([spans] + [len(r) - 1 for r in bound if r])
    bound = [subdivide_rail(bm, r, spans, surface) if r else None for r in bound]
    base = [world @ v.co for v in prior]
    base_set = set(prior)
    old_boundary = {e for e in bm.edges if len(e.link_faces) < 2 and not e.hide}
    n = len(base)
    if kind in {'T Strip', 'I Strip', 'T Loop'}:
        guide = topology.sample(path, spans + 1)
        tangents = [(base[(i + 1) % n if ring else min(i + 1, n - 1)] - base[(i - 1) %
                     n if ring else max(i - 1, 0)]).normalized() for i in range(n)]
    rail_samples = [topology.sample(r, spans + 1) if r else None for r in rails]
    previous = prior
    for step in range(1, spans + 1):
        t = (step / spans)**(2.0**options.spacing)
        if kind in {'T Strip', 'I Strip', 'T Loop'}:
            # Transfer the user's guide curve from its selected pivot across the row.
            at = guide[step] if options.spacing == 0 else sample_at(path, t)
            delta = at - base[pivot]
            if kind == 'T Loop':
                center = sum(base, Vector()) / n
                normal = geometry.normal(base)
                r = base[pivot] - center
                flat = r - normal * r.dot(normal)
                moved = at - center
                radial = moved - normal * moved.dot(normal)
                rotation = Quaternion(
                    normal,
                    atan2(
                        normal.dot(
                            flat.cross(radial)),
                        flat.dot(radial))) if normal.length_squared else Quaternion()
                scale = radial.length / max(flat.length, 1e-9)
                coords = [center + rotation @ ((p - center) - normal * (p - center).dot(normal)) * scale +
                          normal * ((p - center).dot(normal) + delta.dot(normal)) for p in base]
            else:
                coords = [p + (tangents[pivot].rotation_difference(tangents[i]) @ delta if options.adapt and
                               tangents[pivot].length_squared and tangents[i].length_squared else delta) for i, p in enumerate(base)]
            if top:
                coords = [a.lerp(b, t) + options.smoothing * (at - base[pivot].lerp(top[pivot], t))
                          for a, b in zip(base, top)]
        else:
            coords = [a.lerp(b, t) for a, b in zip(base, top)]
            if options.smoothing:
                # Hermite tangents are projected onto the target surface at both bounds.
                normal_matrix = inverse.to_3x3().transposed()
                for i, (a, b) in enumerate(zip(base, top)):
                    na = (normal_matrix @ surface.normal(prior[i].co)).normalized()
                    nb = (normal_matrix @ surface.normal(inverse @ b)).normalized()
                    chord = b - a
                    coords[i] += options.smoothing * \
                        (na * (-chord.dot(na) * t * (1 - t)**2) + nb * (chord.dot(nb) * t * t * (1 - t)))
            if rail_samples[0]:
                corrections = [rail_samples[k][step] - coords[k * (n - 1)] for k in (0, 1)]
                coords = [p + corrections[0].lerp(corrections[1], i / (n - 1)) for i, p in enumerate(coords)]
        row = []
        for i, p in enumerate(coords):
            ref = None
            side_index = 0 if i == 0 else 1 if i == n - 1 else None
            if step == spans and last_row:
                ref = last_row[i]
            elif not ring and side_index is not None:
                route = bound[side_index]
                if route:
                    ref = route[step]
                elif kind == 'Equals Strip' and step == spans:
                    ref = (start, end)[side_index]
                    if ref in base_set:
                        ref = None
                if ref is None:
                    # Weld only along the existing boundary connected to the previous side.
                    aim = surface.screen(inverse @ p)
                    candidates = []
                    for e in previous[i].link_edges:
                        if e not in old_boundary:
                            continue
                        v = e.other_vert(previous[i])
                        screen = surface.screen(v.co)
                        if v not in base_set and v not in previous and v not in row and screen is not None and aim is not None and surface.visible(
                                v.co):
                            dist = (screen - aim).length
                            if dist < 10:
                                candidates.append((dist, v))
                    if candidates:
                        ref = min(candidates, key=lambda item: item[0])[1]
            if step == spans and kind in {'I Strip', 'T Loop'} and i == pivot and not last_row and end not in base_set:
                ref = end
            row.append(ref if ref is not None else bm.verts.new(project_world(p)))
        if len(set(row)) != n or set(row).intersection(previous):
            raise ValueError("Stroke overlaps its selected boundary")
        for i in range(n if ring else n - 1):
            j = (i + 1) % n
            vs = [previous[i], previous[j], row[j], row[i]]
            if bm.faces.get(vs) or any(e is not None and len(e.link_faces) >= 2
                                       for e in (bm.edges.get((v, vs[k - 1])) for k, v in enumerate(vs))):
                raise ValueError("Stroke would overlap an existing face")
            topology.face(bm, vs, surface.normal)
        previous = row
    topology.select(bm, previous)
    return kind, can_twist


def sample_at(path, t):
    distance = length(path) * t
    for a, b in zip(path, path[1:]):
        size = (b - a).length
        if size and distance <= size:
            return a.lerp(b, distance / size)
        distance -= size
    return path[-1]


class RETOPOLOGY_OT_strokes_draw(Operator):
    bl_idname = "retopology.strokes_draw"
    bl_label = "Draw Retopology Stroke"
    bl_options = {'REGISTER', 'UNDO', 'BLOCKING'}

    gesture: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})
    owner_key: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})
    can_twist: BoolProperty(options={'HIDDEN', 'SKIP_SAVE'})
    method: EnumProperty(name="Count Method", items=COUNT_METHODS, default='AVERAGE')
    fixed: IntProperty(name="Count", default=4, min=0, max=256)
    radius: IntProperty(name="Brush Radius", default=30, min=4, max=300, subtype='PIXEL')
    world_length: FloatProperty(name="Length", default=.1, min=.000001, subtype='DISTANCE')
    offset: IntProperty(name="Count Adjustment", default=0, min=-256, max=256, options={'SKIP_SAVE'})
    twist: IntProperty(name="Bridge Offset", default=0, min=-256, max=256, options={'SKIP_SAVE'})
    adapt: BoolProperty(name="Adapt to Curvature", default=True)
    smoothing: FloatProperty(name="Smoothing", default=.5, min=0, max=1)
    spacing: FloatProperty(name="Spacing Bias", default=0, min=-2, max=2)
    circle: FloatProperty(name="Circularize", default=0, min=0, max=1)

    @classmethod
    def poll(cls, context):
        if not context.object or context.object.mode != 'RETOPOLOGY' or not context.object.data.is_editable or not context.area or context.area.type != 'VIEW_3D':
            return False
        tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        return bool(tool and tool.idname == 'builtin.retopo_strokes')

    def invoke(self, context, event):
        from . import retopology as rt
        self.owner = context.object
        self.owner_key = f"{self.owner.session_uid}/{self.owner.data.session_uid}"
        self.path = [Vector((event.mouse_region_x, event.mouse_region_y))]
        self.method = context.scene.retopology_stroke_method
        self.fixed = context.scene.retopology_stroke_count
        self.radius = context.scene.retopology_radius
        self.world_length = context.scene.retopology_stroke_length
        self.adapt = context.scene.retopology_stroke_adapt
        self.smoothing = context.scene.retopology_stroke_smoothing
        self.spacing = context.scene.retopology_stroke_spacing
        self.circle = context.scene.retopology_stroke_circle
        self.offset = self.twist = 0
        self.last_preview = 0.0
        rt._PREVIEW = {
            "region": context.region.as_pointer(),
            "object": self.owner,
            "path": self.path,
            "tool": "Strokes",
            "gesture": "DRAW",
            "result": None}
        context.window_manager.modal_handler_add(self)
        context.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        from . import retopology as rt
        rt._PREVIEW = None
        if context.area:
            context.area.tag_redraw()

    def modal(self, context, event):
        if event.type in {
            'ESC',
            'RIGHTMOUSE',
                'WINDOW_DEACTIVATE'} or context.object != self.owner or context.mode != 'RETOPOLOGY':
            self.cancel(context)
            return {'CANCELLED'}
        p = Vector((event.mouse_region_x, event.mouse_region_y))
        if event.type == 'MOUSEMOVE' and (p - self.path[-1]).length >= 3:
            self.path.append(p)
            if monotonic() - self.last_preview > .09:
                from . import retopology as rt
                bm = topology.from_mesh(self.owner.data)
                try:
                    surface = rt.Surface(context)
                    build(bm, surface, make_gesture(surface, self.owner.data, self.path), self)
                    rt._PREVIEW["result"] = topology.unpack(bm)
                except (ValueError, RuntimeError):
                    rt._PREVIEW["result"] = None
                finally:
                    bm.free()
                self.last_preview = monotonic()
            context.area.tag_redraw()
        if event.type != 'LEFTMOUSE' or event.value != 'RELEASE':
            return {'RUNNING_MODAL'}
        if p != self.path[-1]:
            self.path.append(p)
        from .retopology import Surface
        try:
            self.gesture = json.dumps(make_gesture(Surface(context), self.owner.data, self.path))
            return self.execute(context)
        except ValueError as err:
            self.report({'INFO'}, str(err))
            return {'CANCELLED'}
        finally:
            self.cancel(context)

    def execute(self, context):
        from . import retopology as rt
        if not self.gesture or self.owner_key != f"{context.object.session_uid}/{context.object.data.session_uid}":
            return {'CANCELLED'}
        mesh = context.object.data
        bm = topology.from_mesh(mesh)
        try:
            _, self.can_twist = build(bm, rt.Surface(context), json.loads(self.gesture), self)
            topology.write_mesh(bm, mesh)
        except (ValueError, RuntimeError) as err:
            self.report({'INFO'}, str(err))
            return {'CANCELLED'}
        finally:
            bm.free()
        rt._CACHE.clear()
        return {'FINISHED'}


class RETOPOLOGY_OT_strokes_adjust(Operator):
    bl_idname = "retopology.strokes_adjust"
    bl_label = "Adjust Last Stroke"
    bl_options = {'INTERNAL'}
    step: IntProperty(default=1)
    bridge: BoolProperty(default=False)

    @classmethod
    def poll(cls, context):
        if not RETOPOLOGY_OT_strokes_draw.poll(context):
            return False
        op = context.active_operator
        return bool(op and op.bl_idname == 'RETOPOLOGY_OT_strokes_draw' and
                    op.owner_key == f"{context.object.session_uid}/{context.object.data.session_uid}" and
                    bpy.ops.ed.undo_redo.poll())

    def execute(self, context):
        if self.bridge and not context.active_operator.can_twist:
            return {'PASS_THROUGH'}
        props = context.active_operator.properties
        prop = "twist" if self.bridge else "offset"
        setattr(props, prop, getattr(props, prop) + self.step)
        # Repeating must push the replacement undo step. A default nested Python
        # call suppresses it, so the next wheel event would undo an older action.
        return bpy.ops.ed.undo_redo('EXEC_DEFAULT', True)


class RETOPOLOGY_OT_strokes_radius(Operator):
    bl_idname = "retopology.strokes_radius"
    bl_label = "Adjust Brush Radius"
    bl_options = {'INTERNAL'}
    step: IntProperty(default=0)

    @classmethod
    def poll(cls, context):
        if context.mode != 'RETOPOLOGY' or not context.area or context.area.type != 'VIEW_3D':
            return False
        tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        return bool(tool and tool.idname in {'builtin.retopo_strokes', 'builtin.retopo_tweak', 'builtin.retopo_relax', 'builtin.retopo_polystrips', 'builtin.retopo_select_paint'})

    def invoke(self, context, event):
        strokes = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY').idname in {'builtin.retopo_strokes', 'builtin.retopo_polystrips'}
        if (not self.step and not strokes) or (self.step and event.shift and strokes):
            return {'PASS_THROUGH'}
        if not self.step:
            result = bpy.ops.wm.radial_control('INVOKE_DEFAULT', data_path_primary="scene.retopology_radius")
            return {'FINISHED'} if 'RUNNING_MODAL' in result else result
        radius = context.scene.retopology_radius
        context.scene.retopology_radius = round(radius * (1.2**self.step))
        context.area.tag_redraw()
        return {'FINISHED'}
