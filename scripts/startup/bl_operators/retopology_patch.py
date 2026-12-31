# SPDX-License-Identifier: GPL-2.0-or-later
"""Editable surface patch lines; only Generate writes the Retopo Mesh."""

import heapq
from copy import deepcopy
from functools import lru_cache
import json
from math import ceil

import bpy
import blf
import gpu
import numpy as np
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty
from bpy.types import Operator, Panel, SpaceView3D
from gpu_extras.batch import batch_for_shader
from mathutils import Vector, geometry

import retopology_patch_geometry as solver
import retopology_patch_curves as curves
import retopology_patch_symmetry as patch_symmetry
from retopology_patch_graph import discover, patch_key, resolve_regions
from . import retopology_pen as pen


_cache = {}
_boundaries = {}
_stroke = None
_smooth_preview = None
_OPTIONS = ("allow_triangles", "conform", "blend")


def active(context):
    obj = context.active_object
    return bool(obj and obj.mode == 'RETOPOLOGY' and obj.data.is_editable)


def active_tool(context):
    if not active(context) or context.area is None or context.area.type != 'VIEW_3D':
        return False
    tool = context.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
    return bool(tool and tool.idname == "builtin.retopo_patches")


def surface_for(context):
    from .retopology import Surface
    return Surface(context)


class PatchSurface:
    def __init__(self, base, symmetry):
        self.base = base
        self.symmetry = symmetry

    def __getattr__(self, name):
        return getattr(self.base, name)

    def inside(self, co):
        return all(p.distance(co) >= -p.tolerance for p in self.symmetry.planes)

    def visible(self, co):
        return self.inside(co) and self.base.visible(co)

    def project(self, co):
        return self.symmetry.constrain(self.base.project(co), original=co)

    def hit(self, xy):
        co = self.base.hit(xy)
        return self.symmetry.constrain(co) if co is not None else None

    def require_hit(self, xy):
        co = self.hit(xy)
        if co is None:
            raise ValueError("Draw on a visible target mesh")
        return co


def constrained_surface(context, draft, hints=()):
    return PatchSurface(surface_for(context), patch_symmetry.from_draft(context.object, draft, hints))


class PatchStroke:
    """Retain the pointer path until release, then fit one continuous editable guide."""
    def __init__(self, context, draft):
        self.base = surface_for(context)
        self.owner = context.object
        self.draft = draft
        self.cursor = None
        self.snap_start = self.snap_end = False
        self.snap = max(6, min(12, context.scene.retopo_patch_snap))
        self.straight = context.scene.retopo_patch_mode == 'STRAIGHT'
        self.density = context.scene.retopo_patch_density
        # The target and the existing guides stay fixed throughout this stroke.
        surface = PatchSurface(self.base, patch_symmetry.from_draft(self.owner, draft))
        self.corners = projected_corners(draft, surface)

    def fit_seams(self, hits, path, planes):
        # Screen and world distance must both be close. A plane viewed face-on
        # can overlap the pointer, even when it is far behind the surface hit.
        right = self.base.view.view_matrix.inverted_safe().col[0].to_3d().normalized()
        axis = self.base.inverse.to_3x3() @ right
        metrics = []
        linear = self.base.matrix.to_3x3()
        travel = [0.]
        for a, b in zip(path, path[1:]):
            travel.append(travel[-1] + (b - a).length)
        for co in hits:
            screen = self.base.screen(co) if co is not None else None
            pixel = self.base.screen(co + axis) if screen is not None else None
            metrics.append((screen, (screen - pixel).length) if pixel is not None else (None, 0.))

        locks = [[] for co in hits]
        for plane in planes:
            previous = None
            distances = []
            for i, (co, (screen, scale)) in enumerate(zip(hits, metrics)):
                distance = float('inf')
                if screen is not None and scale > 0:
                    projected = plane.project(co)
                    pixel = self.base.screen(projected)
                    if pixel is not None:
                        delta = linear @ (projected - co)
                        distance = max((pixel - screen).length, delta.length * scale)
                distances.append(distance)
                if distance > self.snap:
                    continue
                locks[i].append(plane)
                # A short jog that returns to the seam often comes from a stylus.
                # Bridge the slightly wider noise band on either side.
                if previous is not None and i > previous + 1 and travel[i] - travel[previous] <= 4 * self.snap:
                    if max(distances[previous + 1:i]) <= 2 * self.snap:
                        for k in range(previous + 1, i):
                            locks[k].append(plane)
                previous = i

        fitted = list(hits)
        for i, near in enumerate(locks):
            if near:
                co = fitted[i]
                for plane in near:
                    co = plane.project(co)
                co = self.base.project(co)
                for plane in near:
                    co = plane.project(co)
                fitted[i] = co
        return fitted

    def completed_path(self, path):
        symmetry = patch_symmetry.from_draft(self.owner, self.draft)
        if not symmetry.planes:
            return PatchSurface(self.base, symmetry), path, None
        if self.straight and len(path) > 1:
            start, end = path[0], path[-1]
            count = max(1, min(256, ceil((end - start).length / self.density)))
            path = [start.lerp(end, i / count) for i in range(count + 1)]

        hits = [self.base.hit(xy) for xy in path]
        fitted = self.fit_seams(hits, path, symmetry.planes)
        if symmetry.awaiting_hint:
            symmetry = patch_symmetry.from_draft(self.owner, self.draft, (co for co in fitted if co is not None))
        surface = PatchSurface(self.base, symmetry)
        inside = [co is not None and surface.inside(co) for co in fitted]

        runs = []
        current = []

        def append(co):
            if not current or (co - current[-1]).length_squared > 1e-16:
                current.append(co)

        for i, (a, b) in enumerate(zip(hits, hits[1:])):
            if inside[i]:
                append(fitted[i])
            if a is not None and b is not None and not (inside[i] and inside[i + 1]):
                # A genuine crossing ends at the intersection of the original
                # segment, independent of the screen-space attraction band.
                interval = symmetry.clip_segment(a, b)
                if interval is not None:
                    for t in interval:
                        if 0 < t < 1:
                            append(surface.project(a.lerp(b, t)))
            if inside[i + 1]:
                append(fitted[i + 1])
            elif current:
                runs.append(current)
                current = []
        if current:
            runs.append(current)

        # A saved guide is a single polyline. Do not bridge a miss on the
        # target or a deliberate excursion across the plane to a later piece.
        runs = [[(xy, co) for co in run if (xy := surface.screen(co)) is not None] for run in runs]

        def length(points):
            return sum((b[0] - a[0]).length for a, b in zip(points, points[1:]))

        chosen = max(runs, key=length, default=[])
        return surface, [xy for xy, co in chosen], [co for xy, co in chosen]


@lru_cache(maxsize=4)
def resolved_draft(raw):
    # Old files can already contain an outer face that skips a shared guide.
    # Repair the working copy without writing to RNA during viewport drawing.
    draft = json.loads(raw)
    regions = resolve_regions(draft['lines'], draft['patches'])
    if regions == draft['patches']:
        return raw
    draft['patches'] = regions
    if draft['patch'] not in {key_of(p['sides']) for p in regions}:
        draft['patch'] = None
    return json.dumps(draft,separators=(',', ':'))


def read_draft(obj):
    if obj.retopo_patch_draft:
        raw = resolved_draft(obj.retopo_patch_draft)
        settings = bpy.context.scene
        key = (obj.session_uid, obj.data.session_uid, raw, settings.retopo_patch_geometry,
               settings.retopo_patch_auto_divisions, settings.retopo_patch_divisions,
               settings.retopo_patch_conform, settings.retopo_patch_allow_triangles)
        cached = _cache.get('legacy_closure')
        if cached and cached[0] == key:
            return json.loads(cached[1])
        draft = json.loads(raw)
        check_rim = (not draft.get('closure_checked') and settings.retopo_patch_geometry and
                     bound_nodes(draft['lines']))
        check_seam = (not draft.get('seam_checked') and settings.retopo_patch_conform and
                      len(draft['patches']) >= 2 and any(m.type == 'MIRROR' and m.show_viewport for m in obj.modifiers))
        if ((check_rim or check_seam) and
                set(draft['lines']).difference(k for p in draft['patches'] for k, _ in p['sides'])):
            from .retopology import Surface
            surface = PatchSurface(Surface(bpy.context, owner=obj), patch_symmetry.from_draft(obj, draft))
            # Leave stale bindings removable by the existing line editor.
            try:
                patch_count = len(draft['patches'])
                refresh_geometry(obj.data, draft['lines'])
                if check_rim:
                    finish_regions(draft, surface, obj.data, settings, dict.fromkeys(
                        key_of(p['sides']) for p in draft['patches']), legacy=True)
                if check_seam and surface.symmetry.planes and surface.targets:
                    recover_seam_corners(draft, surface, settings, obj)
                if len(draft['patches']) > patch_count:
                    raw = json.dumps(draft, separators=(',', ':'))
            except (ValueError, RuntimeError):
                pass  # Keep the original working copy, including removable stale bindings.
            _cache['legacy_closure'] = key, raw
            return json.loads(raw)
        return draft
    return dict(lines={}, patches=[], next_line=0, next_node=0, line=None, previous=None,
                patch=None, position=.5, extend=False)


def key_of(sides):
    return json.dumps(patch_key(sides), separators=(',', ':'))


def persist(context, draft):
    draft['closure_checked'] = True
    draft['seam_checked'] = True
    context.object.retopo_patch_draft = json.dumps(draft, separators=(',', ':')) if draft["lines"] else ""
    _cache.clear()
    for area in context.screen.areas:
        if area.type == 'VIEW_3D':
            area.tag_redraw()


def new_node(draft):
    draft['next_node'] += 1
    return str(draft['next_node'])


def add_line(draft, nodes, points, divisions, verts=None):
    if nodes[0] == nodes[1] or len(points) < 2:
        raise ValueError("Choose two distinct line ends")
    draft['next_line'] += 1
    key = str(draft['next_line'])
    line = dict(nodes=list(nodes), points=[tuple(p) for p in points], divisions=divisions)
    if verts is not None:
        line['verts'] = list(verts)
        line['divisions'] = len(verts) - 1
    draft['lines'][key] = line
    return key


def node_positions(lines):
    nodes = {}
    for line in lines.values():
        for idx in (0, -1):
            nodes[line['nodes'][idx]] = Vector(line['points'][idx])
    return nodes


def bound_nodes(lines):
    bindings = {}
    for line in lines.values():
        if 'verts' in line:
            for j in (0, -1):
                bindings[line['nodes'][j]] = line['verts'][j]
        for k, v in line.get('anchors', {}).items():
            bindings[k] = v
    return bindings


def projected_corners(draft, surface):
    """Pick free endpoints where the preview draws them. Keep the stored coordinates for welding."""
    if not bpy.context.scene.retopo_patch_conform:
        return {}
    lines = draft['lines']
    bound = bound_nodes(lines)
    return {node: surface.project(co) for node, co in node_positions(lines).items() if node not in bound}


def refresh_geometry(mesh, lines):
    """Follow existing geometry after object transforms or position edits; reject a broken path."""
    with_geometry = [line for line in lines.values() if 'verts' in line]
    bindings = bound_nodes(lines)
    if not with_geometry and not bindings:
        return
    pairs = boundary_edges(mesh) if with_geometry else {}
    for line in with_geometry:
        ids = line['verts']
        if any(tuple(sorted((a, b))) not in pairs for a, b in zip(ids, ids[1:])):
            raise ValueError("An existing mesh boundary changed; remove and redraw its geometry line")
        line['points'] = [tuple(mesh.vertices[i].co) for i in ids]
    if any(not 0 <= i < len(mesh.vertices) for i in bindings.values()):
        raise ValueError("A bound vertex no longer exists; remove its patch line")
    for line in lines.values():
        for j in (0, -1):
            node = line['nodes'][j]
            if node in bindings:
                line['points'][j] = tuple(mesh.vertices[bindings[node]].co)


def boundary_edges(mesh):
    if not mesh.edges:
        return {}
    key = (mesh.session_uid, len(mesh.vertices), len(mesh.edges), len(mesh.loops))
    if _boundaries.get("key") == key:
        return _boundaries["edges"]
    edges = np.empty((len(mesh.edges), 2), np.int32)
    mesh.edges.foreach_get("vertices", edges.ravel())
    loops = np.empty(len(mesh.loops), np.int32)
    if len(loops):
        mesh.attributes['.corner_edge'].data.foreach_get('value', loops)
    counts = np.bincount(loops, minlength=len(edges))
    result = {tuple(sorted((int(a), int(b)))): i for i, (a, b) in enumerate(edges)
              if counts[i] < 2 and not mesh.edges[i].hide}
    _boundaries.update(key=key, edges=result, verts={v for pair in result for v in pair})
    return result


def nearest_part(p, a, b):
    axis = b - a
    t = min(1., max(0., (p - a).dot(axis) / max(axis.length_squared, 1e-16)))
    return (p - a.lerp(b, t)).length, t


def geometry_route(mesh, start, end, surface, path=None):
    if start is None or end is None or start == end:
        return []
    neighbors = {}
    for a, b in boundary_edges(mesh):
        if mesh.vertices[a].hide or mesh.vertices[b].hide:
            continue
        if isinstance(surface, PatchSurface) and not (surface.inside(mesh.vertices[a].co) and
                                                     surface.inside(mesh.vertices[b].co)):
            continue
        neighbors.setdefault(a, []).append(b)
        neighbors.setdefault(b, []).append(a)
    if start not in neighbors or end not in neighbors:
        return []
    # The stroke distinguishes the two arcs around a hole; without a stroke use geometric distance.
    parents = {start: None}
    distances = {start: 0.}
    queue = [(0., start)]
    while queue:
        dist, a = heapq.heappop(queue)
        if dist != distances[a]:
            continue
        if a == end:
            order = []
            while a is not None:
                order.append(a)
                a = parents[a]
            return list(reversed(order))
        for b in neighbors[a]:
            aco, bco = mesh.vertices[a].co, mesh.vertices[b].co
            length = (surface.matrix.to_3x3() @ (bco - aco)).length
            if path and len(path) > 1:
                mid = surface.screen((aco + bco) * .5)
                if mid is None:
                    continue
                off = min(nearest_part(mid, p, q)[0] for p, q in zip(path, path[1:]))
                length *= 1. + off / 12.
            cost = dist + max(1e-10, length)
            if cost < distances.get(b, float('inf')):
                distances[b], parents[b] = cost, a
                heapq.heappush(queue, (cost, b))
    return []


def rebuild(draft, surface):
    previous = {key_of(p['sides']): p for p in draft['patches']}
    draft['patches'] = []
    for sides in discover(draft['lines'], surface.screen, normal=surface.normal):
        key = key_of(sides)
        p = previous.get(key, {})
        draft['patches'].append(dict(sides=sides, pattern=p.get('pattern', 0), enabled=p.get('enabled', True)))
    regions = resolve_regions(draft['lines'], draft['patches'], surface.screen, normal=surface.normal)
    for region in regions:
        old = previous.get(key_of(region['sides']))
        if old:
            region.update(enabled=old.get('enabled', True), pattern=old.get('pattern', 0))
    draft['patches'] = regions
    if draft['patch'] not in {key_of(p['sides']) for p in regions}:
        draft['patch'] = None


def close_mesh_chains(draft, surface, mesh, changed=None):
    """Complete a simple open chain whose tips land on the same exposed mesh rim."""
    lines = draft['lines']
    bindings = bound_nodes(lines)
    if len(bindings) < 2:
        return
    used = {k for p in draft['patches'] for k, rev in p['sides']}
    free = {k for k,l in lines.items() if k not in used and not l.get('verts')}
    adjacency = {}
    for key in free:
        for node in lines[key]['nodes']:
            adjacency.setdefault(node, set()).add(key)
    while free:
        component = set()
        stack = [min(free)]
        while stack:
            key = stack.pop()
            if key not in free:
                continue
            free.remove(key)
            component.add(key)
            for node in lines[key]['nodes']:
                stack.extend(adjacency[node] & free)
        if changed is not None and not component.intersection(changed):
            continue
        nodes = {n for k in component for n in lines[k]['nodes']}
        tips = sorted(n for n in nodes if len(adjacency[n]) == 1)
        if (len(tips) != 2 or len(component) > 5 or set(tips) != nodes.intersection(bindings)
                or any(len(adjacency[n]) > 2 for n in nodes)):
            continue
        a,b = tips
        route = geometry_route(mesh, bindings[a], bindings[b], surface)
        if len(route)<2 or set(route[1:-1]).intersection(bindings.values()):
            continue
        edges = boundary_edges(mesh)
        rim = [edges[tuple(sorted(pair))] for pair in zip(route,route[1:])]
        if any(mesh.edges[i].face_count != 1 for i in rim):
            continue
        claimed = {tuple(sorted(pair)) for l in lines.values() for pair in zip(l.get('verts',()),l.get('verts',())[1:])}
        if any(tuple(sorted(pair)) in claimed for pair in zip(route,route[1:])):
            continue
        # A stroke into an existing sheet must not cover it with a second face.
        # At both ends compare the outgoing guide with the incident mesh face.
        rim_faces = {}
        for face in mesh.polygons:
            for j in face.loop_indices:
                ei = mesh.loops[j].edge_index
                if ei in (rim[0],rim[-1]):
                    rim_faces[ei] = face
        for node, i, j, ei in ((a,route[0],route[1],rim[0]),(b,route[-1],route[-2],rim[-1])):
            line = lines[next(iter(adjacency[node]))]
            pts = list(map(Vector,line['points']))
            if line['nodes'][1] == node:
                pts.reverse()
            origin = mesh.vertices[i].co
            across = surface.normal(origin).cross(mesh.vertices[j].co-origin)
            probe = pts[max(1, (len(pts)-1)//max(1,line['divisions']))]
            if (probe-origin).dot(across) * (rim_faces[ei].center-origin).dot(across) >= 0:
                break
        else:
            candidate = str(draft['next_line']+1)
            coords = [tuple(mesh.vertices[i].co) for i in route]
            boundary = dict(nodes=tips, verts=route, points=coords, divisions=len(route)-1)
            local = {k:lines[k] for k in component}
            local[candidate] = boundary
            cycles = discover(local, surface.screen, normal=surface.normal)
            if len(cycles)==1 and set(dict(cycles[0]))==set(local):
                add_line(draft,tips,coords,len(route)-1,route)
                draft['patches'].append(dict(sides=cycles[0], pattern=0, enabled=True))


def fit_divisions(draft, regions, protected, surface, allow_triangles=True):
    """Choose integer edge counts at closure using world lengths and fixed reference spacing."""
    lines = draft['lines']
    keys = {k for p in regions for k,_ in p['sides']}
    if not keys:
        return
    fixed = {k for k in keys if k in protected or lines[k].get('verts') or lines[k].get('manual_count')}
    linear = surface.matrix.to_3x3()
    lengths = {k: sum((linear @ (Vector(b)-Vector(a))).length for a,b in
                      zip(lines[k]['points'],lines[k]['points'][1:])) for k in keys}
    groups = {k:{k} for k in keys}
    estimates = {}
    for p in regions:
        sides = [k for k,_ in p['sides']]
        reference = [k for k in sides if k in fixed] or sides
        spacing = sum(lengths[k] for k in reference)/sum(lines[k]['divisions'] for k in reference)
        for k in sides:
            estimates.setdefault(k,[]).append(lengths[k]/max(spacing,1e-12))
        if len(sides)==4:
            for a,b in zip(sides[:2],sides[2:]):
                combined = groups[a] | groups[b]
                for k in combined:
                    groups[k] = combined
    for k in sorted(keys-fixed):
        locked = {lines[j]['divisions'] for j in groups[k] & fixed}
        values = [v for j in groups[k] for v in estimates[j]]
        count = locked.pop() if len(locked)==1 else round(sum(values)/len(values))
        lines[k]['divisions'] = max(1,min(128,count))
    if not allow_triangles:
        try:
            counts = solver.optimize_divisions(lines, regions, protected=fixed)
        except ValueError:
            return  # The preview reports incompatible locked boundaries.
        for key in keys-fixed:
            lines[key]['divisions'] = counts.get(key, lines[key]['divisions'])


def finish_regions(draft, surface, mesh, settings, previous, *, changed=None, legacy=False):
    if settings.retopo_patch_geometry:
        close_mesh_chains(draft, surface, mesh, changed)
    if settings.retopo_patch_auto_divisions:
        fresh = [p for p in draft['patches'] if key_of(p['sides']) not in previous]
        keep = {k for p in draft['patches'] if key_of(p['sides']) in previous for k,_ in p['sides']}
        if legacy:
            keep.update(k for k,l in draft['lines'].items() if l['divisions'] != settings.retopo_patch_divisions)
        fit_divisions(draft,fresh,keep,surface,settings.retopo_patch_allow_triangles)


def selected_patch(draft):
    return next((p for p in draft['patches'] if key_of(p['sides']) == draft['patch']), None)


def solve(draft, surface, settings, owner=None):
    bindings = bound_nodes(draft['lines'])
    inputs = {key: dict(line, end_verts=[bindings.get(n) for n in line['nodes']])
              for key, line in draft['lines'].items()}
    return patch_symmetry.solve(
        patch_symmetry.from_draft(owner, draft), inputs, draft['patches'], solver,
        project=surface.project if settings.retopo_patch_conform else None,
        normal=surface.normal if surface.targets else None,
        border_blend=settings.retopo_patch_blend,
        allow_triangles=settings.retopo_patch_allow_triangles)


def endpoint(draft, surface, mesh, xy, co, radius, vi=None, *, corners=None):
    nodes = node_positions(draft['lines'])
    bound = bound_nodes(draft['lines'])
    if vi is None:
        vi = pen.pick(mesh, surface, xy)[0] if len(mesh.vertices) else -1
    if vi >= 0:
        boundary_edges(mesh)
        if vi not in _boundaries.get("verts", set()) or not mesh.edges:
            vi = -1
    if vi >= 0:
        node = next((n for n, i in bound.items() if i == vi), None)
        if node is not None:
            return node, mesh.vertices[vi].co.copy(), vi
    if corners is None:
        corners = projected_corners(draft, surface)
    choices = []
    for node, position in nodes.items():
        visible_co = corners.get(node, position)
        screen = surface.screen(visible_co)
        if screen is not None and (screen - xy).length <= radius and surface.visible(visible_co):
            choices.append(((screen - xy).length, node, position))
    if choices:
        _, node, position = min(choices, key=lambda item: item[0])
        return node, position, bound.get(node, vi)
    return new_node(draft), mesh.vertices[vi].co.copy() if vi >= 0 else co, vi


def smooth_points(points, amount, surface):
    if amount <= 0 or len(points) < 3:
        return points
    return [points[0], *[surface.project(b.lerp((a + c) * .5, amount))
                         for a, b, c in zip(points, points[1:], points[2:])], points[-1]]


def existing_line(lines, a, b):
    return next((i for i, line in lines.items() if set(line['nodes']) == {a, b}), None)


def loft_sides(draft, previous, current, surface, mesh, settings):
    old, new = draft['lines'][previous], draft['lines'][current]
    ends = [(n, Vector(old['points'][j])) for j, n in zip((0, -1), old['nodes'])]
    tips = [(n, Vector(new['points'][j])) for j, n in zip((0, -1), new['nodes'])]
    if sum((a[1] - b[1]).length_squared for a, b in zip(ends, tips)) > sum(
            (a[1] - b[1]).length_squared for a, b in zip(ends, reversed(tips))):
        tips.reverse()
    if set(old['nodes']).intersection(new['nodes']):
        return

    def distance(a, b):
        return (surface.matrix.to_3x3() @ (a - b)).length
    step = sum(distance(Vector(a), Vector(b)) for a, b in zip(old['points'], old['points'][1:])) / old['divisions']
    if draft.get("last_loft") != previous:
        draft["first_loft_step"] = step
    draft["last_loft"] = current
    if settings.retopo_patch_from_first:
        step = draft.get("first_loft_step", step)
    if settings.retopo_patch_auto_loft:
        counts = [max(1, min(128, round(distance(a[1], b[1]) / max(step, 1e-8)))) for a, b in zip(ends, tips)]
        if settings.retopo_patch_match_loft:
            counts = [max(1, round(sum(counts) / 2))] * 2
    else:
        counts = [settings.retopo_patch_loft_divisions] * 2
    bound = bound_nodes(draft['lines'])
    for (a, p), (b, q), count in zip(ends, tips, counts):
        if existing_line(draft['lines'], a, b):
            continue
        route = geometry_route(mesh, bound.get(a), bound.get(
            b), surface) if settings.retopo_patch_geometry and settings.retopo_patch_loft_geometry else []
        if route:
            add_line(draft, (a, b), [mesh.vertices[i].co for i in route], len(route) - 1, route)
        else:
            pts = [surface.project(p.lerp(q, i / count)) for i in range(count + 1)]
            add_line(draft, (a, b), pts, count)


def boundary_hit(patch, lines, surface, xy, radius):
    best = None
    for key, _ in patch['sides']:
        line = lines[key]
        points = list(map(Vector, line['points']))
        pixels = [surface.screen(p) for p in points]
        for i, (a, b) in enumerate(zip(pixels, pixels[1:])):
            if a is None or b is None:
                continue
            distance, t = nearest_part(xy, a, b)
            if line.get('verts'):
                t = float(t >= .5)
                distance = (xy-a.lerp(b, t)).length
            elif i == 0 and (xy-a).length <= radius and t < .5:
                distance, t = (xy-a).length, 0.
            elif i == len(points)-2 and (xy-b).length <= radius and t > .5:
                distance, t = (xy-b).length, 1.
            if distance <= radius and (best is None or distance < best[0]):
                co = points[i].lerp(points[i+1], t)
                if surface.visible(surface.project(co)):
                    best = distance, key, (i+t)/(len(points)-1), co
    return best


def division_inside(patch, lines, surface, coords):
    polygon = []
    for key, rev in patch['sides']:
        pts = lines[key]['points']
        polygon.extend(surface.screen(Vector(p)) for p in (pts[::-1] if rev else pts)[:-1])
    trace = [surface.screen(co) for co in coords]
    if any(p is None for p in polygon+trace):
        return False
    sides = list(zip(polygon, polygon[1:]+polygon[:1]))
    segments = list(zip(trace, trace[1:]))
    for i, (a, b) in enumerate(segments):
        if (a-b).length < 1e-5:
            continue
        mid = (a+b)*.5
        # Midpoint inclusion alone misses strokes that leave a concave boundary
        # and come back. Allow boundary intersections only at the two cut ends.
        inside = False
        for c, d in sides:
            if (c.y > mid.y) != (d.y > mid.y) and mid.x < (d.x-c.x)*(mid.y-c.y)/(d.y-c.y)+c.x:
                inside = not inside
            hit = geometry.intersect_line_line_2d(a, b, c, d)
            if hit is not None and not ((i == 0 and (hit-a).length < .1) or
                                        (i == len(segments)-1 and (hit-b).length < .1)):
                return False
        if not inside:
            return False
        if any(geometry.intersect_line_line_2d(a, b, c, d) is not None for c, d in segments[:max(0, i-1)]):
            return False
    return True


def finish_division(context, draft, path, stroke, *, automatic=False):
    from retopology_patch_lines import divide_patch
    settings = context.scene
    if automatic and not any(key_of(p['sides']) in stroke.divide_from and
                             boundary_hit(p, draft['lines'], stroke.base, path[-1], settings.retopo_patch_snap)
                             for p in draft['patches']):
        return False
    surface, path, samples = stroke.completed_path(path)
    if not surface.targets or len(path) < 2:
        raise ValueError("Draw a divider on the target surface")
    if stroke.straight and samples is None:
        start, end = path[0], path[-1]
        n = max(2, min(256, ceil((end-start).length/settings.retopo_patch_density)))
        path = [start.lerp(end, i/n) for i in range(n+1)]
        samples = None
    refresh_geometry(context.object.data, draft['lines'])
    points = samples or [surface.require_hit(xy) for xy in path]
    parents = draft['patches'] if automatic or not selected_patch(draft) else [selected_patch(draft)]
    matches = []
    for parent in parents:
        ends = [boundary_hit(parent, draft['lines'], surface, xy, settings.retopo_patch_snap)
                for xy in (path[0], path[-1])]
        if all(ends):
            coords = [ends[0][3], *points[1:-1], ends[1][3]]
            if division_inside(parent, draft['lines'], surface, coords):
                matches.append((parent, ends, coords))
    if automatic and not matches:
        return False
    if len(matches) != 1:
        raise ValueError("Start and end on the boundary of one patch and keep the divider inside it")
    parent, ends, coords = matches[0]
    divider = divide_patch(draft, parent, [(hit[1], hit[2]) for hit in ends], coords, settings.retopo_patch_divisions)
    if not stroke.straight:
        curves.fit_line(draft['lines'][divider], surface)
        if not division_inside(parent, draft['lines'], surface, list(map(Vector, draft['lines'][divider]['points']))):
            raise ValueError("The fitted divider leaves this patch")
    expected = {key_of(p['sides']) for p in draft['patches']}
    rebuild(draft, surface)
    if expected != {key_of(p['sides']) for p in draft['patches']}:
        raise ValueError("The divider does not form two valid patch regions")
    if getattr(settings, 'retopo_patch_auto_divisions', False):
        children = [p for p in draft['patches'] if divider in dict(p['sides'])]
        fit_divisions(draft,children,set(draft['lines'])-{divider},surface,settings.retopo_patch_allow_triangles)
    return True


def finish_line(context, draft, path, stroke=None):
    old_regions = {key_of(p['sides']) for p in draft['patches']}
    settings, mesh = context.scene, context.object.data
    stroke = stroke or PatchStroke(context, draft)
    raw_start, raw_end = path[0], path[-1]
    surface, path, samples = stroke.completed_path(path)
    if not surface.targets:
        raise ValueError("Choose a visible target for the patch")
    refresh_geometry(mesh, draft['lines'])
    if samples is not None and len(path) < 2:
        raise ValueError("Draw on the editable side of the mirror")
    if len(path) < 2 or sum((b - a).length for a, b in zip(path, path[1:])) < 5:
        raise ValueError("Drag across the target to draw a patch line")
    start_xy, end_xy = path[0], path[-1]
    start = samples[0] if samples else surface.hit(start_xy)
    end = samples[-1] if samples else surface.hit(end_xy)
    if stroke.snap_start and (start_xy-raw_start).length < 1:
        snapped = stroke.base.target_vertex(start_xy)
        if snapped is not None:
            start = surface.symmetry.constrain(snapped, original=start)
    if stroke.snap_end and (end_xy-raw_end).length < 1:
        snapped = stroke.base.target_vertex(end_xy)
        if snapped is not None:
            end = surface.symmetry.constrain(snapped, original=end)
    a, p, vi = endpoint(draft, surface, mesh, start_xy, start, settings.retopo_patch_snap, corners=stroke.corners)
    b, q, vj = endpoint(draft, surface, mesh, end_xy, end, settings.retopo_patch_snap, corners=stroke.corners)
    if p is None or q is None:
        raise ValueError("Draw the patch line on a visible target")
    nodes = node_positions(draft['lines'])
    if (start_xy - end_xy).length < settings.retopo_patch_snap and b not in nodes and vj < 0:
        b, q, vj = a, p, vi
    route = geometry_route(mesh, vi if vi >= 0 else None, vj if vj >= 0 else None,
                           surface, path) if settings.retopo_patch_geometry else []
    if route:
        coords = [mesh.vertices[i].co.copy() for i in route]
    elif settings.retopo_patch_mode == 'STRAIGHT':
        count = max(2, min(256, ceil((end_xy - start_xy).length / settings.retopo_patch_density)))
        if settings.retopo_patch_screen_project and settings.retopo_patch_conform_lines:
            coords = samples or [surface.require_hit(start_xy.lerp(end_xy, i / count)) for i in range(count + 1)]
        else:
            coords = [p.lerp(q, i / count) for i in range(count + 1)]
            if settings.retopo_patch_conform_lines:
                coords = [surface.project(co) for co in coords]
    else:
        interior = samples[1:-1] if samples else [surface.require_hit(xy) for xy in path[1:-1]]
        controls = [p, *interior, q]
        coords = smooth_points(controls, settings.retopo_patch_smooth, surface)
        if samples:
            coords = [surface.symmetry.constrain(co, original=original) for co, original in zip(coords, controls)]
    coords[0], coords[-1] = p, q
    fit_keys = []
    previous = draft['line']
    if draft['extend'] and previous in draft['lines']:
        line = draft['lines'][previous]
        if line.get('verts') or route or not set(line['nodes']).intersection((a, b)):
            raise ValueError("Extend a freehand line from one of its endpoints")
        if b in line['nodes']:
            coords.reverse()
            a, b = b, a
            vi, vj = vj, vi
        if a == line['nodes'][0]:
            line['nodes'].reverse()
            line['points'].reverse()
        if a != line['nodes'][-1] or b == line['nodes'][0]:
            raise ValueError("Choose an open end and a new destination")
        if sum(a in item['nodes'] for item in draft['lines'].values()) > 1:
            raise ValueError("Extend only a free endpoint")
        line['nodes'][-1] = b
        line['points'] += [tuple(co) for co in coords[1:]]
        line['anchors'] = {n: i for n, i in line.get('anchors', {}).items() if n in line['nodes']}
        if vj >= 0:
            line['anchors'][b] = vj
        draft['extend'] = False
        current = previous
    elif a == b:
        if len(coords) < 4 or route:
            raise ValueError("Draw a closed outline with at least two distinct sides")
        mid = len(coords) // 2
        middle = new_node(draft)
        id1 = add_line(draft, (a, middle), coords[:mid + 1], settings.retopo_patch_divisions)
        fit_keys.append(id1)
        current = add_line(draft, (middle, a), coords[mid:-1] + [p], settings.retopo_patch_divisions)
        if vi >= 0:
            for i in (id1, current):
                draft['lines'][i]['anchors'] = {a: vi}
    else:
        if route:
            duplicate = next((key for key, line in draft['lines'].items()
                              if line.get('verts') in (route, list(reversed(route)))), None)
            if duplicate is not None:
                set_selected_line(draft, duplicate)
                return
        current = add_line(draft, (a, b), coords, settings.retopo_patch_divisions, route or None)
        line = draft['lines'][current]
        line['anchors'] = {n: i for n, i in ((a, vi), (b, vj)) if i >= 0}
        if settings.retopo_patch_loft and previous in draft['lines']:
            loft_sides(draft, previous, current, surface, mesh, settings)
    if not route and settings.retopo_patch_mode == 'FREEHAND':
        for key in [*fit_keys, current]:
            curves.fit_line(draft['lines'][key], surface)
    draft.update(previous=previous, line=current, patch=None, position=.5)
    rebuild(draft, surface)
    finish_regions(draft,surface,mesh,settings,old_regions,changed={current})


def brush_line_at(draft, surface, xy, radius):
    """Prefer the nearest visible movable line sample, independently of prior RMB selection."""
    best, picked = radius * radius, None
    for key, line in draft["lines"].items():
        if line.get("verts"):
            continue
        for point in line["points"][1:-1]:
            co = Vector(point)
            if getattr(surface, "symmetry", None):
                co = surface.symmetry.constrain(co)
            pos = surface.screen(co)
            if pos is None:
                continue
            distance = (pos - xy).length_squared
            if distance < best and surface.visible(co):
                best, picked = distance, key
    return picked


def smooth_line_dab(line, surface, xy, radius, strength):
    """Brush one free guide using a screen-space support, preserving its shared endpoints."""
    from .retopology_mirror import clip_movement
    if line.get("verts") or len(line["points"]) < 3 or strength <= 0:
        return False
    original = [Vector(co) for co in line["points"]]
    symmetry = getattr(surface, "symmetry", None)
    points = [symmetry.constrain(co) for co in original] if symmetry else original
    screen = [surface.screen(co) for co in points]
    # Sample farther along densely drawn curves. A single-neighbor average becomes
    # imperceptible with a tablet's densely sampled input.

    def neighbor(i, step):
        j = i + step
        distance = 0.0
        while 0 <= j < len(points) and screen[j] is not None:
            segment = (screen[j] - screen[j - step]).length
            remaining = radius * .4 - distance
            if segment > 0 and segment >= remaining:
                return points[j - step].lerp(points[j], remaining / segment)
            distance += segment
            j += step
        return points[j - step]

    changed = False
    for i, co in enumerate(points[1:-1], 1):
        pos = screen[i]
        if pos is None or (distance := (pos - xy).length) >= radius or not surface.visible(co):
            continue
        average = (neighbor(i, -1) + neighbor(i, 1)) * .5
        proposed = surface.project(co.lerp(average, strength * (1 - distance / radius)))
        proposed = clip_movement(surface, proposed, co)
        if (proposed - original[i]).length_squared > 1e-18:
            line["points"][i] = proposed[:]
            changed = True
    return changed


def draw_smooth_cursor(context, xy, *, modal=False):
    # The modal stroke receives the latest pointer position before the hover handler.
    if not modal and _stroke and _stroke[2] and context.region.as_pointer() == _stroke[0]:
        return
    from gpu_extras.presets import draw_circle_2d
    radius = context.scene.retopology_radius
    draw_circle_2d(xy, (.04,.12,.14,1), radius+1, segments=64)
    draw_circle_2d(xy, (.28,1,.77,1), radius, segments=64)


def center_of(patch, lines):
    pts = [Vector(co) for line_id, rev in patch['sides'] for co in lines[line_id]['points']]
    return sum(pts, Vector()) / len(pts)


def hit_test(draft, surface, xy):
    nearest = []
    for patch in draft['patches']:
        center = surface.screen(surface.project(center_of(patch, draft['lines'])))
        if center is not None and (center - xy).length < 10:
            nearest.append(((center - xy).length, 'PATCH', key_of(patch['sides']), .5))
    for key, line in draft['lines'].items():
        path = [surface.screen(Vector(co)) for co in line['points']]
        for i, (a, b) in enumerate(zip(path, path[1:])):
            if a is None or b is None:
                continue
            dist, t = nearest_part(xy, a, b)
            if dist < 10:
                nearest.append((dist, 'LINE', key, (i + t) / (len(path) - 1)))
    return min(nearest, key=lambda x: x[0]) if nearest else None


class PatchOperator:
    @classmethod
    def poll(cls, context):
        return active_tool(context)


class RETOPOLOGY_OT_patch_smooth(PatchOperator, Operator):
    bl_idname = "retopology.patch_smooth"
    bl_label = "Smooth Patch"
    bl_description = "Brush a free patch line under the cursor, or relax existing Retopo Mesh vertices"
    bl_options = {'UNDO', 'BLOCKING'}

    def invoke(self, context, event):
        global _stroke, _smooth_preview
        from .retopology import RelaxStroke

        if _stroke is not None:
            return {'CANCELLED'}
        self.owner = context.object
        self.mesh = self.owner.data
        self.vertex_count = len(self.mesh.vertices)
        self.start_draft = self.owner.retopo_patch_draft
        self.draft = read_draft(self.owner)
        self.radius = context.scene.retopology_radius
        self.strength = context.scene.retopo_patch_brush_strength
        self.last_dab = Vector((event.mouse_region_x, event.mouse_region_y))
        self.path = [self.last_dab]
        self.original = {}
        self.relax = None
        self.changed = False
        surface = surface_for(context)
        if not surface.targets:
            self.report({'INFO'}, "Add a visible mesh in Retopology Targets")
            return {'CANCELLED'}
        # A hit on a guide targets that line for the whole stroke. Otherwise
        # the ordinary surface Relax brush uses the same radius and strength.
        self.guide_surface = constrained_surface(context, self.draft) if self.draft["lines"] else None
        # On a populated mesh, starting on the guide targets it. Starting over
        # the nearby faces leaves the full brush radius available for mesh relax.
        pick_radius = min(12, self.radius) if self.vertex_count else self.radius
        self.line = (brush_line_at(self.draft, self.guide_surface, self.last_dab, pick_radius)
                     if self.guide_surface else None)
        if self.line is None:
            if not len(self.mesh.vertices):
                return {'CANCELLED'}
            self.relax = RelaxStroke(self.mesh, surface, context.scene.retopology_relax_curvature)
        else:
            _smooth_preview = (self.owner, self.draft)
        _stroke = (context.region.as_pointer(), self.path, True)
        try:
            self.dab(self.smoothing_surface(context), self.last_dab)
        except (ValueError, RuntimeError) as error:
            self.cancel(context)
            self.report({'INFO'}, str(error))
            return {'CANCELLED'}
        context.window_manager.modal_handler_add(self)
        context.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def smoothing_surface(self, context):
        return surface_for(context) if self.line is None else self.guide_surface

    def dab(self, surface, xy):
        if self.line is None:
            changed = self.relax.dab(self.mesh, surface, xy, self.radius, self.strength, self.original)
            if changed:
                self.mesh.update()
        else:
            line = self.draft['lines'][self.line]
            changed = smooth_line_dab(line, surface, xy, self.radius, self.strength)
        self.changed |= changed
        if changed:
            _cache.clear()

    def sample_to(self, context, xy):
        self.path[:] = [xy]
        spacing = max(2.0, .2 * self.radius)
        delta = xy - self.last_dab
        steps = int(delta.length / spacing)
        if steps:
            surface = self.smoothing_surface(context)
            direction = delta.normalized()
            for _ in range(steps):
                self.last_dab = self.last_dab + spacing * direction
                self.dab(surface, self.last_dab)
        context.area.tag_redraw()

    def close(self, context):
        global _stroke, _smooth_preview
        if self.relax is not None:
            self.relax.close()
            self.relax = None
        _stroke = _smooth_preview = None
        _cache.clear()
        if context.area:
            context.area.tag_redraw()

    def cancel(self, context):
        if self.original and self.owner.data == self.mesh and len(self.mesh.vertices) == self.vertex_count:
            for i, co in self.original.items():
                self.mesh.vertices[i].co = co
            self.mesh.update()
        self.close(context)

    def modal(self, context, event):
        if (event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or context.object != self.owner
                or self.owner.data != self.mesh or len(self.mesh.vertices) != self.vertex_count
                or self.owner.retopo_patch_draft != self.start_draft or not active_tool(context)):
            self.cancel(context)
            return {'CANCELLED'}
        if event.type == 'MOUSEMOVE':
            try:
                self.sample_to(context, Vector((event.mouse_region_x, event.mouse_region_y)))
            except (ValueError, RuntimeError) as error:
                self.cancel(context)
                self.report({'INFO'}, str(error))
                return {'CANCELLED'}
            return {'RUNNING_MODAL'}
        if event.value != 'RELEASE' or event.type not in {'LEFTMOUSE', 'LEFT_SHIFT', 'RIGHT_SHIFT'}:
            return {'RUNNING_MODAL'}
        try:
            self.sample_to(context, Vector((event.mouse_region_x, event.mouse_region_y)))
            if self.line is not None and self.changed:
                rebuild(self.draft, self.smoothing_surface(context))
                persist(context, self.draft)
        except (ValueError, RuntimeError) as error:
            self.cancel(context)
            self.report({'INFO'}, str(error))
            return {'CANCELLED'}
        self.close(context)
        return {'FINISHED'} if self.changed else {'CANCELLED'}


def curve_handles(draft, surface):
    line = draft['lines'].get(draft['line'])
    if not line or 'verts' in line:
        return []
    spans, handles = curves.controls(line)
    bound = bound_nodes(draft['lines'])
    projected = {k: surface.project(handles[k, 0]) for k in range(spans + 1)}
    if bpy.context.scene.retopo_patch_conform:
        for k, node in zip((0, spans), line['nodes']):
            if node not in bound:
                handles[k, 0] = projected[k]
    result = []
    for (k, side), co in handles.items():
        anchor = handles[k, 0]
        xy, root = surface.screen(co), surface.screen(anchor)
        if xy is None or root is None or not surface.visible(projected[k]):
            continue
        locked = not side and ((k == 0 and line['nodes'][0] in bound) or
                               (k == spans and line['nodes'][1] in bound))
        result.append(((k, side), xy, root, locked))
    return result


def draw_curve_handles(context):
    if (not active_tool(context) or not context.space_data.overlay.show_overlays or _stroke
            or not (context.window.ctrl_held or _smooth_preview)):
        return
    from gpu_extras.presets import draw_circle_2d
    draft = _smooth_preview[1] if _smooth_preview and _smooth_preview[0] == context.object else read_draft(
        context.object)
    if not draft['line']:
        return
    surface = constrained_surface(context, draft)
    handles = curve_handles(draft, surface)
    scale = context.preferences.system.ui_scale
    segments = [p.to_3d() for (_, side), xy, root, _ in handles if side for p in (root, xy)]
    if segments:
        sh = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
        sh.bind()
        sh.uniform_float("viewportSize", gpu.state.viewport_get()[2:])
        sh.uniform_float("lineWidth", 1.2*scale)
        sh.uniform_float("color", (.93, .85, .55, 1))
        batch_for_shader(sh, 'LINES', {"pos": segments}).draw(sh)
    if _smooth_preview and len(_smooth_preview)>2 and _smooth_preview[2] is not None:
        snap_xy = surface.screen(_smooth_preview[2])
        if snap_xy is not None:
            draw_circle_2d(snap_xy, (.25,1,.55,1), 10*scale, segments=32)
    for (_, side), xy, _, locked in handles:
        radius = (4 if side else 6)*scale
        draw_circle_2d(xy, (.08, .09, .10, 1), radius+scale, segments=24)
        draw_circle_2d(xy, (1, .3, .18, 1) if locked else (1, 1, .8, 1), radius, segments=24)


def nearest_curve_parameter(line, surface, xy, radius):
    points = [surface.screen(Vector(p)) for p in line['points']]
    parts = [(nearest_part(xy, a, b), i) for i, (a, b) in enumerate(zip(points, points[1:]))
             if a is not None and b is not None]
    if parts:
        (distance, fraction), i = min(parts)
        if distance <= radius:
            return (i + fraction)/(len(points)-1)
    return None


def weld_position(target, corners):
    co, node, _key, _u, vertex = target
    # A mesh snap binds the moving node itself to the picked vertex.
    return corners.get(node, co) if vertex is None else co


def weld_target(draft, surface, xy, source, radius, mesh=None, *, corners=None):
    """Pick a different node or an interior knot; exclude the whole moving fan."""
    positions = node_positions(draft['lines'])
    if corners is None:
        corners = projected_corners(draft, surface)
    forbidden = {n for line in draft['lines'].values() if source in line['nodes'] for n in line['nodes']}
    candidates = [(co, node, None, None, None) for node, co in positions.items() if node not in forbidden]
    for key, line in draft['lines'].items():
        if source in line['nodes']:
            continue
        if line.get('verts'):
            pts = list(map(Vector,line['points']))
        else:
            spans, handles = curves.controls(line)
            pts = [surface.project(handles[k,0]) for k in range(spans+1)]
        candidates.extend((co, None, key, k/(len(pts)-1), None) for k,co in enumerate(pts[1:-1],1))
    if mesh is not None and mesh.edges:
        vi = pen.pick(mesh, surface, xy, boundary=True, vertex_radius=radius)[0]
        if vi >= 0:
            boundary_edges(mesh)
            bindings = bound_nodes(draft['lines'])
            if vi in _boundaries.get("verts", ()) and vi not in bindings.values():
                candidates.append((mesh.vertices[vi].co.copy(), source, None, None, vi))
    best = None
    for item in candidates:
        co = weld_position(item, corners)
        p = surface.screen(co)
        if p is None or (d := (p-xy).length) > radius or (best and d >= best[0]):
            continue
        if surface.visible(surface.project(item[0])):
            best = d, item
    return best[1] if best else None


def weld_endpoint(draft, source, target, surface):
    from retopology_patch_lines import split_line, replace_split_side
    co, node, key, u, vertex = target
    lines = draft['lines']
    if node is None:
        line = lines[key]
        if line.get('verts'):
            node = split_line(draft,key,u)
        else:
            poly = curves.polygon(line)
            knot = round(u*((len(poly)-1)//3))
            curves.evaluate(line,poly,surface)
            node = split_line(draft,key,u)
        new_key = str(draft['next_line'])
        replace_split_side(draft,key,new_key)
        if not line.get('verts'):
            # Keep both exact cubics, including user-inserted knots.
            poly[3*knot] = co
            curves.evaluate(lines[key],poly[:3*knot+1],surface)
            curves.evaluate(lines[new_key],poly[3*knot:],surface)
        if any(len(p['sides'])>6 for p in draft['patches']):
            raise ValueError("This junction would create a patch with more than six sides")
    binding = vertex if vertex is not None else bound_nodes(lines).get(node)
    for line in lines.values():
        if source not in line['nodes']:
            continue
        if node != source and node in line['nodes']:
            raise ValueError("Cannot weld a side to its own opposite endpoint")
        end = line['nodes'].index(source)
        line['nodes'][end] = node
        poly = curves.polygon(line)
        j = 0 if end == 0 else -1
        poly[1 if end == 0 else -2] += co-poly[j]
        poly[j] = co
        curves.evaluate(line,poly,surface)
        if binding is not None:
            line.setdefault('anchors',{})[node]=binding
        if 'division_nodes' in line:
            line['division_nodes'] = [n for n in line['division_nodes'] if n != source]


def recover_seam_corners(draft, surface, settings, owner):
    """Repair old strokes snapped to the displayed seam rather than its stored corner."""
    lines = draft['lines']
    used = {k for p in draft['patches'] for k, _ in p['sides']}
    corners = {n for k in used for n in lines[k]['nodes']}
    positions = node_positions(lines)
    bound = bound_nodes(lines)
    incident = {}
    for k, line in lines.items():
        for node in line['nodes']:
            incident.setdefault(node, []).append(k)

    # Never use a screen radius here: opening the same file at a different
    # zoom or looking through a thin surface must not change its topology.
    candidates = {}
    for tip, edges in incident.items():
        if len(edges) != 1 or tip in bound or tip in corners:
            continue
        key = edges[0]
        line = lines[key]
        if not corners.intersection(line['nodes']):
            continue
        points = list(map(Vector, line['points']))
        spacing = sum((a - b).length for a, b in zip(points, points[1:])) / line['divisions']
        for plane in surface.symmetry.planes:
            if any(abs(plane.distance(p)) > plane.tolerance for p in points):
                continue
            projected = surface.project(positions[tip])
            for node in corners.difference(bound, line['nodes']):
                pos = positions[node]
                distance = (positions[tip] - pos).length
                if abs(plane.distance(pos)) > plane.tolerance or distance > plane.epsilon:
                    continue
                # A small fraction of one edge, and only when projection
                # actually brings the two endpoints together.
                gap = (projected - surface.project(pos)).length
                if gap < min(spacing * .025, distance * .25):
                    candidates.setdefault(tip, set()).add(node)

    for tip, matches in candidates.items():
        if len(matches) != 1:
            continue
        node, = matches
        if sum(node in targets for targets in candidates.values()) != 1:
            continue
        trial = deepcopy(draft)
        weld_endpoint(trial, tip, (positions[node], node, None, None, None), surface)
        rebuild(trial, surface)
        previous = {key_of(p['sides']) for p in draft['patches']}
        fresh = [p for p in trial['patches'] if key_of(p['sides']) not in previous]
        if len(fresh) != 1 or len(trial['patches']) != len(previous) + 1:
            continue
        sides = dict(fresh[0]['sides'])
        neighbors = [p for p in draft['patches'] if sides.keys() & dict(p['sides']).keys()]
        if incident[tip][0] not in sides or len(neighbors) < 2:
            continue
        if settings.retopo_patch_auto_divisions:
            fit_divisions(trial, fresh, used, surface, settings.retopo_patch_allow_triangles)
        result = solve(trial, surface.base, settings, owner)
        if trial['patches'].index(fresh[0]) in result.skipped:
            continue
        draft.update(trial)
        used.update(sides)


class RETOPOLOGY_OT_patch_curve(PatchOperator, Operator):
    bl_idname = "retopology.patch_curve"
    bl_label = "Edit Patch Curve"
    bl_options = {'UNDO', 'BLOCKING'}

    @classmethod
    def poll(cls, context):
        return active_tool(context)

    def invoke(self, context, event):
        global _smooth_preview
        if _smooth_preview or _stroke:
            return {'CANCELLED'}
        if not event.ctrl:
            return {'PASS_THROUGH'}
        self.owner = context.object
        self.saved = self.owner.retopo_patch_draft
        self.draft = read_draft(self.owner)
        self.before = read_draft(self.owner)
        self.key = self.draft['line']
        self.start = Vector((event.mouse_region_x, event.mouse_region_y))
        surface = constrained_surface(context, self.draft)
        hits = [((xy-self.start).length, abs(h[1]), h, locked) for h, xy, root, locked in curve_handles(self.draft, surface)
                if (xy-self.start).length <= 9*context.preferences.system.ui_scale]
        self.parameter = None
        self.endpoint_node = None
        self.corners = {}
        if not hits:
            prepare_overlay(context)
            key = hovered_guide(context, self.start)
            if key is None:
                return {'PASS_THROUGH'}
            if self.draft['lines'][key].get('verts'):
                return {'PASS_THROUGH'}
            set_selected_line(self.draft, key)
            self.key = key
            line = self.before['lines'][key]
            if line.get('verts'):
                persist(context, self.draft)
                self.report({'INFO'}, "Geometry lines follow the existing mesh")
                return {'FINISHED'}
            # A first drag can catch a knot before its handles have been displayed.
            hits = [((xy-self.start).length, 0, h, locked)
                    for h, xy, _, locked in curve_handles(self.draft, surface)
                    if not h[1] and (xy-self.start).length <= 9*context.preferences.system.ui_scale]
        line = self.before['lines'][self.key]
        if hits:
            _, _, self.handle, locked = min(hits)
            if locked:
                persist(context, self.draft)
                self.report({'INFO'}, "Bound endpoints follow their mesh vertices")
                return {'FINISHED'}
            spans, handles = curves.controls(line)
            k, side = self.handle
            self.base = handles[self.handle]
            self.targets = [(self.key, self.handle)]
            if not side and k in {0, spans}:
                node = self.endpoint_node = line['nodes'][int(k != 0)]
                self.corners = projected_corners(self.before, surface)
                for key, other in self.before['lines'].items():
                    if key != self.key and node in other['nodes']:
                        last, _ = curves.controls(other)
                        self.targets.append((key, (last if node == other['nodes'][1] else 0, 0)))
        else:
            points = list(map(Vector, line['points']))
            pixels = [surface.screen(co) for co in points]
            parts = [(nearest_part(self.start, a, b), i) for i, (a, b) in enumerate(zip(pixels,pixels[1:]))
                     if a is not None and b is not None]
            if not parts:
                return {'CANCELLED'}
            (_, fraction), index = min(parts)
            self.parameter = min(.9999, max(.0001, (index+fraction)/(len(points)-1)))
            self.base = curves.sample(points, self.parameter)
        self.click_u = (None if hits and self.handle[1] == 0 else
                        nearest_curve_parameter(line, surface, self.start, 5*context.preferences.system.ui_scale))
        self.changed = False
        _smooth_preview = (self.owner, self.draft)
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        global _smooth_preview
        _smooth_preview = None
        _cache.clear()
        context.area.tag_redraw()

    def modal(self, context, event):
        global _smooth_preview
        if (event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or context.object != self.owner
                or self.owner.retopo_patch_draft != self.saved or _smooth_preview is None or not self.poll(context)):
            self.cancel(context)
            return {'CANCELLED'}
        release = (event.value == 'RELEASE' and (event.type == 'LEFTMOUSE' or
                   (event.type in {'LEFT_CTRL', 'RIGHT_CTRL'} and not event.ctrl)))
        if not release and event.type != 'MOUSEMOVE':
            return {'RUNNING_MODAL'}
        xy = Vector((event.mouse_region_x, event.mouse_region_y))
        surface = constrained_surface(context, self.before)
        original_xy = surface.screen(self.corners.get(self.endpoint_node, self.base))
        try:
            if original_xy is None:
                raise ValueError("Bring the curve into view")
            destination = original_xy + xy-self.start
            self.changed = (xy-self.start).length > 3
            snap = (weld_target(self.before, surface, destination, self.endpoint_node,
                                context.scene.retopo_patch_snap, self.owner.data, corners=self.corners)
                    if self.endpoint_node is not None and self.changed else None)
            _smooth_preview = (self.owner, self.draft, weld_position(snap, self.corners) if snap else None)
            if snap:
                delta = snap[0] - self.base
            elif not self.changed:
                delta = Vector((0,0,0))
            elif self.parameter is None and self.handle[1]:
                from bpy_extras.view3d_utils import region_2d_to_location_3d
                world = region_2d_to_location_3d(context.region, context.region_data,
                                                 destination, surface.matrix@self.base)
                delta = surface.inverse@world-self.base
            else:
                delta = surface.require_hit(destination)-self.base
            targets = [(self.key, None)] if self.parameter is not None else self.targets
            for key, handle in targets:
                original = self.before['lines'][key]
                if self.changed:
                    curves.move(self.draft['lines'][key], original, handle, self.parameter, delta, surface)
                else:
                    self.draft['lines'][key] = original.copy()
            _cache.clear()
            context.area.tag_redraw()
            if not release:
                return {'RUNNING_MODAL'}
            if snap:
                weld_endpoint(self.draft,self.endpoint_node,snap,surface)
            elif not self.changed and self.click_u is not None:
                self.changed = curves.insert_knot(self.draft['lines'][self.key],self.click_u,surface)
            if self.changed:
                expected = {key_of(p['sides']) for p in self.draft['patches']}
                rebuild(self.draft, surface)
                if not expected.issubset({key_of(p['sides']) for p in self.draft['patches']}):
                    raise ValueError("The curve would open or cross an existing patch")
            if snap:
                finish_regions(self.draft,surface,self.owner.data,context.scene,expected,
                               changed={key for key,_ in self.targets})
            selected = self.before['line'] != self.key
            if self.changed or selected:
                persist(context, self.draft)
        except (ValueError, RuntimeError) as err:
            self.report({'INFO'}, str(err))
            self.cancel(context)
            return {'CANCELLED'}
        self.cancel(context)
        return {'FINISHED'} if self.changed or selected else {'CANCELLED'}


class RETOPOLOGY_OT_patch_remove_knot(PatchOperator, Operator):
    bl_idname = "retopology.patch_remove_knot"
    bl_label = "Remove Patch Control Point"
    bl_options = {'UNDO'}

    def invoke(self, context, event):
        if _stroke or _smooth_preview or not context.space_data.overlay.show_overlays:
            return {'CANCELLED'}
        draft = read_draft(context.object)
        line = draft['lines'].get(draft['line'])
        if not line or line.get('verts'):
            return {'CANCELLED'}
        surface = constrained_surface(context, draft)
        xy = Vector((event.mouse_region_x, event.mouse_region_y))
        handles = [((p-xy).length, abs(handle[1]), handle) for handle,p,_,_ in curve_handles(draft,surface)
                   if (p-xy).length <= 9*context.preferences.system.ui_scale]
        if not handles:
            return {'CANCELLED'}
        knot, side = min(handles)[2]
        if side or not curves.remove_knot(line,knot,surface):
            return {'CANCELLED'}
        expected = {key_of(p['sides']) for p in draft['patches']}
        rebuild(draft,surface)
        if not expected.issubset({key_of(p['sides']) for p in draft['patches']}):
            self.report({'INFO'}, "Removing this knot would open or cross a patch")
            return {'CANCELLED'}
        persist(context,draft)
        return {'FINISHED'}


class RETOPOLOGY_OT_patch_draw(PatchOperator, Operator):
    bl_idname = "retopology.patch_draw"
    bl_label = "Draw Patch Line"
    bl_options = {'UNDO', 'BLOCKING'}

    def invoke(self, context, event):
        global _stroke
        if _stroke is not None or _smooth_preview:
            return {'CANCELLED'}
        start = Vector((event.mouse_region_x, event.mouse_region_y))
        self.path = [start]
        self.owner = context.object
        self.dragging = False
        self.stroke = PatchStroke(context, read_draft(self.owner))
        self.stroke.snap_start = self.stroke.snap_end = event.ctrl
        draft = self.stroke.draft
        self.stroke.divide_from = [key_of(p['sides']) for p in draft['patches']
                                   if not event.ctrl and not draft['extend'] and
                                   boundary_hit(p, draft['lines'], self.stroke.base, start, context.scene.retopo_patch_snap)]
        _stroke = (context.region.as_pointer(), self.path, False, self.stroke)
        context.window_manager.modal_handler_add(self)
        context.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        global _stroke
        _stroke = None
        if context.area:
            context.area.tag_redraw()

    def modal(self, context, event):
        if event.type in {
            'ESC',
            'RIGHTMOUSE',
                'WINDOW_DEACTIVATE'} or context.object != self.owner or not active_tool(context):
            self.cancel(context)
            return {'CANCELLED'}
        xy = Vector((event.mouse_region_x, event.mouse_region_y))
        if event.type in {'MOUSEMOVE','LEFTMOUSE'}:
            self.dragging |= (xy-self.path[0]).length > context.preferences.inputs.drag_threshold_mouse
        if event.type == 'MOUSEMOVE':
            self.stroke.cursor = xy
            self.stroke.snap_end = event.ctrl
            if (xy - self.path[-1]).length >= context.scene.retopo_patch_density:
                self.path.append(xy)
            context.area.tag_redraw()
        if event.type != 'LEFTMOUSE' or event.value != 'RELEASE':
            return {'RUNNING_MODAL'}
        if xy != self.path[-1]:
            self.path.append(xy)
        self.cancel(context)
        draft = read_draft(self.owner)
        if not self.dragging and not self.stroke.snap_start:
            if not draft['lines'] or not context.space_data.overlay.show_overlays:
                return {'CANCELLED'}
            prepare_overlay(context)
            key = hovered_guide(context, self.path[0])
            if key is None:
                return {'CANCELLED'}
            set_selected_line(draft, key)
            u = nearest_curve_parameter(draft['lines'][key], self.stroke.base, self.path[0], float('inf'))
            if u is not None:
                draft['position'] = u
            persist(context, draft)
            return {'FINISHED'}
        self.stroke.snap_end = event.ctrl
        try:
            if context.scene.retopo_patch_action == 'DIVIDE':
                finish_division(context, draft, self.path, self.stroke)
            elif not (self.stroke.divide_from and finish_division(context, draft, self.path, self.stroke, automatic=True)):
                finish_line(context, draft, self.path, self.stroke)
        except (ValueError, RuntimeError) as e:
            self.report({'INFO'}, str(e))
            return {'CANCELLED'}
        persist(context, draft)
        return {'FINISHED'}


class RETOPOLOGY_OT_patch_select(PatchOperator, Operator):
    bl_idname = "retopology.patch_select"
    bl_label = "Select Patch or Line"
    bl_options = {'UNDO'}

    def invoke(self, context, event):
        draft = read_draft(context.object)
        hit = hit_test(draft, surface_for(context), Vector((event.mouse_region_x, event.mouse_region_y)))
        if hit:
            _, kind, key, position = hit
            if kind == 'LINE':
                if draft['line'] != key:
                    draft['previous'] = draft['line']
                draft.update(line=key, patch=None, position=position)
            else:
                draft.update(patch=key, line=None)
        else:
            draft.update(line=None, patch=None)
        persist(context, draft)
        return {'FINISHED'}


class RETOPOLOGY_OT_patch_adjust(PatchOperator, Operator):
    bl_idname = "retopology.patch_adjust"
    bl_label = "Adjust Patch Divisions or Pattern"
    bl_options = {'UNDO'}
    step: IntProperty(default=1, min=-1, max=1)
    hover: BoolProperty(default=True, options={'SKIP_SAVE'})

    def invoke(self, context, event):
        draft = read_draft(context.object)
        if self.hover and context.region.type == 'WINDOW':
            hit = hit_test(draft, surface_for(context), Vector((event.mouse_region_x, event.mouse_region_y)))
            if not hit:
                return {'PASS_THROUGH'}
            _, kind, key, _ = hit
            if kind == 'PATCH':
                draft.update(patch=key, line=None)
            else:
                draft.update(line=key, patch=None)
        return self.apply(context, draft)

    def execute(self, context):
        return self.apply(context, read_draft(context.object))

    def apply(self, context, draft):
        patch = selected_patch(draft)
        line = draft['lines'].get(draft['line'])
        if patch:
            patch['pattern'] = (patch['pattern'] + self.step) % len(solver.PATTERNS)
        elif line:
            if line.get('verts'):
                self.report({'INFO'}, "Geometry line divisions are fixed by the mesh")
                return {'CANCELLED'}
            line['divisions'] = min(128, max(1, line['divisions'] + self.step))
            line['manual_count'] = True
        else:
            return {'CANCELLED'}
        persist(context, draft)
        return {'FINISHED'}


def set_selected_line(draft, key):
    if draft['line'] != key:
        draft['previous'] = draft['line']
    draft.update(line=key, patch=None, position=.5)


def add_mesh_line(context, draft, surface):
    mesh = context.object.data
    chosen = [v.index for v in mesh.vertices if v.select and not v.hide]
    selected_edges = [e for e in mesh.edges if e.select and not e.hide]
    if selected_edges:
        boundaries = boundary_edges(mesh)
        graph = {}
        for edge in selected_edges:
            a, b = edge.vertices
            if tuple(sorted((a, b))) not in boundaries:
                raise ValueError("A geometry line must follow the mesh boundary")
            graph.setdefault(a, []).append(b)
            graph.setdefault(b, []).append(a)
        chosen = [v for v, adj in graph.items() if len(adj) == 1]
        if len(chosen) != 2 or any(len(adj) > 2 for adj in graph.values()):
            raise ValueError("Select one open boundary path without branches")
        route = [chosen[0]]
        visited = {chosen[0]}
        while True:
            nxt = next((v for v in graph[route[-1]] if v not in visited), None)
            if nxt is None:
                break
            route.append(nxt)
            visited.add(nxt)
        if len(route) != len(graph) or len(route) != len(selected_edges) + 1:
            raise ValueError("Select one connected open boundary path")
    else:
        if len(chosen) != 2:
            raise ValueError("Select two boundary vertices or one open boundary chain")
        route = geometry_route(mesh, *chosen, surface)
    if not route:
        raise ValueError("The vertices need a connecting mesh boundary")
    if isinstance(surface, PatchSurface) and any(not surface.inside(mesh.vertices[i].co) for i in route):
        raise ValueError("Select a mesh boundary on the editable side of the mirror")
    anchors = bound_nodes(draft['lines'])
    nodes = []
    for idx in chosen:
        node = next((n for n, i in anchors.items() if i == idx), None)
        if node is None:
            point = mesh.vertices[idx].co
            screen = surface.screen(point)
            if screen is not None:
                node, _, _ = endpoint(draft, surface, mesh, screen, point, context.scene.retopo_patch_snap, vi=idx)
            else:
                node = new_node(draft)
        nodes.append(node)
    key = add_line(draft, nodes, [mesh.vertices[i].co for i in route], len(route) - 1, route)
    set_selected_line(draft, key)


class RETOPOLOGY_OT_patch_edit(PatchOperator, Operator):
    bl_idname = "retopology.patch_edit"
    bl_label = "Edit Patch Lines"
    bl_options = {'UNDO'}
    hover: BoolProperty(default=False, options={'SKIP_SAVE'})

    def invoke(self, context, event):
        if self.hover and self.action == 'REMOVE':
            if (_stroke or not context.object.retopo_patch_draft or not context.space_data.overlay.show_overlays
                    or context.region.type != 'WINDOW'):
                return {'CANCELLED'}
            prepare_overlay(context)
            self.hover_key = hovered_guide(context, Vector((event.mouse_region_x, event.mouse_region_y)))
            if self.hover_key is None:
                return {'CANCELLED'}
        return self.execute(context)

    symmetry_axis: EnumProperty(items=tuple((axis, axis, "") for axis in "XYZ"), default='X')
    action: EnumProperty(items=(
        ('REMOVE', "Remove Selected", ""), ('CLEAR', "Clear Draft", ""),
        ('UNCONNECTED', "Clear Unconnected", ""), ('ENABLE', "Enable / Disable Patch", ""),
        ('OPTIMIZE', "Optimize for Quads", ""), ('GEOMETRY', "Add Geometry Line", ""),
        ('SMOOTH', "Smooth Selected Line", ""), ('EXTEND', "Extend Selected Line", ""),
        ('CLOSE', "Close Line", ""), ('CUT', "Cut at Selection", ""), ('WELD', "Weld Last Two Lines", ""),
        ('INTERSECT', "Intersect Last Two Lines", ""), ('SYMMETRY', "Project onto Mirror Plane", ""),
    ))

    def execute(self, context):
        # Header buttons may be invoked from the tool popover; projection uses the WINDOW region.
        region = next((r for r in context.area.regions if r.type == 'WINDOW'), None)
        if region is None:
            return {'CANCELLED'}
        with context.temp_override(region=region):
            draft = read_draft(context.object)
            lines = draft['lines']
            current, previous = draft['line'], draft['previous']
            surface = constrained_surface(context, draft)
            patch = selected_patch(draft)
            try:
                if self.action == 'CLEAR':
                    lines.clear()
                elif self.action == 'REMOVE':
                    removed = getattr(self, "hover_key", current)
                    if removed in lines:
                        from retopology_patch_lines import remove_line
                        remove_line(draft, removed)
                        if draft['line'] == removed:
                            draft.update(line=None, extend=False)
                        if draft['previous'] == removed:
                            draft['previous'] = None
                    elif patch:
                        patch['enabled'] = False
                    else:
                        raise ValueError("Select a line or a patch center first")
                elif self.action == 'UNCONNECTED':
                    used = {key for p in draft['patches'] for key, _ in p['sides']}
                    draft['lines'] = {k: line for k, line in lines.items() if k in used}
                else:
                    refresh_geometry(context.object.data, lines)
                    self.edit(context, draft, surface, patch, current, previous)
                prior = {key_of(p['sides']) for p in draft['patches']}
                rebuild(draft, surface)
                if self.action in {'GEOMETRY','CLOSE','INTERSECT','WELD'}:
                    finish_regions(draft,surface,context.object.data,context.scene,prior,
                                   changed={draft['line'],current,previous})
            except (ValueError, RuntimeError) as e:
                self.report({'INFO'}, str(e))
                return {'CANCELLED'}
            persist(context, draft)
        return {'FINISHED'}

    def edit(self, context, draft, surface, patch, current, previous):
        import retopology_patch_lines as editing
        lines = draft['lines']
        if self.action == 'GEOMETRY':
            add_mesh_line(context, draft, surface)
        elif self.action == 'OPTIMIZE':
            for key, n in solver.optimize_divisions(lines, draft['patches']).items():
                if not lines[key].get('verts'):
                    lines[key]['divisions'] = n
        elif self.action == 'ENABLE':
            if not patch:
                raise ValueError("Select the patch center first")
            patch['enabled'] = not patch.get('enabled', True)
        elif current not in lines:
            raise ValueError("Select a patch line first")
        elif self.action in {'WELD', 'INTERSECT'}:
            if previous not in lines or previous == current:
                raise ValueError("Right-click the first line, then right-click the second")
            if self.action == 'WELD':
                editing.join_lines(draft, current, previous)
            else:
                editing.intersect_lines(draft, previous, current, surface)
        elif self.action == 'CUT':
            editing.split_line(draft, current, draft['position'])
        elif self.action == 'CLOSE':
            editing.close_line(draft, current, surface)
        elif lines[current].get('verts'):
            raise ValueError("Existing geometry lines follow the original mesh")
        elif self.action == 'EXTEND':
            draft['extend'] = not draft['extend']
        elif self.action == 'SMOOTH':
            points = [Vector(p) for p in lines[current]['points']]
            surface = constrained_surface(context, draft, hints=points)
            lines[current]['points'] = [p[:]
                                        for p in smooth_points(points, max(.1, context.scene.retopo_patch_smooth), surface)]
        elif self.action == 'SYMMETRY':
            line = lines[current]
            if any(n in bound_nodes(lines) for n in line['nodes']):
                raise ValueError("Bound endpoints must stay on their existing mesh vertices")
            axis = "XYZ".index(self.symmetry_axis)
            flatten = surface.symmetry.on_plane
            projected = [flatten(surface.project(flatten(p, axis)), axis) for p in line['points']]
            line['points'] = [p[:] for p in projected]
            for other in lines.values():
                for j in (0, -1):
                    n = other['nodes'][j]
                    if n in line['nodes']:
                        other['points'][j] = line['points'][0 if line['nodes'][0] == n else -1]


def remaining_after_commit(draft, result, mapping):
    built = {i for i in result.face_patches}
    keep = [p for i, p in enumerate(draft['patches']) if i not in built]
    created = {key for i in built for key, _ in draft['patches'][i]['sides']}
    retained = {key for p in keep for key, _ in p['sides']}
    nodes = {}
    for key in created:
        line = draft['lines'][key]
        ids = result.lines[key]
        for j in (0, -1):
            nodes[line['nodes'][j]] = mapping[ids[j]]
        if key in retained:
            line['verts'] = [mapping[i] for i in ids]
            line['points'] = [tuple(result.coords[i]) for i in ids]
            line['divisions'] = len(ids) - 1
        else:
            del draft['lines'][key]
    for line in draft['lines'].values():
        line.setdefault('anchors', {}).update({n: nodes[n] for n in line['nodes'] if n in nodes})
    draft['patches'] = keep
    draft.update(line=None, previous=None, patch=None, extend=False)


def bevel_bindings(obj, bm):
    """Hold original BMesh elements until the native bevel has finished on its private copy."""
    owners = (obj,) if obj.data.users == 1 else (o for o in bpy.data.objects if o.data == obj.data)
    bindings = []
    bm.verts.ensure_lookup_table()
    for owner in owners:
        if not owner.retopo_patch_draft:
            continue
        draft = json.loads(owner.retopo_patch_draft)
        bound = bound_nodes(draft['lines'])
        ids = {i for line in draft['lines'].values() for i in line.get('verts', ())}
        ids.update(bound.values())
        if ids:
            held = {i: bm.verts[i] for i in ids if 0 <= i < len(bm.verts)}
            bindings.append((owner, draft, bound, held))
    return bindings


def remapped_bevel_drafts(mesh, bm, bindings):
    pending = []
    bm.verts.index_update()
    for owner,draft,bound,held in bindings:
        for line in draft['lines'].values():
            path = line.get('verts')
            if path:
                if all(i in held for i in path):
                    line['points'] = [tuple(mesh.vertices[i].co) for i in path]
                if all(i in held and held[i].is_valid for i in path) and all(
                        (edge := bm.edges.get((held[a], held[b]))) and len(edge.link_faces)<2
                        for a,b in zip(path,path[1:])):
                    line['verts'] = [held[i].index for i in path]
                else:
                    del line['verts']
            if line.get('anchors') or any(n in bound for n in line['nodes']):
                line['anchors'] = {n:held[bound[n]].index for n in line['nodes']
                                   if bound.get(n) in held and held[bound[n]].is_valid}
        pending.append((owner, json.dumps(draft,separators=(',', ':'))))
    return pending


class RETOPOLOGY_OT_patch_generate(PatchOperator, Operator):
    bl_idname = "retopology.patch_generate"
    bl_label = "Generate Patch Geometry"
    bl_description = "Generate the enabled patches and stitch their shared boundaries"
    bl_options = {'UNDO'}

    def execute(self, context):
        draft = read_draft(context.object)
        if not draft['patches']:
            self.report({'INFO'}, "Draw a closed boundary of two to six sides")
            return {'CANCELLED'}
        surface = surface_for(context)
        if context.scene.retopo_patch_conform and not surface.targets:
            self.report({'INFO'}, "Choose a visible target for surface projection")
            return {'CANCELLED'}
        try:
            refresh_geometry(context.object.data, draft['lines'])
            result = solve(draft, surface, context.scene, context.object)
            if not result.faces:
                raise ValueError(next(iter(result.skipped.values()), "No enabled patches to generate"))
            mapping = solver.commit(context.object.data, result)
            remaining_after_commit(draft, result, mapping)
        except (ValueError, RuntimeError) as e:
            self.report({'WARNING'}, str(e))
            return {'CANCELLED'}
        persist(context, draft)
        if result.skipped:
            self.report({'INFO'}, f"Generated {len(set(result.face_patches))} patches; {len(result.skipped)} pending")
        return {'FINISHED'}


def sampled_positions(points, count):
    from retopology_geometry import sample
    return sample(points, count) if len(points) > 1 and (points[-1] - points[0]).length_squared > 1e-16 else points


def prepare_overlay(context):
    settings = context.scene
    obj = context.object
    key = (obj.session_uid, obj.retopo_patch_draft, *(getattr(settings, "retopo_patch_" + p) for p in _OPTIONS))
    if key == _cache.get('key'):
        return _cache['batches']
    draft = _smooth_preview[1] if _smooth_preview and _smooth_preview[0] == obj else read_draft(obj)
    surface = surface_for(context)
    lines = draft['lines']
    solve_error = None
    try:
        refresh_geometry(obj.data, lines)
        result = solve(draft, surface, settings, obj)
    except (ValueError, RuntimeError) as error:
        solve_error = str(error)
        # A stale referenced boundary remains selectable and removable.
        result = None
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    wire = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
    point = gpu.shader.from_builtin('POINT_UNIFORM_COLOR_OUTLINE')
    batches = []

    def add(sh, kind, coords, color, size=1.0, indices=None):
        if len(coords):
            batches.append((sh, batch_for_shader(sh, kind, {"pos": coords}, indices=indices), color, size))
    if result and result.faces:
        tris = [(f[0], f[j], f[j + 1]) for f in result.faces for j in range(1, len(f) - 1)]
        borders = {tuple(sorted((v, f[j - 1]))) for f in result.faces for j, v in enumerate(f)}
        coords = np.asarray(result.coords, np.float32)
        add(shader, 'TRIS', coords, (.12, .66, .78, .18), indices=tris)
        add(wire, 'LINES', coords, (.65, .9, .95, .95), 1.3, list(borders))
    # Paint bound paths last, so the color identifies the same seam even where
    # it meets an ordinary draft line or the current mesh selection.
    bound_corners = {}
    free_corners = {}
    guides = {}
    for i, line in sorted(lines.items(), key=lambda item: (bool(item[1].get('verts')), item[0] == draft['line'])):
        pts = [Vector(p) for p in line['points']]
        ids = line.get('verts', ())
        bound = bool(ids)
        if bound:
            # One stale line can invalidate the combined solve. Other valid
            # bound lines still follow the exact mesh coordinates.
            if result is None:
                edges = boundary_edges(obj.data)
                bound = all(tuple(sorted((a, b))) in edges for a, b in zip(ids, ids[1:]))
            points = [obj.data.vertices[v].co.copy() for v in ids] if bound and result is None else pts
        elif result and i in result.lines:
            points = [result.coords[v] for v in result.lines[i]]
        else:
            points = sampled_positions(pts, line['divisions'] + 1)
        selected = i == draft['line']
        if bound:
            color = (1, .035, .025, 1)
            if selected:
                add(wire, 'LINE_STRIP', points, (1, .64, .48, 1), 5.4)
            add(wire, 'LINE_STRIP', points, color, 3.4)
            for j in (0, -1):
                bound_corners[line['nodes'][j]] = points[j]
        else:
            color = (1, .66, .14, 1) if selected else (.1, .83, 1, 1)
            add(wire, 'LINE_STRIP', points, color, 2.7)
            for j in (0, -1):
                free_corners[line['nodes'][j]] = points[j]
        guides[i] = (points, batches[-1][1])
        add(point, 'POINTS', points, color, 6 if bound else 5.2)
    add(point, 'POINTS', [co for node, co in free_corners.items() if node not in bound_corners],
        (.15, 1, .84, 1), 9)
    add(point, 'POINTS', list(bound_corners.values()), (1, .035, .025, 1), 9)
    notices = []
    suggestions = set()
    for i, p in enumerate(draft['patches']):
        color = (1, .79, .22, 1) if key_of(p['sides']) == draft['patch'] else (.64, .77, .82, 1)
        center = surface.project(center_of(p, lines))
        reason = result.skipped.get(i) if result else (solve_error if len(draft['patches']) == 1 else None)
        if not p['enabled']:
            color = (.7, .65, .54, 1)
            notices.append((center, "Patch disabled", ()))
        elif reason:
            color = (.95, .28, .18, 1)
            notices.append((center, reason, ()))
            if len(p['sides']) == 4 and ("fold" in reason or "division" in reason.lower()):
                keys = [key for key, _reverse in p['sides']]
                for side, opposite in zip(keys, keys[2:] + keys[:2]):
                    free, fixed = lines[side], lines[opposite]
                    if free.get('verts') or not fixed.get('verts'):
                        continue
                    counts = (free['divisions'], len(fixed['verts']) - 1)
                    if counts[0] == counts[1] or (side, counts) in suggestions:
                        continue
                    suggestions.add((side, counts))
                    points = guides[side][0]
                    notices.append((Vector(points[len(points)//2]), "Try {} → {} divisions", counts))
        add(point, 'POINTS', [center], color, 10.5)
    _cache.update(key=key, batches=batches, notices=notices, wire=wire, point=point, guides=guides, view_key=None,
                  objects={obj.session_uid, *(t.obj.original.session_uid for t in surface.targets),
                           *(m.mirror_object.session_uid for m in obj.modifiers
                             if m.type == 'MIRROR' and m.show_viewport and m.mirror_object)},
                  meshes={obj.data.session_uid, *(t.obj.data.original.session_uid for t in surface.targets)})
    return batches


def hovered_guide(context, xy):
    """Hit-test the same sampled polylines used by the viewport overlay."""
    matrix = context.region_data.perspective_matrix @ context.object.matrix_world
    width, height = context.region.width, context.region.height
    view_key = (tuple(tuple(row) for row in matrix), width, height)
    if view_key != _cache.get('view_key'):
        segments = []

        def screen(p):
            return Vector(((1 + p.x / p.w) * width / 2, (1 + p.y / p.w) * height / 2))

        for key, (points, _) in _cache['guides'].items():
            projected = [matrix @ Vector(co).to_4d() for co in points]
            for i, (a, b) in enumerate(zip(projected, projected[1:])):
                if min(a.w, b.w) <= 0:
                    continue
                segments.append((screen(a), screen(b), key, i))
        bounds = np.asarray([(min(a.x, b.x), min(a.y, b.y), max(a.x, b.x), max(a.y, b.y))
                             for a, b, _, _ in segments], dtype=np.float32).reshape(-1, 4)
        _cache.update(view_key=view_key, segments=segments, bounds=bounds)
    hits = []
    radius = 9 * context.preferences.system.ui_scale
    left, bottom, right, top = _cache['bounds'].T
    nearby = (left <= xy.x + radius) & (right >= xy.x - radius) & (bottom <= xy.y + radius) & (top >= xy.y - radius)
    for index in np.flatnonzero(nearby):
        a, b, key, i = _cache['segments'][index]
        distance, t = nearest_part(xy, a, b)
        if distance <= radius:
            hits.append((distance, key, i, t))
    if hits:
        surface = surface_for(context)
        for _, key, i, t in sorted(hits):
            points = _cache['guides'][key][0]
            co = Vector(points[i]).lerp(Vector(points[i+1]), t)
            if surface.visible(surface.project(co)):
                return key
    return None


def draw_overlay(context):
    if not active(context) or not context.space_data.overlay.show_overlays:
        return
    tool = active_tool(context)
    obj = context.object
    if not obj.retopo_patch_draft or not (tool or context.scene.retopo_patch_show_lines):
        return
    batches = prepare_overlay(context)
    if tool and not _stroke and not context.window.shift_held:
        from .retopology import _TOOL_PREVIEWS
        hover = _TOOL_PREVIEWS.get(context.window.as_pointer())
        if hover and hover['region'] == context.region.as_pointer() and hover['xy'] is not None:
            key = hovered_guide(context, hover['xy'])
            if key is not None:
                points = [item for item in batches if item[0] == _cache['point']]
                batches = [item for item in batches if item[0] != _cache['point']]
                batches.append((_cache['wire'], _cache['guides'][key][1], (1, .95, .35, 1), 4.5))
                batches.extend(points)
    depth, blend = gpu.state.depth_test_get(), gpu.state.blend_get()
    mask = gpu.state.depth_mask_get()
    try:
        gpu.state.depth_test_set('LESS_EQUAL')
        gpu.state.depth_mask_set(False)
        gpu.state.blend_set('ALPHA')
        with gpu.matrix.push_pop(), gpu.matrix.push_pop_projection():
            gpu.matrix.multiply_matrix(obj.matrix_world)
            m = gpu.matrix.get_projection_matrix()
            from .retopology_mirror import bias_projection
            bias_projection(context, obj, m, .00002, draft=True)
            gpu.matrix.load_projection_matrix(m)
            for sh, batch, color, size in batches:
                sh.bind()
                sh.uniform_float("color", color)
                if sh == _cache['wire']:
                    sh.uniform_float("viewportSize", gpu.state.viewport_get()[2:])
                    sh.uniform_float("lineWidth", size)
                elif sh == _cache['point']:
                    gpu.state.program_point_size_set(True)
                    sh.uniform_float("size", size * context.preferences.system.ui_scale)
                    sh.uniform_float("outlineColor", (.03, .08, .11, 1))
                    sh.uniform_float("outlineWidth", 1.4)
                batch.draw(sh)
    finally:
        gpu.state.program_point_size_set(False)
        gpu.state.depth_mask_set(mask)
        gpu.state.depth_test_set(depth)
        gpu.state.blend_set(blend)


def draw_live(context):
    if not _stroke or context.region.as_pointer() != _stroke[0] or not active_tool(context):
        return
    path = _stroke[1]
    from gpu_extras.presets import draw_circle_2d
    if _stroke[2]:
        draw_smooth_cursor(context, path[-1], modal=True)
        return
    stroke = _stroke[3]
    surface = stroke.base
    if stroke.cursor is not None and stroke.cursor != path[-1]:
        path = [*path, stroke.cursor]
    if not path:
        return
    # Endpoint lookup can allocate a node ID. Keep the stroke's draft unchanged.
    draft = _stroke[3].draft.copy()
    dividing = getattr(stroke, 'divide_from', ())
    if context.scene.retopo_patch_action == 'DIVIDE' or dividing:
        parent = selected_patch(draft)
        candidates = ([p for p in draft['patches'] if key_of(p['sides']) in dividing] if dividing else
                      [parent] if parent else draft['patches'])
        hits = [hit for p in candidates
                if (hit := boundary_hit(p,draft['lines'],surface,path[-1],context.scene.retopo_patch_snap))]
        snap = min(hits,key=lambda h:h[0])[3] if hits else None
        vi = -1
    else:
        node, snap, vi = endpoint(draft, surface, context.object.data, path[-1], None,
                                  context.scene.retopo_patch_snap, corners=stroke.corners)
        snap = stroke.corners.get(node, snap)
    if snap is None and stroke.snap_end:
        snap = surface.target_vertex(path[-1])
    if snap is not None:
        point = surface.screen(snap)
        if point is not None:
            draw_circle_2d(point, (1, .32, .18, 1) if vi >= 0 else (.15, 1, .84, 1), 8, segments=28)
    if len(path) < 2:
        return
    if context.scene.retopo_patch_mode == 'STRAIGHT':
        path = [path[0], path[-1]]
    sh = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
    sh.bind()
    sh.uniform_float('color', (1, .77, .17, 1))
    sh.uniform_float('lineWidth', 2)
    sh.uniform_float('viewportSize', gpu.state.viewport_get()[2:])
    batch_for_shader(sh, 'LINE_STRIP', {"pos": [(p.x, p.y, 0) for p in path]}).draw(sh)


def action_button(layout, action, text, icon='NONE', **kwargs):
    layout.operator("retopology.patch_edit", text=text, icon=icon, **kwargs).action = action


def draw_panel(layout, context):
    settings = context.scene
    draft = read_draft(context.object)
    col = layout.column(align=True)
    col.label(text="Click to select a guide; Ctrl X removes an interior knot")
    if settings.retopo_patch_action == 'DRAW':
        col.label(text="Ctrl-click to add a knot; Ctrl-drag an endpoint to weld")
        col.label(text="Drag between two sides inside a patch to divide it")
    elif settings.retopo_patch_action == 'DIVIDE':
        col.label(text="Draw from boundary to boundary inside one patch")
    col.prop(settings, 'retopo_patch_auto_divisions')
    col.prop(settings, 'retopo_patch_snap')
    col.prop(settings, 'retopo_patch_density')
    col.prop(settings, 'retopo_patch_smooth')
    row = col.row(align=True)
    row.prop(settings, 'retopology_radius')
    row.prop(settings, 'retopo_patch_brush_strength')
    col.prop(settings, 'retopology_relax_curvature', slider=True)
    col.prop(settings, 'retopo_patch_blend')
    col.prop(settings, 'retopo_patch_geometry')
    col.prop(settings, 'retopo_patch_allow_triangles')
    col.prop(settings, 'retopo_patch_conform')
    col.prop(settings, 'retopo_patch_show_lines')
    if settings.retopo_patch_mode == 'STRAIGHT':
        col.prop(settings, 'retopo_patch_conform_lines')
        if settings.retopo_patch_conform_lines:
            col.prop(settings, 'retopo_patch_screen_project')
    if settings.retopo_patch_loft:
        col.prop(settings, 'retopo_patch_auto_loft')
        if settings.retopo_patch_auto_loft:
            col.prop(settings, 'retopo_patch_match_loft')
            col.prop(settings, 'retopo_patch_from_first')
        else:
            col.prop(settings, 'retopo_patch_loft_divisions')
        col.prop(settings, 'retopo_patch_loft_geometry')
    layout.separator()
    row = layout.row(align=True)
    action_button(row, 'OPTIMIZE', "Optimize for Quads")
    action_button(row, 'GEOMETRY', "Add Geometry Line")
    p = selected_patch(draft)
    if p:
        row = layout.row(align=True)
        action_button(row, 'ENABLE', "Enable Patch" if not p['enabled'] else "Disable Patch")
        row = layout.row(align=True)
        prev = row.operator("retopology.patch_adjust", text="", icon='TRIA_LEFT')
        prev.step, prev.hover = -1, False
        row.label(text=solver.PATTERNS[p['pattern'] % len(solver.PATTERNS)])
        nxt = row.operator("retopology.patch_adjust", text="", icon='TRIA_RIGHT')
        nxt.step, nxt.hover = 1, False
    elif draft['line'] in draft['lines']:
        line = draft['lines'][draft['line']]
        row = layout.row(align=True)
        if not line.get('verts'):
            row.operator("retopology.patch_adjust", text="", icon='REMOVE').step = -1
        if line.get('verts'):
            row.label(text=f"Locked divisions: {line['divisions']}")
        else:
            row.prop(context.object, "retopo_patch_selected_divisions")
        if not line.get('verts'):
            row.operator("retopology.patch_adjust", text="", icon='ADD').step = 1
        row = layout.row(align=True)
        action_button(row, 'EXTEND', "Extend", depress=draft['extend'])
        action_button(row, 'CLOSE', "Close")
        action_button(row, 'CUT', "Cut")
        row = layout.row(align=True)
        action_button(row, 'WELD', "Weld")
        action_button(row, 'INTERSECT', "Intersect")
        action_button(row, 'SMOOTH', "Smooth")
        axes = {i for m in context.object.modifiers if m.type == 'MIRROR' and m.show_viewport
                for i, enabled in enumerate(m.use_axis) if enabled}
        row = layout.row(align=True)
        row.label(text="Project onto Mirror Plane")
        for axis in sorted(axes or {0}):
            op = row.operator("retopology.patch_edit", text="XYZ"[axis])
            op.action = 'SYMMETRY'
            op.symmetry_axis = "XYZ"[axis]
    row = layout.row(align=True)
    action_button(row, 'REMOVE', "Remove Selected")
    action_button(row, 'UNCONNECTED', "Clear Unconnected")
    action_button(layout, 'CLEAR', "Clear Draft")


class VIEW3D_PT_retopo_patch(Panel):
    bl_label = "Patch Settings"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'HEADER'

    def draw(self, context):
        draw_panel(self.layout, context)


def draw_settings(context, layout, tool):
    scene = context.scene
    layout.row(align=True).prop(scene, 'retopo_patch_action', expand=True)
    layout.prop(scene, 'retopo_patch_mode', text="")
    layout.prop(scene, 'retopo_patch_divisions')
    if scene.retopo_patch_action == 'DRAW':
        layout.prop(scene, 'retopo_patch_loft', text="Loft")
    layout.popover(panel='VIEW3D_PT_retopo_patch', text="", icon='PREFERENCES')
    layout.operator("retopology.patch_generate", text="Generate", icon='CHECKMARK')


def get_divisions(obj):
    draft = read_draft(obj)
    return draft['lines'].get(draft['line'], {}).get('divisions', 1)


def set_divisions(obj, value):
    draft = read_draft(obj)
    line = draft['lines'].get(draft['line'])
    if line and not line.get('verts'):
        line['divisions'] = value
        line['manual_count'] = True
        obj.retopo_patch_draft = json.dumps(draft, separators=(',', ':'))
        redraw(obj, bpy.context)


def redraw(self, context):
    _cache.clear()
    if context and context.screen:
        for area in context.screen.areas:
            if area.type == 'VIEW_3D':
                area.tag_redraw()


@persistent
def on_update(scene, depsgraph):
    if not (_cache or _boundaries):
        return
    for update in depsgraph.updates:
        if update.is_updated_geometry or update.is_updated_transform:
            key = update.id.original.session_uid
            if _boundaries.get('key', (None,))[0] == key:
                _boundaries.clear()
            # A target or mirror object can also move before the first overlay pass.
            _cache.pop('legacy_closure', None)
            if key in _cache.get('objects', ()) or key in _cache.get('meshes', ()):
                _cache.clear()


@persistent
def clear_cache(*args):
    global _stroke, _smooth_preview
    _smooth_preview = None
    _cache.clear()
    _boundaries.clear()
    _stroke = None


classes = (RETOPOLOGY_OT_patch_remove_knot, RETOPOLOGY_OT_patch_curve, RETOPOLOGY_OT_patch_smooth, RETOPOLOGY_OT_patch_draw, RETOPOLOGY_OT_patch_select, RETOPOLOGY_OT_patch_adjust,
           RETOPOLOGY_OT_patch_edit, RETOPOLOGY_OT_patch_generate, VIEW3D_PT_retopo_patch)


def get_patch_action(scene):
    # Old files store 1 for the former Edit Curves mode, 2 for Divide.
    return 2 if scene.get("retopo_patch_action", 0) == 2 else 0


def set_patch_action(scene, value):
    scene["retopo_patch_action"] = value


def register_props():
    scene = bpy.types.Scene
    bpy.types.Object.retopo_patch_draft = StringProperty(options={'HIDDEN'})
    bpy.types.Object.retopo_patch_selected_divisions = IntProperty(name="Selected Divisions", min=1, max=128,
                                                                   get=get_divisions, set=set_divisions)
    scene.retopo_patch_action = EnumProperty(name="Patch Action", items=(
        ('DRAW', "Draw Boundaries", "Draw patch boundaries", 0),
        ('DIVIDE', "Divide Patch", "Draw inside one patch from one boundary point to another", 2),
    ), default='DRAW', get=get_patch_action, set=set_patch_action, update=redraw)
    scene.retopo_patch_mode = EnumProperty(name="Line Mode", items=(
        ('FREEHAND', "Freehand", "Draw a curve along the surface"),
        ('STRAIGHT', "Straight Lines", "Project a straight segment between its endpoints")), update=redraw)
    scene.retopo_patch_loft = BoolProperty(name="Loft", default=False, update=redraw)
    scene.retopo_patch_auto_divisions = BoolProperty(name="Fit Divisions on Closure", default=True, update=redraw)
    scene.retopo_patch_divisions = IntProperty(name="Default Divisions", default=6, min=1, max=128)
    scene.retopo_patch_snap = IntProperty(name="Endpoint Radius", default=12, min=3, max=40, subtype='PIXEL')
    scene.retopo_patch_density = IntProperty(name="Line Sample Spacing", default=4, min=2, max=40, subtype='PIXEL')
    scene.retopo_patch_smooth = FloatProperty(name="Line Smoothing", default=.25, min=0, max=1, subtype='FACTOR')
    # Keep the stored radius readable when opening scenes saved before brush sizes were shared.
    scene.retopo_patch_brush_radius = IntProperty(default=25, min=4, max=250, options={'HIDDEN'})
    scene.retopo_patch_brush_strength = FloatProperty(name="Brush Smooth", default=.65, min=0, max=1, subtype='FACTOR')
    scene.retopo_patch_blend = FloatProperty(
        name="Border Blend",
        default=1,
        min=0,
        max=1,
        subtype='FACTOR',
        update=redraw)
    scene.retopo_patch_geometry = BoolProperty(name="Allow Geometry Lines", default=True)
    scene.retopo_patch_allow_triangles = BoolProperty(name="Allow Triangles", default=True, update=redraw)
    scene.retopo_patch_conform = BoolProperty(name="Conform Geometry", default=True, update=redraw)
    scene.retopo_patch_show_lines = BoolProperty(name="Always Show Lines", default=False, update=redraw)
    scene.retopo_patch_conform_lines = BoolProperty(name="Conform Straight Lines", default=True, update=redraw)
    scene.retopo_patch_screen_project = BoolProperty(name="Screen Project", default=True, update=redraw)
    scene.retopo_patch_auto_loft = BoolProperty(name="Auto Loft Divisions", default=True)
    scene.retopo_patch_from_first = BoolProperty(name="Use First Loft Spacing", default=False)
    scene.retopo_patch_match_loft = BoolProperty(name="Match Loft Sides", default=True)
    scene.retopo_patch_loft_divisions = IntProperty(name="Loft Divisions", default=4, min=1, max=128)
    scene.retopo_patch_loft_geometry = BoolProperty(name="Allow Loft Geometry Lines", default=True)
    bpy.app.handlers.depsgraph_update_post.append(on_update)
    for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        handlers.append(clear_cache)
    if not bpy.app.background:
        _live_handlers.append(SpaceView3D.draw_handler_add(_draw_live, (), 'WINDOW', 'POST_PIXEL'))


def draw_notices(context):
    if not active_tool(context) or not context.space_data.overlay.show_overlays or not context.object.retopo_patch_draft:
        return
    # The POST_VIEW pass caches the same locations it used for the patch and
    # guide markers. Reproject for each viewport, including during navigation.
    if not _cache.get('notices') or _cache['key'][0] != context.object.session_uid:
        return
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from bpy.app.translations import pgettext_iface as iface_
    region, view = context.region, context.region_data
    matrix = context.object.matrix_world
    scale = context.preferences.system.ui_scale
    pad = 8 * scale
    blf.size(0, 13 * scale)
    blf.enable(0, blf.SHADOW)
    blf.shadow(0, 5, 0, 0, 0, 1)
    blf.shadow_offset(0, 1, -1)
    placed = []
    try:
        for co, message, args in _cache['notices']:
            world = matrix @ co
            xy = location_3d_to_region_2d(region, view, world)
            if xy is None or not (0 <= xy.x < region.width and 0 <= xy.y < region.height):
                continue
            text = iface_(message)
            if args:
                text = text.format(*args)
            w, h = blf.dimensions(0, text)
            x = xy.x + pad
            if x + w + pad > region.width:
                x = max(pad, xy.x - pad - w)
            y = min(region.height-h-pad, max(pad, xy.y+pad))
            for left, right, bottom, top in sorted(placed, key=lambda box: box[2]):
                if x < right and x+w > left and y < top and y+h > bottom:
                    y = top+pad
            if y+h > region.height:
                continue
            placed.append((x-pad, x+w+pad, y-pad, y+h+pad))
            blf.position(0, x, y, 0)
            blf.color(0, 1, .85 if args else .57, .35, 1)
            blf.draw(0, text)
    finally:
        blf.disable(0, blf.SHADOW)


def _draw_live():
    draw_notices(bpy.context)
    draw_curve_handles(bpy.context)
    draw_live(bpy.context)


_live_handlers = []


def unregister_props():
    for handle in _live_handlers:
        SpaceView3D.draw_handler_remove(handle, 'WINDOW')
    _live_handlers.clear()
    bpy.app.handlers.depsgraph_update_post.remove(on_update)
    for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        handlers.remove(clear_cache)
    for key in (
        'action',
        'mode',
        'loft',
        'divisions',
        'auto_divisions',
        'snap',
        'density',
        'smooth',
        'blend',
        'geometry',
        'allow_triangles',
        'conform',
        'brush_radius',
        'brush_strength',
        'show_lines',
        'conform_lines',
        'screen_project',
        'auto_loft',
        'from_first',
        'match_loft',
        'loft_divisions',
            'loft_geometry'):
        delattr(bpy.types.Scene, 'retopo_patch_' + key)
    del bpy.types.Object.retopo_patch_selected_divisions
    del bpy.types.Object.retopo_patch_draft
    clear_cache()
