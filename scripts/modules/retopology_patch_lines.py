# SPDX-License-Identifier: GPL-2.0-or-later
"""Patch draft line edits. Geometry-line subdivisions always coincide with mesh vertices."""
from math import ceil, floor
from mathutils import Vector, geometry


def _allocate(draft, counter):
    draft[counter] += 1
    return str(draft[counter])


def _part(nodes, points, divisions, anchors, verts=None):
    line = dict(nodes=list(nodes), points=[tuple(p) for p in points], divisions=max(1, divisions))
    if verts is not None:
        line.update(verts=list(verts), divisions=len(verts) - 1)
    bound = {n: anchors[n] for n in nodes if n in anchors}
    if bound:
        line['anchors'] = bound
    return line


def _cut_at(line, u):
    points = [Vector(p) for p in line['points']]
    pos = max(0., min(1., u)) * (len(points) - 1)
    if line.get('verts') is not None:
        pos = round(pos)
    if pos <= 1e-6 or pos >= len(points) - 1 - 1e-6:
        raise ValueError("Choose a point inside the line to cut")
    idx = int(pos)
    return pos, points[idx].lerp(points[idx + 1], pos - idx)


def _split(draft, key, pos, co, node):
    line = draft['lines'][key]
    a, b = line['nodes']
    pts = line['points']
    left = list(pts[:ceil(pos)]) + [co]
    right = [co] + list(pts[floor(pos) + 1:])
    lengths = [sum((Vector(y) - Vector(x)).length for x, y in zip(p, p[1:])) for p in (left, right)]
    total = max(2, line['divisions'])
    count = max(1, min(total - 1, round(total * lengths[0] / max(sum(lengths), 1e-20))))
    anchors = dict(line.get('anchors', {}))
    vi = line.get('verts')
    if vi is not None:
        anchors.update({a: vi[0], node: vi[int(pos)], b: vi[-1]})
    new_key = _allocate(draft, 'next_line')
    draft['lines'][key] = _part((a, node), left, count, anchors, vi[:int(pos) + 1] if vi is not None else None)
    draft['lines'][new_key] = _part((node, b), right, total - count, anchors, vi[int(pos):] if vi is not None else None)
    for part in (draft['lines'][key], draft['lines'][new_key]):
        if line.get('manual_count'):
            part['manual_count'] = True
        if 'division_nodes' in line:
            part['division_nodes'] = [n for n in line['division_nodes'] if n in part['nodes']]
    return new_key


def split_line(draft, key, u, node=None):
    pos, co = _cut_at(draft['lines'][key], u)
    if node in draft['lines'][key]['nodes']:
        raise ValueError("This cut would collapse a patch side")
    node = _allocate(draft, 'next_node') if node is None else node
    _split(draft, key, pos, co, node)
    return node


def join_lines(draft, first, second):
    if first == second:
        raise ValueError("Select two different lines")
    left, right = (draft['lines'][key] for key in (first, second))
    shared = set(left['nodes']) & set(right['nodes'])
    if len(shared) != 1:
        raise ValueError("The lines must share exactly one endpoint")
    middle = shared.pop()
    if sum(line['nodes'].count(middle) for line in draft['lines'].values()) != 2:
        raise ValueError("Other sides still meet at this corner")
    left_bound, right_bound = left.get('verts'), right.get('verts')
    if (left_bound is None) != (right_bound is None):
        raise ValueError("Keep mesh-bound and freehand sides separate")
    l = -1 if left['nodes'][0] == middle else 1
    r = 1 if right['nodes'][0] == middle else -1
    anchors = {**left.get('anchors', {}), **right.get('anchors', {})}
    if left_bound is None and middle in anchors:
        raise ValueError("This corner anchors the draft to a mesh vertex")
    vs = None
    if left_bound is not None:
        if left_bound[::l][-1] != right_bound[::r][0]:
            raise ValueError("Both geometry lines must meet at the same mesh vertex")
        vs = list(left_bound[::l]) + list(right_bound[::r][1:])
        if len(set(vs)) != len(vs):
            raise ValueError("Welding these geometry lines would retrace a mesh edge")
    nodes = (left['nodes'][::l][0], right['nodes'][::r][-1])
    points = list(left['points'][::l]) + list(right['points'][::r][1:])
    draft['lines'][first] = _part(nodes, points, left['divisions'] + right['divisions'], anchors, vs)
    if left.get('manual_count') or right.get('manual_count'):
        draft['lines'][first]['manual_count'] = True
    del draft['lines'][second]
    return first


def close_line(draft, key, surface):
    line = draft['lines'][key]
    a, b = line['nodes']
    points = [Vector(p) for p in line['points']]
    if a == b or (points[-1] - points[0]).length_squared <= 1e-16:
        raise ValueError("This line is already closed")
    if any(frozenset(other['nodes']) == {a, b} for k, other in draft['lines'].items() if k != key):
        raise ValueError("These endpoints are already connected")
    total = sum((q - p).length for p, q in zip(points, points[1:]))
    ratio = (points[-1] - points[0]).length / max(total, 1e-12)
    samples = max(2, min(256, ceil(ratio * max(8, len(points) - 1))))
    curve = [points[-1]] + [surface.project(points[-1].lerp(points[0], i / samples))
                            for i in range(1, samples)] + [points[0]]
    draft['lines'][_allocate(draft, 'next_line')] = _part((b, a), curve, max(1, round(line['divisions'] * ratio)),
                                                          line.get('anchors', {}))


def intersect_lines(draft, first, second, surface):
    if first == second:
        raise ValueError("Select two different intersecting lines")
    l1, l2 = (draft['lines'][key] for key in (first, second))
    paths = [[Vector(p) for p in line['points']] for line in (l1, l2)]
    screens = [[surface.screen(p) for p in path] for path in paths]
    candidates = []
    for i, (a, b) in enumerate(zip(screens[0], screens[0][1:])):
        if a is None or b is None or (b - a).length_squared < 1e-12:
            continue
        for j, (c, d) in enumerate(zip(screens[1], screens[1][1:])):
            if c is None or d is None or (d - c).length_squared < 1e-12:
                continue
            xy = geometry.intersect_line_line_2d(a, b, c, d)
            if xy is None:
                continue
            u = (i + min(1, max(0, (xy - a).dot(b - a) / (b - a).length_squared))) / (len(paths[0]) - 1)
            v = (j + min(1, max(0, (xy - c).dot(d - c) / (d - c).length_squared))) / (len(paths[1]) - 1)
            try:
                p, x = _cut_at(l1, u)
                q, y = _cut_at(l2, v)
            except ValueError:
                continue
            if not all(surface.visible(surface.project(co)) for co in (x, y)):
                continue
            bindings = [line['verts'][int(t)] for line, t in ((l1, p), (l2, q)) if 'verts' in line]
            if len(set(bindings)) > 1:
                continue
            if bindings:
                co = x if 'verts' in l1 else y
                px = surface.screen(co)
                if px is None or (px - xy).length > 6:
                    continue
            else:
                co = surface.hit(xy)
                if co is None:
                    continue
            candidates.append((abs(u - draft.get('position', .5)), p, q, co))
    if not candidates:
        raise ValueError("Choose two crossing lines on the same visible surface")
    _, p, q, co = min(candidates, key=lambda c: c[0])
    node = _allocate(draft, 'next_node')
    _split(draft, first, p, co, node)
    _split(draft, second, q, co, node)
    return node


def replace_split_side(draft, key, new_key):
    for patch in draft['patches']:
        expanded = []
        for side, rev in patch['sides']:
            parts = (new_key,key) if rev else (key,new_key)
            expanded.extend((part,rev) for part in (parts if side == key else (side,)))
        patch['sides'] = expanded


def divide_patch(draft, parent, endpoints, points, divisions):
    """Split shared sides globally and replace the parent by two loops sharing one guide.

    The caller edits a private draft and only publishes it after validation.
    Endpoints give the original side key and normalized sample index.
    """
    lines = draft['lines']
    nodes = [None, None]
    junctions = []
    for key in dict.fromkeys(k for k, u in endpoints):
        line = lines[key]
        length = len(line['points']) - 1
        # Cut from the end so the original sample indices before each cut survive.
        limit = float(length)
        for pos, slot in sorted(((u*length, j) for j, (k, u) in enumerate(endpoints) if k == key), reverse=True):
            if abs(pos) < 1e-6 or abs(pos-limit) < 1e-6:
                nodes[slot] = lines[key]['nodes'][0 if pos < 1e-6 else 1]
                continue
            idx = int(pos)
            pts = lines[key]['points']
            # A previous fractional cut shortened the remaining last segment.
            fraction = (pos-idx)/min(1., limit-idx)
            co = Vector(pts[idx]).lerp(Vector(pts[idx+1]), fraction)
            node = _allocate(draft, 'next_node')
            junctions.append(node)
            new_key = _split(draft, key, idx+fraction, co, node)
            replace_split_side(draft, key, new_key)
            limit = pos
            nodes[slot] = node
    if nodes[0] == nodes[1]:
        raise ValueError("Choose two distinct boundary points")
    sides = parent['sides']
    starts = [lines[k]['nodes'][int(rev)] for k, rev in sides]
    a, b = (starts.index(n) for n in nodes)
    ordered = sides[a:]+sides[:a]
    middle = (b-a) % len(sides)
    divider = _allocate(draft, 'next_line')
    lines[divider] = _part(nodes, points, divisions, {})
    lines[divider]['division_nodes'] = junctions
    children = [ordered[:middle]+[(divider, True)], ordered[middle:]+[(divider, False)]]
    draft['patches'].remove(parent)
    draft['patches'].extend(dict(parent, sides=child) for child in children)
    if any(len(p['sides']) > 6 for p in draft['patches']):
        raise ValueError("This division would create a patch with more than six sides")
    draft.update(line=divider, previous=None, patch=None, position=.5, extend=False)
    return divider


def remove_line(draft, key):
    """Rejoin boundary segments that were split solely to attach this divider."""
    lines = draft['lines']
    removed = lines.pop(key)
    for node in removed.get('division_nodes', ()):
        around = [k for k, line in lines.items() if node in line['nodes']]
        if len(around) != 2:
            continue
        a, b = around
        inherited = {n for k in around for n in lines[k].get('division_nodes', ()) if n != node}
        try:
            join_lines(draft, a, b)
        except ValueError:
            continue  # Keep independently edited or newly bound segments intact.
        if inherited:
            lines[a]['division_nodes'] = sorted(inherited)
        for patch in draft['patches']:
            if key not in dict(patch['sides']) and a in dict(patch['sides']):
                patch['sides'] = [(line, rev) for line, rev in patch['sides'] if line != b]
        if draft.get('line') == b:
            draft['line'] = a
        if draft.get('previous') == b:
            draft['previous'] = a
