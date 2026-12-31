# SPDX-License-Identifier: GPL-2.0-or-later
"""Find bounded Patch regions from endpoint-connected surface curves.

Lines are distinct graph edges: two different curves between the same two
nodes can legitimately bound a lens. Crossings without a node do not weld.
"""
from collections import Counter
from math import atan2
from mathutils import Vector
import numpy as np


def patch_key(sides):
    return tuple(sorted(edge for edge, _reverse in sides))


def _bridges(graph):
    """Tarjan bridge search with explicit frames for large stroke networks."""
    entered = {}
    low = {}
    bridges = set()
    for root in graph:
        if root in entered:
            continue
        entered[root] = low[root] = len(entered)
        stack = [(root, None, None, iter(graph[root]))]
        while stack:
            v, parent, via, items = stack[-1]
            try:
                e, other = next(items)
            except StopIteration:
                stack.pop()
                if parent is not None:
                    low[parent] = min(low[parent], low[v])
                    if low[v] > entered[parent]:
                        bridges.add(via)
                continue
            if e == via:
                continue
            if other in entered:
                low[v] = min(low[v], entered[other])
            else:
                entered[other] = low[other] = len(entered)
                stack.append((other, v, e, iter(graph[other])))
    return bridges


def _plane(points):
    data = np.asarray(points, dtype=float)
    if len(data) < 3:
        return None
    _, scale, axes = np.linalg.svd(data - data.mean(axis=0), full_matrices=False)
    if len(scale) < 2 or scale[1] <= scale[0] * 1e-8:
        return None
    return Vector(axes[-1])


def _valid_outline(points, normal):
    """Check orientation and reject self intersections of the candidate outline."""
    x = normal.orthogonal().normalized()
    y = normal.cross(x).normalized()
    origin = points[0]
    flat = [((p - origin).dot(x), (p - origin).dot(y)) for p in points]
    span = max(max(p[k] for p in flat) - min(p[k] for p in flat) for k in (0, 1))
    eps = max(1e-30, span * span * 1e-10)
    area = sum(a[0] * b[1] - a[1] * b[0] for a, b in zip(flat, flat[1:] + flat[:1]))
    if area <= eps:
        return False

    def side(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    segments = []
    for i, (a, b) in enumerate(zip(flat, flat[1:] + flat[:1])):
        segments.append((min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1]), i, a, b))
    segments.sort()
    active = []
    for lo, hi, bottom, top, i, a, b in segments:
        active = [s for s in active if s[1] >= lo]
        for _, _, y0, y1, j, c, d in active:
            if y1 < bottom or top < y0 or abs(i - j) in (1, len(flat) - 1):
                continue
            s1, s2, s3, s4 = side(a, b, c), side(a, b, d), side(c, d, a), side(c, d, b)
            if (max(s1, s2) >= -eps and min(s1, s2) <= eps and
                    max(s3, s4) >= -eps and min(s3, s4) <= eps):
                return False
        active.append((lo, hi, bottom, top, i, a, b))
    return True


def discover(lines, project_2d=None, *, normal=None):
    """Return circuits of two to six sides. Each side is (line ID, reverse)."""
    graph = {}
    curves = {}
    for edge, line in lines.items():
        a, b = line["nodes"]
        points = []
        for co in line["points"]:
            p = Vector(co)
            if not points or (p - points[-1]).length_squared > 1e-24:
                points.append(p)
        if a == b or len(points) < 2:
            continue
        curves[edge] = points
        graph.setdefault(a, []).append((edge, b))
        graph.setdefault(b, []).append((edge, a))

    ignored = _bridges(graph)
    visited = set()
    result = []
    for start in graph:
        if start in visited:
            continue
        todo = [start]
        vertices = []
        edges = set()
        visited.add(start)
        while todo:
            v = todo.pop()
            vertices.append(v)
            for e, w in graph[v]:
                if e in ignored:
                    continue
                edges.add(e)
                if w not in visited:
                    visited.add(w)
                    todo.append(w)
        if len(edges) < 2:
            continue
        fallback = _plane([p for e in edges for p in curves[e]])
        order = {}
        normals = {}
        for v in vertices:
            fan = []
            for e, _w in graph[v]:
                if e not in edges:
                    continue
                rev = lines[e]["nodes"][1] == v
                pts = curves[e]
                pos, inner = (pts[-1], pts[-2]) if rev else (pts[0], pts[1])
                fan.append(((e, rev), pos, inner))
            if not fan:
                continue
            pos = fan[0][1]
            n = normal(pos) if normal else None
            if n is None or not n.length_squared:
                n = fallback
            if n is not None:
                n = n.normalized()
                u = n.orthogonal().normalized()
                w = n.cross(u)
                normals[v] = n

                def angle(item):
                    d = item[2] - item[1]
                    return atan2(d.dot(w), d.dot(u))
            elif project_2d:
                def angle(item):
                    p, q = project_2d(item[1]), project_2d(item[2])
                    return atan2(q.y - p.y, q.x - p.x) if p is not None and q is not None else 0.0
            else:
                break
            order[v] = [item[0] for item in sorted(fan, key=lambda item: (angle(item), item[0]))]
        if len(order) != len(vertices):
            continue
        # Choosing the clockwise predecessor of the arriving twin follows the
        # face immediately to the left, excluding unions of adjacent patches.
        following = {}
        for fan in order.values():
            for i, (edge, rev) in enumerate(fan):
                following[(edge, not rev)] = fan[i - 1]
        seen = set()
        for first in following:
            if first in seen:
                continue
            cycle = []
            current = first
            while current not in seen:
                seen.add(current)
                cycle.append(current)
                current = following[current]
            if current != first or not 2 <= len(cycle) <= 6:
                continue
            nodes = [lines[e]["nodes"][int(rev)] for e, rev in cycle]
            if len(set(nodes)) != len(nodes) or len({e for e, _ in cycle}) != len(cycle):
                continue
            outline = []
            for e, rev in cycle:
                pts = curves[e]
                outline.extend(pts[:0:-1] if rev else pts[:-1])
            n = sum((normals[v] for v in nodes if v in normals), Vector())
            if not n.length_squared:
                n = fallback
            if n is not None and len(outline) >= 3 and _valid_outline(outline, n.normalized()):
                result.append(cycle)
    return sorted(result, key=patch_key)


def _sampled_lines(lines):
    from retopology_geometry import sample
    sampled = {}
    for k, line in lines.items():
        pts = [Vector(co) for co in line['points']]
        if not line.get('verts') and len(pts) > 2 and line.get('divisions'):
            if sum((b-a).length for a,b in zip(pts,pts[1:])) > 1e-8:
                pts = sample(pts, line['divisions']+1)
        sampled[k] = dict(line, points=pts)
    return sampled


def refine_regions(lines, patches, project_2d=None, *, normal=None):
    """Recover subdivisions when local curve tangents classified the outer circuit as a face.

    Only consider unclaimed guides connecting distinct nodes of a recognized
    region. Accept a replacement only if its perimeter is *exactly* the old
    circuit and its internal sides are shared in opposite directions.
    """
    used = {k for patch in patches for k, rev in patch['sides']}
    unused = set(lines) - used
    if not unused or not patches:
        return patches
    adjacency = {}
    for key in unused:
        for node in lines[key]['nodes']:
            adjacency.setdefault(node, []).append(key)

    result = []
    for patch in patches:
        border = set(patch_key(patch['sides']))
        nodes = {n for k in border for n in lines[k]['nodes']}
        seen = set()
        chords = set()
        for node in nodes.intersection(adjacency):
            for start in adjacency[node]:
                if start in seen:
                    continue
                stack = [start]
                component = set()
                ends = set()
                while stack:
                    k = stack.pop()
                    if k in component:
                        continue
                    component.add(k)
                    for n in lines[k]['nodes']:
                        if n in nodes:
                            ends.add(n)
                        else:
                            stack.extend(other for other in adjacency[n] if other not in component)
                seen.update(component)
                if len(ends) >= 2:
                    chords.update(component)
        if not chords:
            result.append(patch)
            continue

        # Use the actual subdivision spacing instead of a single tiny segment
        # of a fitted curve at a sharp turn. Keep every bound mesh vertex.
        sampled = _sampled_lines({k:lines[k] for k in sorted(border | chords)})
        children = []
        for field in ((normal, None) if normal is not None else (None,)):
            cycles = discover(sampled, project_2d, normal=field)
            inner = [cycle for cycle in cycles if any(k in chords for k,_ in cycle)]
            uses = {}
            for cycle in inner:
                for k,reverse in cycle:
                    uses.setdefault(k,[]).append(reverse)
            if (len(inner) >= 2 and all(len(uses.get(k,())) == 1 for k in border)
                    and all(len(sides)==2 and sides[0]!=sides[1] for k,sides in uses.items() if k not in border)):
                children = inner
                break
        if children:
            result.extend(dict(patch, sides=child) for child in children)
        else:
            result.append(patch)
    return result


def resolve_regions(lines, patches, project_2d=None, *, normal=None):
    """Also recover missing neighbors; preserve previously recognized regions and their settings."""
    result = list(refine_regions(lines, patches, project_2d, normal=normal))
    uses = {}
    known = {}

    def register(patch):
        cycle = patch['sides']
        key = patch_key(cycle)
        known[key] = dict(cycle)
        for k, rev in cycle:
            uses.setdefault(k, []).append((key, rev))

    for patch in result:
        register(patch)
    unused = set(lines) - uses.keys()
    if not unused:
        return result
    graph = {}
    for k, line in lines.items():
        a,b = line['nodes']
        graph.setdefault(a, []).append((k,b))
        graph.setdefault(b, []).append((k,a))
    bridges = _bridges(graph)
    unclaimed = unused - bridges
    if not unclaimed:
        return result  # A dangling stroke cannot complete a region.

    # Along a clipped seam several guides can start in the same direction.
    # This can leave an entire component without a recognized face to grow
    # from. Never seed a second perimeter in an already recognized component.
    stack = list({n for k in uses for n in lines[k]['nodes']})
    while stack:
        for k, other in graph[stack.pop()]:
            if k in unclaimed:
                unclaimed.remove(k)
                stack.append(other)

    sampled = _sampled_lines(lines)
    for field in ((normal, None) if normal is not None else (None,)):
        cycles = {patch_key(c): c for c in discover(sampled, project_2d, normal=field)}
        if unclaimed and field is normal:
            # Use division spacing for the ordering at junctions, but require
            # an intact original outline for the first face. A coarse sampling
            # alone can hide a crossing. The usual shared-edge checks below
            # then recover its neighbors, including the clipped divider.
            counts = Counter(k for key in cycles for k in key)
            for key, cycle in cycles.items():
                if not unclaimed.issuperset(key) or any(k in uses for k in key):
                    continue
                if not any(counts[k] == 2 for k in key):
                    continue
                if not discover({k: lines[k] for k in key}, project_2d, normal=field):
                    continue
                result.append(dict(sides=cycle, pattern=0, enabled=True))
                register(result[-1])
        # Expand from a known adjacent face in this chart. This prevents an
        # outer perimeter in a different projection from becoming a duplicate face.
        pending = list(cycles.keys() - known.keys())
        while pending:
            added = []
            for key in sorted(pending):
                cycle = cycles[key]
                shared = [(k,rev) for k,rev in cycle if k in uses]
                if not shared or len(shared)==len(cycle) or any(len(uses[k])!=1 for k,_ in shared):
                    continue
                flips = {rev == uses[k][0][1] for k,rev in shared}
                if len(flips)!=1:
                    continue
                if not any(uses[k][0][0] in cycles and dict(cycles[uses[k][0][0]])[k] != rev
                           for k,rev in shared):
                    continue
                if flips.pop():
                    cycle = [(k,not rev) for k,rev in reversed(cycle)]
                result.append(dict(sides=cycle,pattern=0,enabled=True))
                register(result[-1])
                added.append(key)
            if not added:
                break
            pending = [key for key in pending if key not in added]
    return result
