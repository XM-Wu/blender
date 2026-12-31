# SPDX-License-Identifier: GPL-2.0-or-later
"""Fill oriented 2–6-sided surface patches, sharing line samples between their neighbors."""
from collections import defaultdict
from dataclasses import dataclass, field

import bmesh
import numpy as np
from mathutils import Vector
from mathutils.geometry import intersect_line_line_2d
from retopology_geometry import sample


@dataclass
class Result:
    coords: list = field(default_factory=list)
    faces: list = field(default_factory=list)
    bindings: dict = field(default_factory=dict)
    lines: dict = field(default_factory=dict)
    face_patches: list = field(default_factory=list)
    skipped: dict = field(default_factory=dict)
    bound_edges: set = field(default_factory=set)

    def vertex(self, co):
        i = len(self.coords)
        self.coords.append(Vector(co))
        return i


def _count(line):
    ids = line.get("verts")
    if ids is not None and len(ids):
        return len(ids) - 1
    return int(line["divisions"])


def optimize_divisions(lines, patches, *, protected=()):
    """Solve the coupled boundary parity constraints over GF(2), preserving geometry lines."""
    active = [p for p in patches if p.get("enabled", True)]
    usage = defaultdict(int)
    odd_usage = defaultdict(int)
    rows = []
    for patch in active:
        keys = [k for k, _ in patch["sides"]]
        parity = sum(_count(lines[k]) for k in keys) % 2
        free = [k for k in keys if k not in protected and not lines[k].get("verts")]
        for k in free:
            usage[k] += 1
            odd_usage[k] += parity
        rows.append((free, parity))
    # First try a shared line that fixes two odd patches, then an exterior line.
    keys = sorted(usage, key=lambda k: (-odd_usage[k], usage[k], -_count(lines[k])))
    bits = {k: 1 << i for i, k in enumerate(keys)}
    pivots = {}
    for free, parity in rows:
        row = 0
        for k in free:
            row ^= bits[k]
        while row:
            pivot = row & -row
            if pivot not in pivots:
                pivots[pivot] = row, parity
                break
            known, right = pivots[pivot]
            row ^= known
            parity ^= right
        else:
            if parity:
                raise ValueError("The fixed mesh boundaries cannot all be filled with quads")
    changed = 0
    for pivot in sorted(pivots, reverse=True):
        row, right = pivots[pivot]
        if ((row & changed).bit_count() % 2) != right:
            changed |= pivot
    return {k: _count(lines[k]) + 1 for k in keys if changed & bits[k]}


def _register_lines(result, lines, project):
    nodes = {}
    existing = {}

    def bind(i, vi):
        if vi is None or vi < 0:
            return
        if i in result.bindings and result.bindings[i] != vi:
            raise ValueError("A patch corner is attached to two different mesh vertices")
        if vi in existing and existing[vi] != i:
            raise ValueError("The same mesh vertex has conflicting patch corners")
        existing[vi] = i
        result.bindings[i] = vi

    # Bound lines first: independently drawn lines meeting their endpoints
    # adopt the exact mesh coordinates as well as the topological identity.
    for key in sorted(lines, key=lambda k: not bool(lines[k].get("verts"))):
        line = lines[key]
        ends = line["nodes"]
        count = _count(line)
        points = [Vector(p) for p in line["points"]]
        refs = line.get("verts") or []
        if len(ends) != 2 or len(points) < 2 or count < 1:
            raise ValueError("A patch line needs two endpoints and at least one division")
        if refs:
            if len(refs) != len(points) or len(set(refs)) != len(refs) or min(refs) < 0:
                raise ValueError("A geometry line must follow a simple mesh edge path")
        elif not (line.get("samples") and len(points) == count + 1):
            points = sample(points, count + 1)
        sampled = []
        for j, p in enumerate(points):
            endpoint = 0 if j == 0 else 1 if j == count else None
            vi = refs[j] if refs else (line.get("end_verts", (None, None))[endpoint] if endpoint is not None else None)
            node = ends[endpoint] if endpoint is not None else None
            i = nodes.get(node) if node is not None else None
            if i is None:
                i = existing.get(vi)
            if i is None:
                i = result.vertex(project(p) if project and not refs and (vi is None or vi < 0) else p)
            if node is not None:
                nodes[node] = i
            if vi is not None and vi >= 0:
                if i in result.bindings and (result.coords[i] - p).length_squared > 1e-12:
                    raise ValueError("Inconsistent coordinates for a referenced mesh vertex")
                result.coords[i] = p.copy()
            bind(i, vi)
            sampled.append(i)
        if refs:
            result.bound_edges.update(tuple(sorted(edge)) for edge in zip(sampled, sampled[1:]))
        result.lines[key] = sampled


def _area(coords):
    origin = coords[0]
    return sum(((a - origin).cross(b - origin) for a, b in zip(coords, coords[1:] + coords[:1])), Vector())


def _grid(out, sides):
    """Transfinite interpolation of four discretized polylines, preserving every boundary vertex."""
    bottom, right, top, left = sides
    top, left = top[::-1], left[::-1]
    w, h = len(bottom) - 1, len(right) - 1
    if not (w and h and len(top) == w + 1 and len(left) == h + 1):
        raise ValueError("Invalid rectangular patch subdivision")
    p = out.coords
    rows = [bottom]
    for j in range(1, h):
        t = j / h
        row = [left[j]]
        for i in range(1, w):
            s = i / w
            bilinear = p[bottom[0]].lerp(p[bottom[-1]], s).lerp(p[top[0]].lerp(p[top[-1]], s), t)
            row.append(out.vertex(p[bottom[i]].lerp(p[top[i]], t) + p[left[j]].lerp(p[right[j]], s) - bilinear))
        row.append(right[j])
        rows.append(row)
    rows.append(top)
    return [(a[i], a[i + 1], b[i + 1], b[i]) for a, b in zip(rows, rows[1:]) for i in range(w)]


def _reduction_sides(sides):
    """Orient the larger reduction from dense to sparse without changing winding."""
    if len(sides) == 4:
        for i in range(4):
            dense, right, sparse, left = sides[i:] + sides[:i]
            a, b, c, d = (len(side) - 1 for side in (dense, right, sparse, left))
            if a > c and b == d and b >= 3 and a >= 3:
                return dense, right, sparse, left
            # After one row at the narrow end and c columns from the sides,
            # the three remaining lengths must satisfy the triangle inequality.
            if min(b, c, d) >= 2 and b != d and (a + b + c + d) % 2 and abs(b - d) < a - c < b + d - 2:
                return dense, right, sparse, left
    return None


def _reduction_rows(p, left, right, dense, sparse):
    """Plan strips from the sparse end. Each inner vertex can receive one diamond."""
    h = len(left) - 1
    widths = [sparse]
    while widths[-1] < dense:
        width = widths[-1]
        remaining = dense - width
        # An odd difference needs a single triangle. Consume it in this
        # strip so every subsequent change of density is even.
        capacity = 2 * (width - 1) - remaining % 2
        widths.append(width + min(remaining, capacity))
    stages = len(widths) - 1
    if stages > h - 1:
        return None

    # For each change minimize the difference from the number of square
    # cells that fit across. Keep a regular row between changes when possible.
    ideal = {}
    for j in range(1, h):
        step = sum((p[rail[j + 1]] - p[rail[j - 1]]).length for rail in (left, right)) * .25
        if step:
            ideal[j] = (p[right[j]] - p[left[j]]).length / step
    gap = 2 if h >= 2 * stages + 1 else 1
    last = max(stages, h - 2)
    changes = {}
    for i, (lo, hi) in enumerate(zip(widths, widths[1:])):
        first = 1 + (stages - i - 1) * gap
        middle = (lo + hi) / 2
        cost = 0.0
        choices = []
        for j in range(first, last + 1):
            cost += middle - ideal.get(j, middle)
            offset = (2 * j + 1 - h) / h
            choices.append((cost + .25 * offset**2, j))
        split = min(choices)[1]
        changes[split] = lo
        last = split - gap
    return changes


def _reduction_grid(out, dense, right, sparse, left):
    """Join regular rows, distributing excess columns between interior junctions."""
    p = out.coords
    sparse, left = sparse[::-1], left[::-1]
    w, h = len(dense) - 1, len(left) - 1
    end = len(sparse) - 1
    if end == 1:
        # A single segment has no interior vertex to receive a diamond.
        cap = min(h - 1, (w - 1) // 2)
        changes = {}
    else:
        cap = 0
        changes = _reduction_rows(p, left, right, w, end)
        if changes is None:
            # Too few rows to stagger all the junctions. Divide along a
            # shared column, assigning an even reduction to the first part
            # so an odd perimeter still needs just one triangle overall.
            b = end // 2
            a = b + 2 * round((w - end) * b / (2 * end))
            rail = [dense[a]] + [out.vertex(p[dense[a]].lerp(p[sparse[b]], j / h))
                                 for j in range(1, h)] + [sparse[b]]
            return (_reduction_grid(out, dense[:a + 1], rail, sparse[:b + 1][::-1], left[::-1]) +
                    _reduction_grid(out, dense[a:], right, sparse[b:][::-1], rail[::-1]))

    def cross_section(side, u):
        t = u * (len(side) - 1)
        i = int(t)
        return p[side[i]].lerp(p[side[i + 1]], t - i)

    # Interpolate all four original borders as in _grid, evaluating the
    # opposite side at the same fraction even when its sample count differs.
    rows = [dense]
    count = w
    last_row = h - cap if cap else h - 1
    for j in range(1, last_row + 1):
        count = changes.get(j - 1, count)
        t = j / h
        row = [left[j]]
        for i in range(1, count):
            u = i / count
            bilinear = p[dense[0]].lerp(p[dense[-1]], u).lerp(p[sparse[0]].lerp(p[sparse[-1]], u), t)
            across = cross_section(dense, u).lerp(cross_section(sparse, u), t)
            row.append(out.vertex(across + p[left[j]].lerp(p[right[j]], u) - bilinear))
        row.append(right[j])
        rows.append(row)
    if not cap:
        rows.append(sparse)

    faces = []
    for j, (a, b) in enumerate(zip(rows, rows[1:])):
        delta = len(a) - len(b)
        n = len(b) - 1
        drops = [2] * (delta // 2) + [1] * (delta % 2)
        # Map each contraction to a distinct interior sample on the next
        # row. The intervening ordinary quads keep the diamonds disjoint.
        turns = {round((i + 1) * n / (len(drops) + 1)): size for i, size in enumerate(drops)}
        k = 0
        for i in range(n):
            if i in turns:
                size = turns[i]
                faces.append((*a[k:k + size + 1], b[i]))
                if size == 2:
                    center = p[a[k + 1]]
                    for v in (a[k], a[k + 2]):
                        p[v] = p[v].lerp(center, .125)
                    prev = cross_section(rows[j - 1], (k + 1) / (len(a) - 1))
                    p[a[k + 1]] = center.lerp(prev, .4)
                k += size
            faces.append((a[k], a[k + 1], b[i + 1], b[i]))
            k += 1
    if cap:
        faces.extend(_single_edge_cap(out, rows[-1], right[-cap - 1:], sparse, left[-cap - 1:]))
    return faces


def _single_edge_cap(out, row, right, sparse, left):
    """End a strip in one column, with a three-sided patch on each flank."""
    k = (len(row) - 2) // 2
    # Each flank needs the strict triangle inequality. Choose the shortest
    # inner rails giving the left flank an even perimeter.
    steps = k - (len(left) - 1) + 2

    def rail(a, b):
        p = out.coords
        return [a] + [out.vertex(p[a].lerp(p[b], j / steps)) for j in range(1, steps)] + [b]

    u = rail(row[k], sparse[0])
    v = rail(row[k + 1], sparse[1])
    faces = _grid(out, ([row[k], row[k + 1]], v, sparse[::-1], u[::-1]))
    for sides in ((row[:k + 1], u, left[::-1]), (row[k + 1:], right, v[::-1])):
        counts = [len(side) - 1 for side in sides]
        if sum(counts) == 4:
            faces.append(tuple(v for side in sides for v in side[:-1]))
        elif sum(counts) % 2:
            faces.extend(_odd_reduction(out, sides))
        else:
            faces.extend(_sectors(out, sides, _sector_counts(counts)))
    return faces


def _odd_reduction(out, sides):
    """Surround one interior triangle with quad strips."""
    sides = [side[:] for side in sides]
    faces = []

    def peel(i):
        # A row parallel to this side consumes one interval on each neighbor.
        side, prev, nxt = sides[i], sides[i - 1], sides[(i + 1) % len(sides)]
        a, b = prev[-2], nxt[1]
        n = len(side) - 1
        row = [a] + [out.vertex(out.coords[a].lerp(out.coords[b], j / n)) for j in range(1, n)] + [b]
        faces.extend((side[j], side[j + 1], row[j + 1], row[j]) for j in range(n))
        sides[i] = row
        prev.pop()
        nxt.pop(0)

    # Keep the junction one row inside the sparse end. Meet near its
    # midpoint, assigning the spare column to the longer flank.
    if len(sides) == 4:
        width = len(sides[2]) - 1
        peel(2)
        longer = 1 if len(sides[1]) > len(sides[3]) else 3
        for j in range(width):
            peel(longer if j < (width + 1) // 2 else 4 - longer)
        sides.pop(2)

    # A triangle with side lengths p, q, r needs (q+r-p-1)/2 rows
    # parallel to p. All three counts are non-negative integers.
    half = sum(len(side) - 1 for side in sides) // 2
    layers = [half - (len(side) - 1) for side in sides]
    for i in sorted(range(3), key=lambda k: layers[k]):
        for _ in range(layers[i]):
            peel(i)
    faces.append(tuple(side[0] for side in sides))
    return faces


def _relax_reduction(out, faces, first_new, border):
    # Relax only the interior. The triangle's edges carry half weight to
    # avoid shrinking its three vertices into a tight cluster. Work on
    # compact indices so cost is independent of earlier patches in the draft.
    triangle = next((face for face in faces if len(face) == 3), ())
    neighbors = defaultdict(set)
    for face in faces:
        for j, vertex in enumerate(face):
            if vertex >= first_new:
                neighbors[vertex].update((face[j - 1], face[(j + 1) % len(face)]))
    interior = range(first_new, len(out.coords))
    ids = [*interior, *border]
    local = {v: i for i, v in enumerate(ids)}
    coords = np.array([out.coords[v] for v in ids])
    pairs = [(v, w) for v in interior for w in neighbors[v]]
    src, dst = np.array([(local[v], local[w]) for v, w in pairs]).T
    weights = np.array([.5 if v in triangle and w in triangle else 1. for v, w in pairs])
    weights /= np.bincount(src, weights)[src]
    updated = np.empty((len(interior), 3))
    for _ in range(16):
        updated.fill(0)
        np.add.at(updated, src, coords[dst] * weights[:, None])
        coords[:len(interior)] = updated
    out.coords[first_new:] = [Vector(p) for p in coords[:len(interior)]]


def _lens(out, lower, upper):
    """Peel paired rails towards a short medial spine, with quad caps at each tip."""
    upper = upper[::-1]
    p = out.coords
    n = len(lower) - 1
    step = sum((p[b] - p[a]).length for rail in (lower, upper) for a, b in zip(rail, rail[1:])) / (2 * n)
    width = max((p[a] - p[b]).length for a, b in zip(lower, upper))
    layers = max(1, min((n - 1) // 2, round(.5 * width / max(step, 1e-12))))
    faces = []
    while len(lower) > 3:
        centers = [(p[a] + p[b]) * .5 for a, b in zip(lower, upper)]
        inside_a, inside_b = [], []
        for i in range(1, len(lower) - 1):
            if i == 1 or i == len(lower) - 2:
                neighbor = i + 1 if i == 1 else i - 1
                v = out.vertex(centers[i].lerp(centers[neighbor], .24))
                inside_a.append(v)
                inside_b.append(v)
            elif layers == 1:
                v = out.vertex(centers[i])
                inside_a.append(v)
                inside_b.append(v)
            else:
                blend = .5 / layers
                inside_a.append(out.vertex(p[lower[i]].lerp(p[upper[i]], blend)))
                inside_b.append(out.vertex(p[upper[i]].lerp(p[lower[i]], blend)))
        faces.append((lower[0], lower[1], inside_a[0], upper[1]))
        faces.append((lower[-2], lower[-1], upper[-2], inside_a[-1]))
        for k in range(len(inside_a) - 1):
            i = k + 1
            faces.append((lower[i], lower[i + 1], inside_a[k + 1], inside_a[k]))
            faces.append((upper[i + 1], upper[i], inside_b[k], inside_b[k + 1]))
        if layers == 1:
            return faces
        lower, upper = inside_a, inside_b
        layers -= 1
    if len(lower) == 3:
        faces.append((lower[0], lower[1], lower[2], upper[1]))
    return faces


def _sector_counts(counts):
    # Corner i contributes a[i] intervals to side i and a[i+1] to side i-1.
    # A quadrilateral grid in every corner therefore requires a[i]+a[i+2]=n[i].
    n = len(counts)
    values = {}
    for k in range(n):
        if k in values:
            continue
        best = None
        for first in range(1, counts[k]):
            candidate = {k: first}
            i = k
            while True:
                j = (i + 2) % n
                v = counts[i] - candidate[i]
                if v <= 0:
                    break
                if j in candidate:
                    if v == candidate[j]:
                        score = sum((2 * a - counts[t])**2 for t, a in candidate.items())
                        if best is None or score < best[0]:
                            best = score, candidate
                    break
                candidate[j] = v
                i = j
        if best is None:
            return None
        values.update(best[1])
    return [values[i] for i in range(n)]


def _sectors(out, sides, counts):
    splits = [out.coords[side[a]] for side, a in zip(sides, counts)]
    center = out.vertex(sum(splits, Vector()) / len(splits))
    spokes = []
    for i, side in enumerate(sides):
        mid = side[counts[i]]
        n = counts[(i + 1) % len(sides)]
        spokes.append([mid] + [out.vertex(out.coords[mid].lerp(out.coords[center], k / n))
                               for k in range(1, n)] + [center])
    faces = []
    for i, side in enumerate(sides):
        faces.extend(_grid(out, (side[:counts[i] + 1], spokes[i], spokes[i - 1][::-1], sides[i - 1][counts[i - 1]:])))
    return faces


def _rectangularize(out, ring, corner_ids):
    """Find four boundary breaks with matching opposite counts and strong geometric turns."""
    n = len(ring)
    half = n // 2
    p = out.coords
    turns = []
    for i, v in enumerate(ring):
        incoming = (p[ring[i - 1]] - p[v]).normalized()
        outgoing = (p[ring[(i + 1) % n]] - p[v]).normalized()
        turns.append(1 + incoming.dot(outgoing) + (.15 if v in corner_ids else 0))
    pair = [turns[i] + turns[i + half] for i in range(half)]
    k = max(range(half), key=pair.__getitem__)
    w = max(range(1, half), key=lambda w: pair[(k + w) % half] + .24 * min(w, half - w) / max(w, half - w))
    seq = ring[k:] + ring[:k] + [ring[k]]
    return _grid(out, (seq[:w + 1], seq[w:half + 1], seq[half:half + w + 1], seq[half + w:]))


PATTERNS = ("Automatic Flow", "Inset Loops", "Diamond Grid", "Radial Flow")


def _chart(points):
    center = sum(points, Vector()) / len(points)
    normal = _area(points).normalized()
    u = max((p - center for p in points), key=lambda d: d.cross(normal).length_squared)
    u = (u - normal * u.dot(normal)).normalized()
    v = normal.cross(u)
    return center, u, v


def _valid_cells(out, faces, center, u, v, *, convex=False):
    def uv(i):
        delta = out.coords[i] - center
        return Vector((delta.dot(u), delta.dot(v)))
    for face in faces:
        points = [uv(i) for i in face]
        area = sum(a.x * b.y - a.y * b.x for a, b in zip(points, points[1:] + points[:1]))
        # Relative to this cell, not the whole potentially very large object.
        scale = max((a - b).length_squared for a, b in zip(points, points[1:] + points[:1]))
        if area <= scale * 1e-6 or _area([out.coords[i] for i in face]).dot(u.cross(v)) <= scale * 1e-6:
            return False
        if len(points) == 4:
            if convex and any((p - points[i - 1]).cross(points[(i + 1) % 4] - p) <= scale * 1e-6
                              for i, p in enumerate(points)):
                return False
            a, b, c, d = points
            if intersect_line_line_2d(a, b, c, d) is not None or intersect_line_line_2d(b, c, d, a) is not None:
                return False
    return True


def _transition(out, ring, pattern):
    # A transition ring keeps every collinear boundary sample incident to an
    # interior quad, even if a single side has most of the available divisions.
    points = [out.coords[i] for i in ring]
    center, u, v = _chart(points)
    flat = [Vector(((p - center).dot(u), (p - center).dot(v))) for p in points]
    radius = float("inf")
    for a, b in zip(flat, flat[1:] + flat[:1]):
        edge = b - a
        if edge.length_squared < 1e-20:
            raise ValueError("Coincident patch divisions")
        # Signed distance from center to the edge. A positive kernel radius
        # guarantees that the inner ring lies inside this patch.
        radius = min(radius, (a.x * b.y - a.y * b.x) / edge.length)
    if radius <= 0:
        raise ValueError("The boundary folds over itself; split it into smaller patches")
    inner = []
    for point, q in zip(points, flat):
        inner.append(out.vertex(center + (point - center) * (0.58 * radius / q.length)))
    n = len(ring)
    faces = [(ring[i - 1], ring[i], inner[i], inner[i - 1]) for i in range(n)]
    if n == 3:
        faces.append(tuple(inner))
    else:
        # The convex inner circle admits a quad fan; an unpaired boundary edge
        # accounts for exactly one triangle when the original perimeter is odd.
        pole = out.vertex(center)
        shift = pattern % n
        inner = inner[shift:] + inner[:shift]
        for i in range(0, n - 1, 2):
            faces.append((pole, inner[i], inner[(i + 1) % n], inner[(i + 2) % n]))
        if n % 2:
            faces.append((pole, inner[-1], inner[0]))
    return faces


def _concave_fill(out, ring, pattern, depth=0):
    """Split a concave chart on an interior diagonal without changing its shared perimeter."""
    if depth > 48:
        raise ValueError("The patch boundary is too complex; split it into smaller patches")
    chart = _chart([out.coords[i] for i in ring])
    center, u, v = chart
    uv = [Vector(((out.coords[i] - center).dot(u), (out.coords[i] - center).dot(v))) for i in ring]

    def cross(a, b):
        return a.x * b.y - a.y * b.x
    n = len(ring)
    if n <= 4:
        if _valid_cells(out, [tuple(ring)], *chart):
            return [tuple(ring)]
        raise ValueError("The boundary has a collapsed or self-crossing face")
    start = len(out.coords)
    try:
        faces = _transition(out, ring, pattern)
        if _valid_cells(out, faces, *chart):
            return faces
    except ValueError:
        pass
    del out.coords[start:]
    # On a convex polygon the transition always works. On a non-star-shaped
    # region, connect a reflex corner to a visible corner in the polygon.
    reflex = [i for i in range(n) if cross(uv[i] - uv[i - 1], uv[(i + 1) % n] - uv[i]) < -1e-12]
    diagonals = []
    for i in reflex:
        for d in range(2, n - 1):
            j = (i + d) % n
            a, b = uv[i], uv[j]
            if any(intersect_line_line_2d(a, b, uv[k], uv[(k + 1) % n]) is not None for k in range(n)
                   if i not in (k, (k + 1) % n) and j not in (k, (k + 1) % n)):
                continue
            inside = False
            m = (a + b) * .5
            for k, q in enumerate(uv):
                r = uv[k - 1]
                if (q.y > m.y) != (r.y > m.y) and m.x < q.x + (m.y - q.y) * (r.x - q.x) / (r.y - q.y):
                    inside = not inside
            if inside:
                diagonals.append((abs(n - 2 * d), (a - b).length_squared, i, d))
    if not diagonals:
        raise ValueError("The boundary cannot be filled without folded faces")
    _, _, i, d = min(diagonals)
    polygon = ring[i:] + ring[:i]
    first, second = polygon[:d + 1], polygon[d:] + polygon[:1]
    if n % 2 == 0 and d % 2 == 0:
        # Both sub-polygons have odd perimeter. A single new point shared
        # on the diagonal makes both even without splitting any patch line.
        midpoint = out.vertex((out.coords[polygon[0]] + out.coords[polygon[d]]) * .5)
        first.append(midpoint)
        second.append(midpoint)
    return _concave_fill(out, first, pattern, depth + 1) + _concave_fill(out, second, pattern, depth + 1)


def _fill_base(out, sides, allow_triangles, *, reduction=None):
    ring = [i for side in sides for i in side[:-1]]
    if len(set(ring)) != len(ring) or len(ring) < 3:
        raise ValueError("The boundary must form one simple closed loop")
    if not _area([out.coords[i] for i in ring]).length_squared:
        raise ValueError("The boundary has no enclosed area")
    if len(ring) % 2 and not allow_triangles:
        raise ValueError("Odd boundary division count; optimize divisions or allow triangles")
    if len(ring) == 3:
        return [tuple(ring)]
    original_ring = ring[:]
    first_new = len(out.coords)
    if reduction:
        dense, right, sparse, left = reduction
        parallel = len(right) == len(left)
        faces = _reduction_grid(out, *reduction) if parallel else _odd_reduction(out, reduction)
        # The single diamond already has its final shape in the Coons grid.
        single_diamond = parallel and len(dense) - len(sparse) == 2 and len(sparse) > 2
        if faces and not single_diamond:
            _relax_reduction(out, faces, first_new, ring)
        if faces and _valid_cells(out, faces, *_chart([out.coords[i] for i in ring]), convex=True):
            return faces
        # Strongly concave outlines may not support a transverse grid.
        del out.coords[first_new:]
    dropped = None
    if len(ring) % 2:
        # Remove one sample only in the solver. Reinsert it into the incident
        # boundary quad as a quad and a triangle below; the line remains shared.
        side = max(sides, key=len)
        if len(side) > 2:
            dropped = side.pop(len(side) // 2)
        else:
            dropped = ring[-1]
        k = ring.index(dropped)
        prev, nxt = ring[k - 1], ring[(k + 1) % len(ring)]
        ring.pop(k)
    counts = [len(s) - 1 for s in sides]
    if len(ring) == 4:
        faces = [tuple(ring)]
    elif len(sides) == 2 and counts[0] == counts[1] and sum(counts) == len(ring):
        faces = _lens(out, *sides)
    elif len(sides) == 4 and counts[:2] == counts[2:] and sum(counts) == len(ring):
        faces = _grid(out, sides)
    elif (len(sides) in {3, 5, 6} and sum(counts) == len(ring)
          and (sectors := _sector_counts(counts)) is not None):
        faces = _sectors(out, sides, sectors)
    else:
        faces = _rectangularize(out, ring, {s[0] for s in sides})
    if dropped is not None:
        for i, f in enumerate(faces):
            if prev not in f or nxt not in f:
                continue
            k = f.index(prev)
            if f[(k + 1) % 4] != nxt:
                continue
            a, b, c, d = f[k:] + f[:k]
            if (out.coords[dropped] -
                out.coords[c]).length_squared < (out.coords[dropped] -
                                                 out.coords[d]).length_squared:
                faces[i] = (a, dropped, c, d)
                faces.append((dropped, b, c))
            else:
                faces[i] = (dropped, b, c, d)
                faces.append((a, dropped, d))
            break
        else:
            raise ValueError("Could not reconcile odd patch divisions")
    chart = _chart([out.coords[i] for i in original_ring])
    if not _valid_cells(out, faces, *chart):
        del out.coords[first_new:]
        faces = _concave_fill(out, original_ring, 0)
        if not _valid_cells(out, faces, *chart):
            raise ValueError("The boundary cannot be filled without folded faces")
    return faces


def _radial_core(out, inner, center):
    """Reduce a round interior in quad bands so large outlines do not meet at one huge pole."""
    faces = []
    while len(inner) > 12:
        n = len(inner)
        m = n//2
        if (n-m)%2:
            m += 1
        reductions = (n-m)//2
        smaller = []
        indices = []
        j = 0
        for i in range(m):
            reduce = (i+1)*reductions//m != i*reductions//m
            smaller.append(out.vertex(center.lerp(out.coords[inner[(j+int(reduce))%n]], m/n)))
            indices.append((j,reduce))
            j += 3 if reduce else 1
        for i,(j,reduce) in enumerate(indices):
            v, w = smaller[i], smaller[(i+1)%m]
            if reduce:
                faces.append((inner[j],inner[(j+1)%n],inner[(j+2)%n],v))
                j = (j+2)%n
            faces.append((inner[j],inner[(j+1)%n],w,v))
        inner = smaller
    if len(inner) in (3,4):
        return faces+[tuple(inner)]
    pole = out.vertex(center)
    for i in range(0,len(inner)-1,2):
        faces.append((pole,inner[i],inner[i+1],inner[(i+2)%len(inner)]))
    if len(inner)%2:
        faces.append((pole,inner[-1],inner[0]))
    return faces


def _pattern_disk(out, ring, sides, pattern, allow_triangles):
    points = [out.coords[v] for v in ring]
    center,u,v = _chart(points)
    n = len(ring)
    if pattern == 3:
        # Place the first radial band inside the visibility kernel of the perimeter.
        flat = [Vector(((p-center).dot(u),(p-center).dot(v))) for p in points]
        distances = [(a.x*b.y-a.y*b.x)/(b-a).length for a,b in zip(flat,flat[1:]+flat[:1])
                     if (a-b).length > 1e-12]
        radius = min(distances,default=0.)
        if radius <= 0 or any(q.length < 1e-12 for q in flat):
            raise ValueError("Radial flow needs a star-shaped region; split the patch or choose another pattern")
        inner = [out.vertex(center+(p-center)*(.72*radius/q.length)) for p,q in zip(points,flat)]
        core = _radial_core(out,inner,center)
    elif pattern == 1:
        inner = [out.vertex(center.lerp(p,.66)) for p in points]
        lookup = dict(zip(ring,inner))
        core = _fill_base(out,[[lookup[v] for v in side] for side in sides],allow_triangles)
    else:
        # Offset the four core corners towards the middle of the boundary sides.
        # The surrounding belt redirects the edge loops into this diagonal grid.
        start = max(1,len(sides[0])//2) % n
        ring = ring[start:] + ring[:start]
        w = max(1,n//4)
        h = n//2-w
        counts = (w,h,w,n-2*w-h)
        breaks = [0,w,w+h,2*w+h]
        corners = [center.lerp(out.coords[ring[i]],.82) for i in breaks]
        inner = []
        for i,count in enumerate(counts):
            for j in range(count):
                inner.append(out.vertex(corners[i].lerp(corners[(i+1)%4],j/count)))
        closed = inner+inner[:1]
        core = _fill_base(out,[closed[i:i+count+1] for i,count in zip(breaks,counts)],allow_triangles)
    belt = [(ring[i-1],ring[i],inner[i],inner[i-1]) for i in range(n)]
    return belt+core


def _fill(out, sides, pattern, allow_triangles, *, reduction=None):
    pattern %= len(PATTERNS)
    if pattern == 0:
        return _fill_base(out, sides, allow_triangles, reduction=reduction)
    ring = [i for side in sides for i in side[:-1]]
    if len(set(ring)) != len(ring) or len(ring) < 3:
        raise ValueError("The boundary must form one simple closed loop")
    if len(ring)%2 and not allow_triangles:
        raise ValueError("Odd boundary division count; optimize divisions or allow triangles")
    if len(ring)==3 and pattern==2:
        raise ValueError("Diamond flow needs at least four boundary divisions")
    faces = _pattern_disk(out,ring,sides,pattern,allow_triangles)
    if not _valid_cells(out,faces,*_chart([out.coords[v] for v in ring])):
        raise ValueError("This pattern folds on this boundary; choose another pattern or split the patch")
    return faces


def _seam_relax(out, fixed, blend):
    """Relax the first interior row across shared boundaries, keeping the seam itself fixed."""
    if not blend:
        return
    at = defaultdict(lambda: defaultdict(set))
    for f, patch in zip(out.faces, out.face_patches):
        for i, v in enumerate(f):
            if v in fixed:
                at[v][patch].update((f[i - 1], f[(i + 1) % len(f)]))
    offsets = defaultdict(list)
    for v, patches in at.items():
        if len(patches) != 2:
            continue
        a, b = ([p for p in values if p not in fixed] for values in patches.values())
        if len(a) != 1 or len(b) != 1:
            continue
        i, j = a[0], b[0]
        u, w = out.coords[i] - out.coords[v], out.coords[j] - out.coords[v]
        axis = (u.normalized() - w.normalized()).normalized()
        if axis.dot(u) <= 0 or axis.dot(w) >= 0:
            continue
        offsets[i].append(axis * u.length - u)
        offsets[j].append(-axis * w.length - w)
    for i, changes in offsets.items():
        out.coords[i] += blend * .5 * sum(changes, Vector()) / len(changes)


def solve(lines, patches, *, project=None, normal=None, allow_triangles=True, border_blend=1.0):
    """Preview local-space geometry without touching a Mesh ID or BMesh."""
    result = Result()
    _register_lines(result, lines, project)
    fixed = set(range(len(result.coords)))
    check_projection = set()
    for i, patch in enumerate(patches):
        if not patch.get("enabled", True):
            continue
        start = len(result.coords)
        try:
            sides = [result.lines[key][::-1] if rev else result.lines[key][:] for key, rev in patch["sides"]]
            if not 2 <= len(sides) <= 6 or any(s[0] != sides[k - 1][-1] for k, s in enumerate(sides)):
                raise ValueError("A patch needs two to six connected sides")
            pattern = int(patch.get("pattern", 0)) % len(PATTERNS)
            reduction = None if pattern else _reduction_sides(sides)
            faces = _fill(result, sides, pattern, allow_triangles, reduction=reduction)
            if pattern or reduction:
                check_projection.add(i)
            if project:
                for j in range(start, len(result.coords)):
                    result.coords[j] = Vector(project(result.coords[j]))
            if normal:
                f = max(faces, key=lambda f: _area([result.coords[v] for v in f]).length_squared)
                if _area([result.coords[v] for v in f]).dot(normal(result.coords[f[0]])) < 0:
                    faces = [tuple(reversed(face)) for face in faces]
        except ValueError as error:
            del result.coords[start:]
            result.skipped[i] = str(error)
            continue
        result.faces.extend(faces)
        result.face_patches.extend([i] * len(faces))
    _seam_relax(result, fixed, max(0, min(1, border_blend)))
    if project and border_blend and len(result.face_patches) > 1:
        for j in range(len(fixed), len(result.coords)):
            result.coords[j] = Vector(project(result.coords[j]))
    if project and check_projection:
        from retopology_patch_symmetry import collapsed_or_crossed
        failed = {index for face, index in zip(result.faces, result.face_patches)
                  if index in check_projection
                  and collapsed_or_crossed([result.coords[i] for i in face])}
        if failed:
            kept = [(face,index) for face,index in zip(result.faces,result.face_patches) if index not in failed]
            result.faces = [face for face,index in kept]
            result.face_patches = [index for face,index in kept]
            result.skipped.update(dict.fromkeys(failed,"This pattern folds on this boundary; choose another pattern or split the patch"))
    return result


def commit(mesh, result):
    """Commit to a detached BMesh after checking all referenced mesh and patch seams."""
    if not result.faces:
        raise ValueError("No enabled, valid patches to generate")
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.verts.ensure_lookup_table()
        used = {i for f in result.faces for i in f}
        verts = {}
        for i in used.intersection(result.bindings):
            old = result.bindings[i]
            if not 0 <= old < len(mesh.vertices) or (mesh.vertices[old].co - result.coords[i]).length_squared > 1e-12:
                raise ValueError("A referenced mesh vertex changed; redraw its geometry line")
            verts[i] = bm.verts[old]
        for i in sorted(used.difference(verts)):
            verts[i] = bm.verts.new(result.coords[i])
        incident = defaultdict(list)
        for i, f in enumerate(result.faces):
            vs = [verts[v] for v in f]
            if len(set(vs)) != len(vs) or bm.faces.get(vs):
                raise ValueError("A patch would duplicate an existing face")
            for a, b in zip(f, f[1:] + f[:1]):
                incident[tuple(sorted((a, b)))].append((i, a < b))
        neighbors = defaultdict(list)
        signs = {}
        for pair, faces in incident.items():
            edge = bm.edges.get(tuple(verts[i] for i in pair))
            if pair in result.bound_edges and (edge is None or len(edge.link_faces) > 1):
                raise ValueError("A geometry line must follow existing boundary edges")
            if len(faces) + (len(edge.link_faces) if edge else 0) > 2:
                raise ValueError("Generating these patches would make a non-manifold edge")
            if len(faces) == 2:
                (i, a), (j, b) = faces
                neighbors[i].append((j, a == b))
                neighbors[j].append((i, a == b))
            if edge and edge.link_faces:
                loop = edge.link_loops[0]
                direction = loop.vert == verts[pair[0]]
                fi, forward = faces[0]
                flip = (direction == forward)
                if fi in signs and signs[fi] != flip:
                    raise ValueError("Incompatible winding along the existing boundary")
                signs[fi] = flip

        def propagate(queue):
            while queue:
                i = queue.pop()
                for j, xor in neighbors[i]:
                    value = signs[i] ^ xor
                    if j in signs:
                        if signs[j] != value:
                            raise ValueError("The patch network is not orientable")
                    else:
                        signs[j] = value
                        queue.append(j)
        propagate(list(signs))
        for i in range(len(result.faces)):
            if i not in signs:
                signs[i] = False
                propagate([i])
        for i, f in enumerate(result.faces):
            face = bm.faces.new([verts[k] for k in (f[::-1] if signs[i] else f)])
            face.normal_update()
            if face.calc_area() == 0:
                raise ValueError("A patch contains a collapsed face; change its pattern or divisions")
        bm.verts.index_update()
        mapping = {i: v.index for i, v in verts.items()}
        bm.normal_update()
        bm.to_mesh(mesh)
        mesh.update()
        return mapping
    finally:
        bm.free()
