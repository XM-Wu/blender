# SPDX-License-Identifier: GPL-2.0-or-later
"""Patch subdivision, parity, patterns and transactional mesh boundary stitching."""

from collections import Counter
from math import cos, pi, sin

import bpy
from mathutils import Vector
import retopology_patch_geometry as patch


def polygon(points, divisions):
    lines = {i: dict(nodes=(i, (i + 1) % len(points)), points=[points[i], points[(i + 1) % len(points)]],
                     divisions=count) for i, count in enumerate(divisions)}
    return lines, dict(sides=[(i, False) for i in lines])


def check_disk(result, ntris=0):
    assert not result.skipped, result.skipped
    assert result.faces
    assert sum(len(f) == 3 for f in result.faces) == ntris
    assert all(len(f) in {3, 4} and len(set(f)) == len(f) for f in result.faces)
    counts = Counter(tuple(sorted(e)) for f in result.faces for e in zip(f, f[1:] + f[:1]))
    assert max(counts.values()) <= 2
    verts = set(v for f in result.faces for v in f)
    assert len(verts) - len(counts) + len(result.faces) == 1
    border = set(e for e, count in counts.items() if count == 1)
    lines = {tuple(sorted(e)) for line in result.lines.values() for e in zip(line, line[1:])}
    assert border == lines
    for f in result.faces:
        points = [result.coords[i] for i in f]
        normal = sum(((a - points[0]).cross(b - points[0]) for a, b in zip(points, points[1:] + points[:1])), Vector())
        assert normal.z > 1e-8, (f, points)


def round_shape(n):
    return [(2 * cos(i * 2 * pi / n), 2 * sin(i * 2 * pi / n), 0) for i in range(n)]


def surface(co):
    return Vector((co.x, co.y, 0.05 * (co.x**2 + co.y**2)))


for n in (3, 4, 5, 6):
    lines, region = polygon(round_shape(n), [6] * n)
    r = patch.solve(lines, [region])
    check_disk(r)
    assert len(r.faces) >= 24
    second = patch.solve(lines, [dict(region, pattern=1)])
    check_disk(second)
    assert second.faces != r.faces
    curved = patch.solve(lines, [region], project=surface)
    assert all((p - surface(p)).length < 1e-6 for p in curved.coords)

# On the same 6x6 boundary each layout produces a disk and uses all 24 original
# border edges. Switching changes a substantial part of the region, not one edge.
lines, region = polygon([(0,0,0),(2,0,0),(2,2,0),(0,2,0)], [6]*4)
variants = [patch.solve(lines,[dict(region, pattern=i)]) for i in range(len(patch.PATTERNS))]
for variant in variants:
    check_disk(variant)
    assert variant.lines == variants[0].lines
    for ids in variant.lines.values():
        assert all(variant.coords[i]==variants[0].coords[i] for i in ids)
def layout(result):
    return {tuple(sorted(tuple(round(c,5) for c in result.coords[i]) for i in face)) for face in result.faces}
for i,one in enumerate(variants):
    for other in variants[:i]:
        assert len(layout(one) & layout(other)) < min(len(one.faces),len(other.faces))*.5
for n in (3,4,5,6):
    for count in (3,4,6):
        lines, region=polygon(round_shape(n),[count]*n)
        for i in range(len(patch.PATTERNS)):
            check_disk(patch.solve(lines,[dict(region,pattern=i)]), n*count%2)


def check_quad_transition(lines, sides):
    # The reduction from four columns to two belongs inside the strip. Moving
    # a corner along the rim puts three collinear boundary points in one quad.
    results = [patch.solve(lines, [dict(sides=sides)], normal=lambda _: Vector((0, 0, 1)),
                           allow_triangles=allow) for allow in (False, True)]
    for result in results:
        check_disk(result)
        incidence = Counter(v for face in result.faces for v in face)
        for face in result.faces:
            points = [result.coords[v] for v in face]
            lengths = [(p - points[i - 1]).length for i, p in enumerate(points)]
            assert max(lengths) < 2.5 * min(lengths)
            assert all((p - points[i - 1]).cross(points[(i + 1) % 4] - p).z > 0
                       for i, p in enumerate(points))
        for key, line in lines.items():
            ids = result.lines[key]
            a, b = map(Vector, line["points"])
            n = line["divisions"]
            assert len(ids) == n + 1
            assert all(result.coords[v] == a.lerp(b, i / n) for i, v in enumerate(ids))
            assert incidence[ids[0]] == 1
            assert all(len(set(face).intersection(ids)) <= 2 for face in result.faces)
    assert layout(results[0]) == layout(results[1])


# Change the starting side and winding, including the reflected rectangle.
for width in (3, -3):
    lines, region = polygon([(width, 8, 0), (0, 8, 0), (0, 0, 0), (width, 0, 0)], [4, 8, 2, 8])
    for sides in (region["sides"], [(key, True) for key in reversed(lines)]):
        for start in range(4):
            check_quad_transition(lines, sides[start:] + sides[:start])

for width, height in ((5, 7), (6, 3)):
    lines, region = polygon([(0, 0, 0), (width - 1, 0, 0), (width - 1, height, 0), (0, height, 0)],
                            [width, height, width - 2, height])
    check_quad_transition(lines, region["sides"])


def check_bound_taper():
    # Fit each rim through a midpoint. All 21 segments are existing mesh edges,
    # so the solver cannot change a division count to avoid the odd perimeter.
    corners = [(0, 0, 0), (6, 0, 0), (1.2, 6, 0), (-1.7, 4.6, 0)]
    midpoints = [(3, -.2, 0), (3.9, 3.25, 0), (-.3, 5.3, 0), (-1.25, 2.2, 0)]
    counts = (6, 8, 2, 5)
    lines, region = polygon(corners, counts)
    for key, line in lines.items():
        a, b = map(Vector, line["points"])
        offset = Vector(midpoints[key]) - (a + b) * .5
        n = counts[key]
        params = (i / n for i in range(n + 1))
        line["points"] = [a.lerp(b, t) + 4 * t * (1 - t) * offset for t in params]
        line["verts"] = [(sum(counts[:key]) + i) % sum(counts) for i in range(n + 1)]

    for sides in (region["sides"], [(key, True) for key in reversed(lines)]):
        for start in range(4):
            regions = [dict(sides=sides[start:] + sides[:start])]
            strict = patch.solve(lines, regions, allow_triangles=False)
            assert 0 in strict.skipped and not strict.faces
            result = patch.solve(lines, regions, normal=lambda _: Vector((0, 0, 1)))
            check_disk(result, ntris=1)
            triangle, = [f for f in result.faces if len(f) == 3]
            assert not set(triangle).intersection(result.bindings)
            incidence = Counter(v for face in result.faces for v in face)
            for key, line in lines.items():
                ids = result.lines[key]
                assert [result.bindings[i] for i in ids] == line["verts"]
                assert [result.coords[i] for i in ids] == line["points"]
                assert incidence[ids[0]] == 1 and all(incidence[i] == 2 for i in ids[1:-1])
            for face in result.faces:
                points = [result.coords[i] for i in face]
                for i, p in enumerate(points):
                    incoming = (p - points[i - 1]).normalized()
                    outgoing = (points[(i + 1) % len(face)] - p).normalized()
                    # Signed turn rejects concavity and angles outside (20°, 160°).
                    assert incoming.cross(outgoing).z > sin(pi / 9), (face, points)


check_bound_taper()

# A two-sided eye made from curved strokes.
lens = {0: dict(nodes=(0, 1), points=[(-2, 0, 0), (-1, -.65, 0), (0, -.85, 0), (1, -.65, 0), (2, 0, 0)], divisions=8),
        1: dict(nodes=(1, 0), points=[(2, 0, 0), (1, .65, 0), (0, .85, 0), (-1, .65, 0), (-2, 0, 0)], divisions=8)}
eye = dict(sides=[(0, False), (1, False)])
check_disk(patch.solve(lens, [eye]))

for divisions in ([2, 4, 6, 4], [3, 2, 5, 4], [4, 5, 7], [3, 2, 4, 2, 3], [1, 1, 1, 1, 1]):
    lines, region = polygon(round_shape(len(divisions)), divisions)
    result = patch.solve(lines, [region])
    check_disk(result, sum(divisions) % 2)

lines, region = polygon(round_shape(4), [3, 2, 2, 2])
r = patch.solve(lines, [region], allow_triangles=False)
assert 0 in r.skipped and len(r.faces) == 0
adjust = patch.optimize_divisions(lines, [region])
assert len(adjust) == 1
for i, count in adjust.items():
    lines[i]['divisions'] = count
check_disk(patch.solve(lines, [region], allow_triangles=False))

# A six-sided re-entrant region cannot be filled by a naive rectangular chart.
lines, region = polygon([(0, 0, 0), (4, 0, 0), (4, 1, 0), (1, 1, 0), (1, 4, 0), (0, 4, 0)], [4, 2, 3, 3, 2, 4])
check_disk(patch.solve(lines, [region]))

# Two patches share one discretization; an open draft line contributes no committed vertices.
lines = {
    'a': dict(nodes=(0, 1), points=[(0, 0, 0), (1, 0, 0)], divisions=2),
    'seam': dict(nodes=(1, 2), points=[(1, 0, 0), (1, 1, 0)], divisions=3),
    'c': dict(nodes=(2, 3), points=[(1, 1, 0), (0, 1, 0)], divisions=2),
    'd': dict(nodes=(3, 0), points=[(0, 1, 0), (0, 0, 0)], divisions=2),
    'e': dict(nodes=(1, 4), points=[(1, 0, 0), (2, 0, 0)], divisions=2),
    'f': dict(nodes=(4, 5), points=[(2, 0, 0), (2, 1, 0)], divisions=2),
    'g': dict(nodes=(5, 2), points=[(2, 1, 0), (1, 1, 0)], divisions=2),
    'open': dict(nodes=(6, 7), points=[(3, 0, 0), (4, 0, 0)], divisions=6),
}
patches = [dict(sides=[('a', False), ('seam', False), ('c', False), ('d', False)]),
           dict(sides=[('e', False), ('f', False), ('g', False), ('seam', True)])]
assert patch.optimize_divisions(lines, patches) == {'seam': 4}
lines['seam']['divisions'] = 2
r = patch.solve(lines, patches)
mesh = bpy.data.meshes.new("Adjacent Patch Test")
mapping = patch.commit(mesh, r)
assert not mesh.validate() and len(mesh.vertices) == 15 and len(mesh.polygons) == 8
seam = [mapping[i] for i in r.lines['seam']]
assert all(next(e for e in mesh.edges if set(e.vertices) == {a, b}).face_count == 2 for a, b in zip(seam, seam[1:]))
assert not any(i in mapping for i in r.lines['open'])

# Mix patterns on either side of a real seam. Both patches must use every
# original seam edge once in opposing orientations after commit.
for style in range(1,len(patch.PATTERNS)):
    mesh.clear_geometry()
    mixed=patch.solve(lines,[patches[0],dict(patches[1],pattern=style)])
    assert not mixed.skipped
    vmap=patch.commit(mesh,mixed)
    seam=[vmap[k] for k in mixed.lines['seam']]
    assert all(next(e for e in mesh.edges if set(e.vertices)=={a,b}).face_count==2 for a,b in zip(seam,seam[1:]))
    assert not mesh.validate()

# Existing red boundary line stays fixed with its index order, even if its requested divisions differ.
mesh.clear_geometry()
mesh.from_pydata([(0, 0, 0), (1, 0, 0), (1, .5, 0), (1, 1, 0), (0, 1, 0)], [], [(0, 1, 2, 3, 4)])
lines['seam'].update(points=[(1, 0, 0), (1, .5, 0), (1, 1, 0)], verts=[1, 2, 3], divisions=8)
r = patch.solve(lines, [patches[1]])
mapping = patch.commit(mesh, r)
assert [mapping[i] for i in r.lines['seam']] == [1, 2, 3]
assert len(mesh.vertices) == 11 and len(mesh.polygons) == 5 and not mesh.validate()
assert all(next(e for e in mesh.edges if set(e.vertices) == {a, b}).face_count == 2 for a, b in [(1, 2), (2, 3)])
counts = len(mesh.vertices), len(mesh.edges), len(mesh.polygons)
try:
    patch.commit(mesh, r)
except ValueError:
    pass
else:
    raise AssertionError("committed a third face to a stitched boundary")
assert (len(mesh.vertices), len(mesh.edges), len(mesh.polygons)) == counts

locked = {i: dict(line, verts=list(range(line['divisions'] + 1)))
          for i, line in polygon(round_shape(3), [1, 1, 1])[0].items()}
try:
    patch.optimize_divisions(locked, [dict(sides=[(i, False) for i in locked])])
except ValueError:
    pass
else:
    raise AssertionError("expected unsatisfiable locked odd divisions")


def check_reduction_angles(result):
    for face in result.faces:
        assert len(face) == 4
        points = [result.coords[v] for v in face]
        edges = [(p - points[i - 1]).normalized() for i, p in enumerate(points)]
        assert all(edges[i - 1].cross(edge).z > sin(pi / 12) for i, edge in enumerate(edges)), points


def check_wide_reduction(dense, rows):
    width = (dense + 3) / 2
    lines, region = polygon([(0, rows, 0), (0, 0, 0), (width, 0, 0), (width, rows, 0)],
                            [rows, dense, rows, 3])
    for sides in (region["sides"], [(key, True) for key in reversed(lines)]):
        for start in range(4):
            result = patch.solve(lines, [dict(sides=sides[start:] + sides[:start])],
                                 normal=lambda _: Vector((0, 0, 1)), allow_triangles=False)
            check_disk(result)
            check_reduction_angles(result)
            incidence = Counter(v for face in result.faces for v in face)
            for key, line in lines.items():
                ids = result.lines[key]
                a, b = map(Vector, line["points"])
                n = line["divisions"]
                assert len(ids) == n + 1 and incidence[ids[0]] == 1
                assert all(result.coords[v] == a.lerp(b, i / n) for i, v in enumerate(ids))
    return lines, region


check_wide_reduction(9, 10)
lines, region = check_wide_reduction(7, 7)


def check_curved_reductions():
    # The outer edge of a patch wrapped around a limb is resampled with
    # Ctrl-wheel. Both transverse guides follow the cylinder, not the chord.
    def point(angle, y):
        return Vector((4 * sin(angle), y, 4 * cos(angle)))

    def normal(co):
        return Vector((co.x, 0, co.z)).normalized()

    def project(co):
        return 4 * normal(co) + Vector((0, co.y, 0))

    rim, patch_def = polygon([point(-.9, 7), point(-.9, 0), point(.9, 0), point(.9, 7)], [7] * 4)
    rim[1]["points"] = [point(-.9 + i * .03, 0) for i in range(61)]
    rim[3]["points"] = [point(.9 - i * .03, 7) for i in range(61)]
    for count in range(1, 8):
        rim[2]["divisions"] = count
        odd = (7 - count) % 2
        result = patch.solve(rim, [patch_def], project=project, normal=normal, allow_triangles=bool(odd))
        assert not result.skipped
        check_disk(result, ntris=odd)
        assert len(result.lines[2]) == count + 1
        for face in result.faces:
            pts = [result.coords[i] for i in face]
            for i, p in enumerate(pts):
                assert (project(p) - p).length < 1e-5
                a = (pts[(i + 1) % len(pts)] - p).normalized()
                b = (pts[i - 1] - p).normalized()
                assert a.cross(b).dot(normal(p)) > .25, (count, face, p)
        if odd:
            strict = patch.solve(rim, [patch_def], allow_triangles=False)
            assert not strict.faces and 0 in strict.skipped


check_curved_reductions()

# A short strip cannot fit every reduction in its own row. The two
# sub-grids must share the column between them without adding border points.
for high in (9, 12):
    short, patch_def = polygon([(0, 0, 0), (6, 0, 0), (6, 3, 0), (0, 3, 0)], [high, 3, 2, 3])
    result = patch.solve(short, [patch_def])
    check_disk(result, ntris=high % 2)
    if high % 2 == 0:
        check_reduction_angles(result)

# Changing only the free outer guide from five to three divisions must leave
# both patches stitched to the same seven existing edges.
rim = [(5 * i / 7, 0, 0) for i in range(8)]
lines[1].update(points=rim, verts=list(range(8)))
lines[4] = dict(nodes=(1, 4), points=[rim[0], (0, -7, 0)], divisions=7)
lines[5] = dict(nodes=(4, 5), points=[(0, -7, 0), (5, -7, 0)], divisions=7)
lines[6] = dict(nodes=(5, 2), points=[(5, -7, 0), rim[-1]], divisions=7)
neighbor = dict(sides=[(1, True), (4, False), (5, False), (6, False)])
mesh = bpy.data.meshes.new("Shared reduction boundary")
try:
    for divisions in (5, 3):
        lines[3]["divisions"] = divisions
        result = patch.solve(lines, [region, neighbor])
        assert not result.skipped and set(result.face_patches) == {0, 1}
        assert len(result.lines[3]) == divisions + 1
        check_reduction_angles(result)
        mesh.clear_geometry()
        mesh.from_pydata(rim, [(i, i + 1) for i in range(7)], [])
        mapping = patch.commit(mesh, result)
        assert not mesh.validate()
        assert [mapping[i] for i in result.lines[1]] == list(range(8))
        assert all(mesh.vertices[i].co == Vector(p) for i, p in enumerate(rim))
        uses = {tuple(sorted(edge.vertices)): edge.face_count for edge in mesh.edges}
        assert all(uses[i, i + 1] == 2 for i in range(7))
finally:
    bpy.data.meshes.remove(mesh)

print("PASS: 2–6 sided patches, uneven counts, patterns, triangle policy, adjacent and existing mesh seams")
