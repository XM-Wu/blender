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
print("PASS: 2–6 sided patches, uneven counts, patterns, triangle policy, adjacent and existing mesh seams")
