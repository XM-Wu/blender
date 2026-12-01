# SPDX-License-Identifier: GPL-2.0-or-later
"""Strokes classification, counts and shared-boundary topology on a planar source."""
from types import SimpleNamespace

import bpy
from mathutils import Matrix, Vector
from bl_operators import retopology_strokes as strokes, retopology_pen as pen
import retopology_geometry as topology


class Plane:
    matrix = inverse = Matrix.Identity(4)
    screen = staticmethod(lambda co: co.xy)
    visible = staticmethod(lambda co: True)
    project = staticmethod(lambda co: Vector((*co.xy, 0)))
    normal = staticmethod(lambda co: Vector((0, 0, 1)))


mesh = bpy.context.object.data
surface = Plane()


def setup(points=(), edges=(), selected_edges=()):
    mesh.clear_geometry()
    mesh.from_pydata([(*p, 0) for p in points], edges, [])
    mesh.update()
    pen.set_selection(mesh, pen.selection(mesh), pen.connected_selection(mesh, [(), selected_edges, ()]))


def draw(points, ends=(-1, -1), closed=False, **settings):
    options = dict(method='FIXED', fixed=2, world_length=30, radius=12, offset=0, twist=0,
                   circle=0, adapt=True, smoothing=.5, spacing=0)
    options.update(settings)
    bm = topology.from_mesh(mesh)
    try:
        gesture = dict(points=[(*p, 0) for p in points], pixels=points, ends=ends, closed=closed)
        kind, _ = strokes.build(bm, surface, gesture, SimpleNamespace(**options))
        topology.write_mesh(bm, mesh)
    finally:
        bm.free()
    assert not mesh.validate(verbose=True)
    return kind


base = [(0, 0), (30, 0), (60, 0)]
edges = [(0, 1), (1, 2)]
setup()
assert draw([(0, 0), (60, 0)]) == 'Edge Strip'
assert len(mesh.vertices) == 3 and len(mesh.edges) == 2
assert draw([(0, 60), (60, 60)]) == 'Equals Strip'
assert len(mesh.polygons) == 4 and len(mesh.vertices) == 9

# Reuse a manually selected vertex path even when it has no explicit edge flags.
setup(base, edges)
pen.set_selection(mesh, pen.selection(mesh), [{0, 1, 2}, set(), set()])
assert draw([(60, 35), (0, 35)], fixed=1) == 'Equals Strip'
assert (len(mesh.vertices), len(mesh.edges), len(mesh.polygons)) == (6, 7, 2)
assert all(mesh.edges[i].face_count == 1 for i in range(2))
assert all(not mesh.vertices[i].select for i in range(3))
assert all(mesh.vertices[i].select for i in range(3, 6))

# A path along an already two-sided interior edge cannot be extended with a third face.
# Reject it instead of creating a detached second stroke.
setup()
mesh.from_pydata([(0, 0, 0), (60, 0, 0), (60, 60, 0), (0, 60, 0)], [], [(0, 1, 2), (0, 2, 3)])
mesh.update()
interior = next(e.index for e in mesh.edges if set(e.vertices) == {0, 2})
pen.set_selection(mesh, pen.selection(mesh), pen.connected_selection(mesh, [(), {interior}, ()]))
try:
    draw([(0, 30), (60, 30)], fixed=1)
except ValueError as exc:
    assert "boundary" in str(exc)
else:
    raise AssertionError("Expected the interior path to be rejected")
assert (len(mesh.vertices), len(mesh.edges), len(mesh.polygons)) == (4, 5, 2)

setup(base, edges, [0, 1])
assert draw([(30, 0), (30, 60)], ends=(1, -1)) == 'T Strip'
assert len(mesh.vertices) == 9 and len(mesh.polygons) == 4

setup(base + [(0, 60), (30, 60), (60, 60)], edges + [(3, 4), (4, 5)], [0, 1])
assert draw([(30, 0), (30, 60)], ends=(1, 4)) == 'I Strip'
assert len(mesh.vertices) == 9 and len(mesh.polygons) == 4
assert all(mesh.vertices[i].select for i in [3, 4, 5])

setup(base + [(60, 30), (60, 60)], edges + [(2, 3), (3, 4)], [0, 1])
assert draw([(0, 0), (0, 60), (60, 60)], ends=(0, 4)) == 'L Strip'
assert len(mesh.vertices) == 9 and len(mesh.polygons) == 4
setup(base, edges, [0, 1])
assert draw([(0, 0), (0, 60), (60, 60), (60, 0)], ends=(0, 2)) == 'C Strip'
assert len(mesh.vertices) == 9 and len(mesh.polygons) == 4

ring = [(0, 0), (100, 0), (100, 100), (0, 100)]
setup()
assert draw(ring + [ring[0]], closed=True, fixed=4, circle=1) == 'Loop'
assert len(mesh.vertices) == len(mesh.edges) == 4
assert draw([(-30, -30), (130, -30), (130, 130), (-30, 130), (-30, -30)], closed=True) == 'Equals Loop'
assert len(mesh.polygons) == 8 and len(mesh.vertices) == 12
setup(ring, [(0, 1), (1, 2), (2, 3), (3, 0)], [0, 1, 2, 3])
assert draw([(100, 0), (150, -50)], ends=(1, -1), fixed=1) == 'T Loop'
assert len(mesh.polygons) == 4 and len(mesh.vertices) == 8

outer = [(-40, -40), (140, -40), (140, 140), (-40, 140)]


def twisted(offset):
    setup(ring + outer, [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4)], [0, 1, 2, 3])
    assert draw([(0, 0), (-40, -40)], ends=(0, 4), fixed=1, twist=offset) == 'T Loop'
    assert len(mesh.vertices) == 8 and len(mesh.polygons) == 4
    return {frozenset(e.vertices[:]) for e in mesh.edges}


assert twisted(0) != twisted(1)

# More rows split the existing side, preserving its adjacent wire connection.
setup(base + [(60, 30), (60, 60)], edges + [(2, 3), (3, 4)], [0, 1])
assert draw([(0, 0), (0, 60), (60, 60)], ends=(0, 4), fixed=3) == 'L Strip'
assert len(mesh.vertices) == 12 and len(mesh.polygons) == 6
assert len({v.co[:] for v in mesh.vertices}) == 12

for method, count in [('BRUSH', 5), ('AVERAGE', 5), ('LENGTH', 4)]:
    setup()
    draw([(0, 0), (120, 0)], method=method)
    assert len(mesh.edges) == count, (method, len(mesh.edges))
setup()
draw([(0, 0), (0, 60), (90, 60)], fixed=0)
assert {v.co[:] for v in mesh.vertices} == {(0., 0., 0.), (0., 60., 0.), (90., 60., 0.)}

# An extrusion whose ends follow neighboring boundary edges shares those vertices.
setup(base + [(0, 30), (0, 60), (60, 30), (60, 60)], edges + [(0, 3), (3, 4), (2, 5), (5, 6)], [0, 1])
assert draw([(0, 60), (60, 60)], ends=(4, 6)) == 'Equals Strip'
assert len(mesh.vertices) == 9 and len(mesh.polygons) == 4
assert len({v.co[:] for v in mesh.vertices}) == 9
print("PASS: nine Strokes shapes, four count methods, corner placement, circularization and shared sides")
