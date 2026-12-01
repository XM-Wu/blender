# SPDX-License-Identifier: GPL-2.0-or-later
"""RetopoFlow-style Cleanup on real editable meshes and evaluated snapping targets."""
import bpy
from mathutils import Vector
from bl_operators import retopology_pen as pen

first = bpy.context.active_object
bpy.ops.mesh.primitive_cube_add(location=(4, 0, 0))
second = bpy.context.active_object
second.scale = (.5, 2, 1)
first.select_set(True)
bpy.ops.object.retopo_mesh_add()
obj = bpy.context.active_object
mesh = obj.data
targets = {o.name: [v.co[:] for v in o.data.vertices] for o in (first, second)}


def fixture(coords, faces=(), edges=(), selected=None):
    mesh.clear_geometry()
    mesh.from_pydata(coords, edges, faces)
    mesh.update()
    verts = range(len(coords)) if selected is None else selected
    pen.set_selection(mesh, pen.selection(mesh), [set(verts), set(), set()])


def cleanup(**options):
    args = dict(snap=False, merge=False, recalc_normals=False)
    args.update(options)
    assert bpy.ops.retopology.cleanup(**args) == {'FINISHED'}, args
    assert not mesh.validate(verbose=True)


fixture([(0,0,1.3), (4,0,1.2), (6,0,3)], selected=[0,1])
cleanup(scope='SELECTED', snap=True)
assert (mesh.vertices[0].co - Vector((0,0,1))).length < 1e-5
assert (mesh.vertices[1].co - Vector((4,0,1))).length < 1e-5
assert mesh.vertices[2].co[:] == (6,0,3)
# A point just inside a thin target can be biased across its midplane before snapping.
fixture([(-.1,0,-.05), (.1,0,-.05), (0,.1,-.05)], [(0,1,2)])
cleanup(snap=True, normal_offset=1.1)
assert all(abs(v.co.z-1) < 1e-6 for v in mesh.vertices)

obj.scale = (10,1,1)
bpy.context.view_layer.update()
fixture([(0,0,0), (.005,0,0), (0,.005,0), (0,.003,0)], selected=[0,1,2])
cleanup(scope='SELECTED', merge=True, merge_distance=.02)
assert len(mesh.vertices) == 3
assert any(abs(v.co.x-.005) < 1e-6 for v in mesh.vertices)
assert any(abs(v.co.y-.003) < 1e-6 for v in mesh.vertices)
obj.scale = (1,1,1)
bpy.context.view_layer.update()

fixture([(0,0,0),(1,0,0),(1,1,0),(0,1,0)], [(0,1,2),(0,3,2)])
assert mesh.polygons[0].normal.dot(mesh.polygons[1].normal) < -.99
cleanup(recalc_normals=True)
assert mesh.polygons[0].normal.dot(mesh.polygons[1].normal) > .99
normals = [f.normal.copy() for f in mesh.polygons]
pen.set_selection(mesh,pen.selection(mesh),[{0,1,2},set(),set()])
cleanup(scope='SELECTED',flip_normals=True)
assert mesh.polygons[0].normal.dot(normals[0]) < -.99 and mesh.polygons[1].normal.dot(normals[1]) > .99

fixture([(x,y,z) for z in (0,1) for x,y in ((0,0),(1,0),(1,1),(0,1))],
        [(3,2,1,0),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)], selected=[4,5,6])
cleanup(scope='SELECTED', fill_holes=True)
assert len(mesh.polygons)==5
cleanup(fill_holes=True, hole_sides=3)
assert len(mesh.polygons)==5
cleanup(fill_holes=True, hole_sides=4)
assert len(mesh.polygons)==6

fixture([(0,0,0),(1,0,0),(0,1,0),(2,0,0),(3,0,0),(4,0,0)], [(0,1,2)], [(3,4)])
cleanup(delete_loose_verts=True)
assert (len(mesh.vertices),len(mesh.edges))==(5,4)
cleanup(delete_loose_edges=True)
assert (len(mesh.vertices),len(mesh.edges))==(5,3)
cleanup(delete_loose_verts=True)
assert len(mesh.vertices)==3

fixture([(0,0,0),(1,0,0),(0,1,0),(.2,.2,1),(.2,.2,-1)],
        [(0,1,2),(0,1,3),(1,2,3),(2,0,3),(1,0,4),(2,1,4),(0,2,4)])
cleanup(delete_interior=True)
assert len(mesh.polygons)==6 and not any(set(f.vertices)=={0,1,2} for f in mesh.polygons)

coords = [(0,0,0),(2,0,0),(.5,.25,0),(0,2,0),
          (3,0,0),(4,0,0),(4,1,.5),(3,1,0),
          (6,0,0),(7,0,0),(7,1,0),(6,1,0),
          (8,0,0),(9,0,0),(9.5,1,0),(8.5,2,0),(7.8,1,0)]
faces = [(0,1,2,3),(4,5,6,7),(8,9,10,11),(12,13,14,15,16)]
fixture(coords,faces)
cleanup(triangulate_concave=True)
assert sorted(len(f.vertices) for f in mesh.polygons)==[3,3,4,4,5]
cleanup(triangulate_nonplanar=True)
assert sorted(len(f.vertices) for f in mesh.polygons)==[3,3,3,3,4,5]
cleanup(triangulate_ngons=True)
assert sorted(len(f.vertices) for f in mesh.polygons)==[3]*7+[4]
fixture(coords,faces)
cleanup(delete_ngons=True)
assert len(mesh.polygons)==3 and all(len(f.vertices)==4 for f in mesh.polygons)
assert targets == {o.name: [v.co[:] for v in o.data.vertices] for o in (first, second)}
print("PASS: Cleanup scopes, multi-target snap and offset, world-space merge, normals, holes, loose/interior/n-gon deletion and selective triangulation")
