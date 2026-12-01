# SPDX-License-Identifier: GPL-2.0-or-later
"""Check attachment identity, control data persistence and slide rails on a quad cage."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import bmesh
import bpy
from mathutils import Matrix, Vector
from bl_operators import retopology_polystrips as strips
from bl_operators.retopology_slide import slide_rails


chart = SimpleNamespace(matrix=Matrix.Identity(4), project=lambda p: p.copy(),
                        screen=lambda p: p.xy*100, normal=lambda p: Vector((0,0,1)),
                        visible=lambda p: True)
# One side of the new strip follows three existing open edges exactly.
bm = bmesh.new()
base = [[bm.verts.new((i,y,0)) for i in range(4)] for y in (-1,0)]
for i in range(3):
    bm.faces.new((base[0][i],base[0][i+1],base[1][i+1],base[1][i]))
spec = dict(path=[(0,50),(300,50)], pairs=[[(0,0,0),(0,1,0)],[(3,0,0),(3,1,0)]],
            caps=[None,None])
strips.build(bm,chart,spec,3,1,1.0)
assert len(bm.faces)==6 and len(bm.verts)==12
assert all(len(bm.edges.get((v,w)).link_faces)==2 for v,w in zip(base[1],base[1][1:]))
mesh=bpy.data.meshes.new("Attached strip")
bm.to_mesh(mesh)
bm.free()
assert not mesh.validate()
obj=bpy.data.objects.new("Strip test",mesh)
bpy.context.collection.objects.link(obj)
rows=strips.selected_rows(mesh,{})
assert len(rows)==4 and len(strips.movable(mesh,rows))==4
loops=strips.handle_loops(mesh,rows)
assert len(loops)==6
attr=mesh.attributes.new(strips.TANGENT,'FLOAT_VECTOR','CORNER')
loop=loops[(0,1)]
attr.data[loop].vector=(.25,.375,0)
with TemporaryDirectory() as folder:
    filename=str(Path(folder)/"strip.blend")
    bpy.ops.wm.save_as_mainfile(filepath=filename)
    bpy.ops.wm.open_mainfile(filepath=filename)
    mesh=bpy.data.objects['Strip test'].data
    assert strips.selected_rows(mesh,{})==rows
    assert mesh.attributes[strips.TANGENT].data[loop].vector[:]==(.25,.375,0)
bm=bmesh.new()
bm.from_mesh(mesh)
for face in bm.faces:
    face.select_set(False)
for e in bm.edges:
    e.select_set(all(v.co.y==0 for v in e.verts))
rails=slide_rails(bm,True)
assert len(rails)==4
assert all({v.y for v in options}=={-1,1} for options in rails.values())
bm.free()
print("PASS: side attachment, shared edges, editable handles, save/reopen, two-sided edge slide")
