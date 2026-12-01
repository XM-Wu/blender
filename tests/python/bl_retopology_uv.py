# SPDX-License-Identifier: GPL-2.0-or-later
"""Multiple source meshes, per-face-corner seams, signed offset and repeat transfer."""
from types import SimpleNamespace
import bpy
from mathutils import Matrix
from bl_operators.retopology import Target
from bl_operators.retopology_uv import transfer

def make(name, xy, faces, z):
    mesh=bpy.data.meshes.new(name)
    mesh.from_pydata([(*p,z) for p in xy],[],faces)
    mesh.update()
    return mesh

xy=[(0,0),(1,0),(0,1),(1,1),(3,0),(4,0),(3,1)]
faces=[(0,1,2),(1,3,2),(4,5,6)]
src=[]
expected=[]
for n,(points,polys) in enumerate(((xy[:4],faces[:2]),(xy[4:],[(0,1,2)]))):
    m=make('uv target',points,polys,0)
    obj=bpy.data.objects.new('uv source',m)
    bpy.context.collection.objects.link(obj)
    uv=m.uv_layers.new(name='Paint')
    for face in m.polygons:
        for li in face.loop_indices:
            v=m.vertices[m.loops[li].vertex_index].co
            coord=(v.x+face.index*2+n*3,v.y)
            uv.uv[li].vector=coord
            expected.append(coord)
    src.append(Target(obj))
for offset in (.18,-.1):
    m=make('retopo',xy,faces,offset)
    old=m.uv_layers.new(name='Original',do_init=False)
    old.uv[0].vector=(.3,.7)
    surface=SimpleNamespace(targets=src,matrix=Matrix.Identity(4),offset=offset)
    for _ in range(2):
        name=transfer(m,surface)
        uv=m.uv_layers[name]
        assert len(m.uv_layers)==2 and uv.active_render and m.uv_layers.active.name==name
        for corner,co in zip(uv.uv,expected):
            assert max(abs(a-b) for a,b in zip(corner.vector,co))<1e-5,(corner.vector[:],co)
        assert abs(m.uv_layers['Original'].uv[0].vector.x-.3)<1e-6
print("PASS: target UV transfer, corner seams, multiple meshes, offsets and repeat")
