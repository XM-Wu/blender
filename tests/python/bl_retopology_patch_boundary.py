# SPDX-License-Identifier: GPL-2.0-or-later
"""Bridge two existing mesh islands using saved, subdivision-locked Patch geometry lines."""
from pathlib import Path
from tempfile import TemporaryDirectory
import bpy
from mathutils import Vector
from bl_operators import retopology_patch as patch, retopology_pen as pen


class Chart:
    screen = staticmethod(lambda p: 300 * p.xy + Vector((400, 300)))
    project = staticmethod(lambda p: Vector((*p.xy, 1)))
    normal = staticmethod(lambda p: Vector((0, 0, 1)))
    visible = staticmethod(lambda p: True)


assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
owner = bpy.context.object
mesh = owner.data
coords = [(x, y, 1) for xs in ((-.9, -.4), (.4, .9)) for y in (-.6, 0, .6) for x in xs]
mesh.from_pydata(coords, [], [(0, 1, 3, 2), (2, 3, 5, 4), (6, 7, 9, 8), (8, 9, 11, 10)])
mesh.update()
source = bpy.data.objects['Cube']
source_coords = [v.co[:] for v in source.data.vertices]
draft = patch.read_draft(owner)
for rail in ((1, 3, 5), (6, 8, 10)):
    pairs = {frozenset(pair) for pair in zip(rail, rail[1:])}
    selected = {e.index for e in mesh.edges if frozenset(e.vertices[:]) in pairs}
    pen.set_selection(mesh, pen.selection(mesh), pen.connected_selection(mesh, [(), selected, ()]))
    patch.add_mesh_line(bpy.context, draft, Chart())


def node_for(vi):
    return next(n for n, i in patch.bound_nodes(draft['lines']).items() if i == vi)


for a, b in ((1, 6), (5, 10)):
    patch.add_line(draft, (node_for(a), node_for(b)), (mesh.vertices[a].co, mesh.vertices[b].co), 3)

patch.rebuild(draft, Chart())
assert len(draft['patches']) == 1
locked = {tuple(line['verts']) for line in draft['lines'].values() if 'verts' in line}
assert {frozenset(group) for group in locked} == {frozenset((1, 3, 5)), frozenset((6, 8, 10))}
patch.persist(bpy.context, draft)
assert len(mesh.vertices) == 12 and len(mesh.polygons) == 4
raw = owner.retopo_patch_draft
name = owner.name

with TemporaryDirectory() as tmp:
    scene = str(Path(tmp) / 'patch-draft.blend')
    bpy.ops.wm.save_as_mainfile(filepath=scene)
    bpy.ops.wm.open_mainfile(filepath=scene)
    owner = bpy.data.objects[name]
    assert owner.retopo_patch_draft == raw
    bpy.ops.object.mode_set(mode='RETOPOLOGY')
    area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    with bpy.context.temp_override(area=area, region=region):
        bpy.ops.wm.tool_set_by_id(name='builtin.retopo_patches')
        assert bpy.ops.retopology.patch_generate() == {'FINISHED'}

mesh = owner.data
assert not owner.retopo_patch_draft
assert len(mesh.polygons) == 10 and len(mesh.vertices) == 18
assert all(len(f.vertices) == 4 for f in mesh.polygons)
assert len({v.co[:] for v in mesh.vertices}) == len(mesh.vertices)
for a, b in ((1, 3), (3, 5), (6, 8), (8, 10)):
    assert next(e.face_count for e in mesh.edges if set(e.vertices) == {a, b}) == 2
assert not mesh.validate(verbose=True)
assert [v.co[:] for v in bpy.data.objects['Cube'].data.vertices] == source_coords
print("PASS: two existing islands, saved patch draft, locked boundary divisions, shared vertices and manifold seams")


# Close a three-guide U against an existing eight-edge rim, reusing all nine
# source vertices. A free opposite side matches the rim, and the two cross
# sides use the physical spacing of the mesh. Manual subdivision wins.
from types import SimpleNamespace
from mathutils import Matrix
from copy import deepcopy

owner = bpy.data.objects.new('Closure fixture', bpy.data.meshes.new('Closure fixture'))
mesh = owner.data
mesh.from_pydata([(x,y,0) for y in range(9) for x in (-1,0)], [],
                 [(i,i+1,i+3,i+2) for i in range(0,16,2)])
mesh.update()
draft = patch.read_draft(owner)
chart = Chart()
chart.matrix = Matrix.Identity(4)
options = SimpleNamespace(retopo_patch_geometry=True,retopo_patch_auto_divisions=True,
                          retopo_patch_allow_triangles=False)
for a,b,p,q in [('a','b',(0,0,0),(5,0,0)),('b','c',(5,0,0),(5,8,0)),('c','d',(5,8,0),(0,8,0))]:
    patch.add_line(draft,(a,b),[p,q],6)
draft['lines']['1']['anchors']={'a':1}
draft['lines']['3']['anchors']={'d':17}
base = deepcopy(draft)
patch.finish_regions(draft,chart,mesh,options,set(),changed={'2'})
assert len(draft['patches'])==1 and [line['divisions'] for line in draft['lines'].values()]==[5,8,5,8]
assert draft['lines']['4']['verts']==list(range(1,18,2))
draft = deepcopy(base)
draft['lines']['1'].update(manual_count=True,divisions=3)
patch.finish_regions(draft,chart,mesh,options,set(),changed={'3'})
assert [line['divisions'] for line in draft['lines'].values()]==[3,8,3,8]
draft = deepcopy(base)
options.retopo_patch_auto_divisions=False
patch.finish_regions(draft,chart,mesh,options,set())
assert [line['divisions'] for line in draft['lines'].values()]==[6,6,6,8]
draft = deepcopy(base)
for line in draft['lines'].values():
    line['points']=[(-abs(p[0])*.1,p[1],p[2]) for p in line['points']]
patch.finish_regions(draft,chart,mesh,options,set())
assert not draft['patches'], "A chain turning into existing faces must not duplicate the sheet"
print("PASS: automatic rim binding, opposite divisions, manual overrides and overlap rejection")
