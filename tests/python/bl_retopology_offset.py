# SPDX-License-Identifier: GPL-2.0-or-later
"""World-unit offsets across transformed targets; edits, drafts, and cancellation."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from mathutils import Vector
import bpy
from bl_operators.retopology import Surface
from bl_operators.retopology_settings import OffsetEdit

first = bpy.context.active_object
first.name = "Offset target A"
bpy.ops.mesh.primitive_cube_add(location=(4, 0, 1))
second = bpy.context.object
second.scale = (-1, 2, .5)
first.select_set(True)
bpy.context.scene.cursor.location = (2, 3, -1)
assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
owner = bpy.context.object
owner.scale = (1.8, .75, 1.25)
owner.rotation_euler[1] = .35
bpy.context.view_layer.update()
matrix = owner.matrix_world.copy()
inverse = matrix.inverted()
source_coords = [[v.co[:] for v in ob.data.vertices] for ob in (first,second)]
worlds = [(-.5,0,1),(.5,0,1),(0,.5,1),(4,0,1.5)]
mesh = owner.data
mesh.from_pydata([inverse @ Vector(p) for p in worlds], [], [(0,1,2)])
mesh.update()
# A genuine editable draft has one bound path and one free line sharing its end.
draft = dict(lines={
    "1": dict(nodes=["1","2"],points=[mesh.vertices[i].co[:] for i in (0,1)],divisions=1,verts=[0,1]),
    "2": dict(nodes=["2","3"],points=[mesh.vertices[1].co[:],(inverse @ Vector((.2,.6,1)))[:]],divisions=2),
}, patches=[], next_line=2, next_node=3, line="2", previous="1", patch=None, position=.5, extend=False)
owner.retopo_patch_draft = original_draft = json.dumps(draft)
original = [v.co[:] for v in mesh.vertices]
owner.shape_key_add(name="Basis")
key = owner.shape_key_add(name="Expression")
key.data[0].co.x += .1

area = next(a for a in bpy.context.screen.areas if a.type=='VIEW_3D')
region = next(r for r in area.regions if r.type=='WINDOW')
with bpy.context.temp_override(area=area, region=region):
    shared = owner.copy()
    bpy.context.collection.objects.link(shared)
    edit = OffsetEdit(bpy.context)
    edit.update(.2)
    assert owner.data != mesh and shared.data == mesh
    edit.update(-.15)
    edit.restore()
    assert owner.data == mesh and owner.retopo_patch_draft == original_draft
    assert [v.co[:] for v in mesh.vertices] == original
    assert bpy.ops.retopology.set_surface_offset(distance=.2) == {'FINISHED'}
    assert owner.data != shared.data and [v.co[:] for v in shared.data.vertices] == original
    for i, p in enumerate(worlds):
        expected = Vector(p) + Vector((0,0,.2))
        assert ((matrix @ owner.data.vertices[i].co)-expected).length < 1e-5
    assert abs((owner.data.shape_keys.key_blocks["Expression"].data[0].co-owner.data.vertices[0].co).x-.1)<1e-5
    updated = json.loads(owner.retopo_patch_draft)["lines"]
    assert [tuple(p) for p in updated["1"]["points"]] == [owner.data.vertices[i].co[:] for i in (0,1)]
    assert abs((matrix @ Vector(updated["2"]["points"][-1])).z - 1.2) < 1e-5

    class Top(Surface):
        def ray(self, xy):
            return self.inverse @ Vector((*xy,10)), self.inverse.to_3x3() @ Vector((0,0,-1))
        def screen(self, co):
            return (self.matrix @ co).xy

    surface = Top(bpy.context)
    assert abs((matrix @ surface.hit((4,0))).z - 1.7) < 1e-5
    assert surface.visible(surface.hit((4,0)))
    assert abs((matrix @ surface.project(inverse @ Vector((4,0,1.5)))).z - 1.7) < 1e-5
    assert bpy.ops.retopology.set_surface_offset(distance=-.1) == {'FINISHED'}
    assert abs((matrix @ owner.data.vertices[3].co).z - 1.4) < 1e-5
    assert bpy.ops.retopology.set_surface_offset(distance=0) == {'FINISHED'}
    assert abs((matrix @ owner.data.vertices[3].co).z - 1.5) < 1e-5
    assert bpy.ops.retopology.set_surface_offset(distance=.15) == {'FINISHED'}
assert source_coords == [[v.co[:] for v in ob.data.vertices] for ob in (first,second)]
name = owner.name
with TemporaryDirectory() as directory:
    path = str(Path(directory)/"offset.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    assert abs(bpy.data.objects[name].retopology_surface_offset-.15)<1e-6
print("PASS: world offset, negative scale targets, fresh rays, multiple targets, shared data, keys, draft, cancel and reopen")
