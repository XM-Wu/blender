# SPDX-License-Identifier: GPL-2.0-or-later

import tempfile
from pathlib import Path

import bpy
from mathutils import Vector


def sample(rig):
    result = []
    for frame in (1, 5, 9):
        bpy.context.scene.frame_set(frame)
        for bone in rig.data.bones:
            result.extend(row.copy() for row in bone.matrix_local)
            result.extend(row.copy() for row in rig.pose.bones[bone.name].matrix)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        mesh = bpy.data.objects["Skin"].evaluated_get(depsgraph).data
        result.extend(v.co.copy() for v in mesh.vertices)
    return result


def check(rig, expected):
    assert not rig.data.is_xbone
    assert not bpy.ops.object.xbone_to_armature.poll()
    assert all(b.xbone_joint is None for b in rig.data.bones)
    assert rig.data.bones["Child"].parent.name == "Root"
    assert bpy.data.objects["Skin"].modifiers[0].object == rig
    actual = sample(rig)
    assert len(actual) == len(expected)
    assert max((a - b).length for a, b in zip(actual, expected)) < 1e-5


bpy.ops.wm.read_factory_settings(use_empty=True)
convert = bpy.ops.object.xbone_to_armature
assert not convert.poll()
bpy.ops.object.xbone_add(enter_editmode=True)
rig = bpy.context.object
assert not convert.poll()
root = rig.data.edit_bones[0]
root.name = "Root"
root.tail = (0.4, 0.3, 0.2)
root.roll = 0.7
child = rig.data.edit_bones.new("Child")
child.parent = root
child.head = (0.1, 0.6, 0.2)
child.tail = (0.3, 0.4, 0.8)
child.roll = -0.4
bpy.ops.object.mode_set(mode='OBJECT')
assert all(b.xbone_joint for b in rig.data.bones)
linked = rig.copy()
bpy.context.collection.objects.link(linked)
assert not convert.poll()
bpy.data.objects.remove(linked, do_unlink=True)

mesh = bpy.data.meshes.new("Skin")
mesh.from_pydata([(0.5, 0.4, 0.6)], [], [])
skin = bpy.data.objects.new("Skin", mesh)
bpy.context.collection.objects.link(skin)
skin.vertex_groups.new(name="Child").add([0], 1.0, 'REPLACE')
skin.modifiers.new("Armature", 'ARMATURE').object = rig
pose = rig.pose.bones["Root"]
pose.rotation_mode = 'XYZ'
for frame, angle in ((1, 0.0), (9, 0.8)):
    pose.rotation_euler.z = angle
    pose.keyframe_insert("rotation_euler", frame=frame)
expected = sample(rig)
assert (expected[-1] - Vector(mesh.vertices[0].co)).length > 0.1
assert convert() == {'FINISHED'}
check(rig, expected)
with tempfile.TemporaryDirectory() as folder:
    path = str(Path(folder) / "native.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    check(bpy.context.object, expected)
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.object.mode_set(mode='OBJECT')
    check(bpy.context.object, expected)
print("PASS: native armature conversion, animation, skinning, reload and editing")
