# SPDX-License-Identifier: GPL-2.0-or-later
"""Native bones, layered skin and independent non-bone group painting."""
import bpy
import numpy as np
from pathlib import Path
from tempfile import TemporaryDirectory
from bl_operators import skin_layers as skin
from bl_ui import space_weight_layers as panels

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.object.armature_add(enter_editmode=True)
rig = bpy.context.object
rig.data.edit_bones[0].name = "Bone.L"
right = rig.data.edit_bones.new("Bone.R")
right.head, right.tail = (-1, 0, 0), (-1, 0, 1)
bpy.ops.object.mode_set(mode='OBJECT')
bpy.ops.mesh.primitive_plane_add()
obj = bpy.context.object
obj.modifiers.new("Rig", 'ARMATURE').object = rig
groups = obj.vertex_groups
left = groups.new(name="Bone.L")
left.add(range(4), 1, 'REPLACE')
mask = groups.new(name="Mask.L")
mask.add([0], .75, 'REPLACE')
rig.skin_layers.native_bone_index = rig.data.bones.find("Bone.R")
assert groups.active.name == "Bone.R" and rig.data.bones.active.name == "Bone.R"
obj.skin_layers.paint_group_index = left.index
assert groups.active.name == "Bone.L" and rig.data.bones.active.name == "Bone.L"
assert panels.WEIGHT_LAYERS_PT_native_bones.poll(bpy.context)

rig.pose.bones["Bone.L"].location.x = 1
rig.pose.bones["Bone.R"].location.x = 3

def shape(mesh_obj):
    bpy.context.view_layer.update()
    return np.array([v.co[:] for v in mesh_obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices])

native_shape = shape(obj)
assert bpy.ops.paint.skin_source(layered=True) == {'FINISHED'}
prefix = obj.skin_layers.prefix
base = skin.layer_key(obj.skin_layers, skin.current_layer(obj.skin_layers))
for name, value in (("Bone.L", 0.), ("Bone.R", 1.)):
    skin.write_values(obj.data, base + "_" + str(groups[name].skin_channel), np.full(4, value))
skin.composite(obj)
layered_shape = shape(obj)
assert not np.allclose(native_shape, layered_shape)
toggle_groups = bpy.ops.paint.skin_toggle_other_groups
assert toggle_groups() == {'FINISHED'}
assert groups.active.name == "Mask.L" and obj["_skin_deform_source"] == prefix
assert bpy.ops.paint.skin_source(layered=False) == {'CANCELLED'}
assert not bpy.ops.paint.skin_import_layers.poll() and not bpy.ops.paint.skin_convert_native.poll()
assert panels.WEIGHT_LAYERS_PT_other_groups.poll(bpy.context)
assert not panels.WEIGHT_LAYERS_PT_native_groups.poll(bpy.context)
np.testing.assert_allclose(shape(obj), layered_shape)
assert bpy.ops.paint.skin_weight_edge(mode='GROW') == {'FINISHED'}
assert bpy.ops.paint.skin_mirror(scope='CURRENT', direction='FLIP') == {'FINISHED'}
assert "Mask.R" in groups
assert all(left.weight(i) == 1 for i in range(4))
np.testing.assert_allclose(shape(obj), layered_shape)
obj.skin_layers.paint_group_index = groups["Mask.R"].index
assert toggle_groups() == {'FINISHED'}
assert "_paint_other_groups" not in obj and obj["_skin_source"] == prefix
np.testing.assert_allclose(shape(obj), layered_shape)
assert bpy.ops.paint.skin_source(layered=False) == {'FINISHED'}
assert groups.active == left and "_skin_deform_source" not in obj
np.testing.assert_allclose(shape(obj), native_shape)
assert toggle_groups() == {'FINISHED'}
assert groups.active.name == "Mask.R"
assert bpy.ops.paint.skin_source(layered=True) == {'CANCELLED'}
np.testing.assert_allclose(shape(obj), native_shape)
assert toggle_groups() == {'FINISHED'}
assert "_skin_source" not in obj and groups.active == left
assert bpy.ops.paint.skin_source(layered=True) == {'FINISHED'}
assert obj["_skin_source"] == prefix and "_paint_other_groups" not in obj
np.testing.assert_allclose(shape(obj), layered_shape)

# Transfer only ordinary groups and preserve the recipient's rig and layered pose.
assert bpy.ops.paint.skin_source(other_groups=True) == {'FINISHED'}
donor = obj.copy()
donor.data = obj.data.copy()
bpy.context.collection.objects.link(donor)
donor.vertex_groups["Mask.L"].add(range(4), .375, 'REPLACE')
donor.vertex_groups["Bone.L"].add(range(4), .125, 'REPLACE')
obj.skin_layers.transfer_source = donor
assert bpy.ops.paint.skin_map_from_object(replace_existing=True) == {'FINISHED'}
np.testing.assert_allclose([mask.weight(i) for i in range(4)], .375)
np.testing.assert_allclose([left.weight(i) for i in range(4)], 1)
np.testing.assert_allclose(shape(obj), layered_shape)
with TemporaryDirectory() as folder:
    path = str(Path(folder) / "paint-toggle.blend")
    name = obj.name
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    obj = bpy.data.objects[name]
    assert "_paint_other_groups" in obj and obj["_skin_deform_source"] == prefix
    assert bpy.ops.paint.skin_source(layered=False) == {'CANCELLED'}
    assert toggle_groups() == {'FINISHED'}
    assert obj["_skin_source"] == prefix and "_paint_other_groups" not in obj
    np.testing.assert_allclose(shape(obj), layered_shape)
print("PASS independent non-bone paint toggle, source lock, reload and evaluated deformation")
