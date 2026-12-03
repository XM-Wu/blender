# SPDX-License-Identifier: GPL-2.0-or-later
"""Vertex group filters and edits on a discontiguous selection."""
import bpy
from bl_ui.properties_data_mesh import visible_group_names

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.object.armature_add(enter_editmode=True)
rig = bpy.context.object
rig.data.edit_bones[0].name = "Arm"
control = rig.data.edit_bones.new("Control")
control.tail = (0, 0, 1)
control.use_deform = False
bpy.ops.object.mode_set(mode='OBJECT')
bpy.ops.mesh.primitive_cube_add()
obj = bpy.context.object
mod = obj.modifiers.new("Armature", 'ARMATURE')
mod.object = rig
arm, mask, control = [obj.vertex_groups.new(name=name) for name in ("Arm", "Mask", "Control")]
for vertex, group in enumerate((arm, mask, control)):
    group.add([vertex], 1, 'REPLACE')

wm = bpy.context.window_manager
wm.show_other_vertex_groups = False
assert visible_group_names(obj, wm) == {"Arm"}
mod.use_vertex_groups = False
assert visible_group_names(obj, wm) == set()
mod.use_vertex_groups = True
wm.show_bone_vertex_groups = False
assert visible_group_names(obj, wm) == set()
wm.show_other_vertex_groups = True
assert visible_group_names(obj, wm) == {"Mask", "Control"}
wm.show_bone_vertex_groups = True

obj.vertex_groups.active_index = arm.index
arm.select = control.select = True
assert not arm.lock_weight
bpy.ops.object.mode_set(mode='EDIT')
bpy.ops.mesh.select_all(action='DESELECT')
assert bpy.ops.object.vertex_group_list_action(action='select') == {'FINISHED'}
bpy.ops.object.mode_set(mode='OBJECT')
assert [v.index for v in obj.data.vertices if v.select] == [0, 2]
control.lock_weight = True
assert bpy.ops.object.vertex_group_list_action(action='remove') == {'FINISHED'}
assert list(obj.vertex_groups.keys()) == ["Mask", "Control"]
assert control.select and control.lock_weight
