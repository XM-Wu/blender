# SPDX-License-Identifier: GPL-2.0-or-later
import json
import tempfile
from pathlib import Path

import bpy
from mathutils import Quaternion


def make_rig(name, root_name, tip_name, roll):
    bpy.ops.object.armature_add(enter_editmode=True)
    obj = bpy.context.object
    obj.name = name
    bones = obj.data.edit_bones
    root = bones[0]
    root.name, root.roll = root_name, roll
    tip = bones.new(tip_name)
    tip.head, tip.tail, tip.parent = root.tail, (1, 0, 2), root
    bpy.ops.object.mode_set(mode='OBJECT')
    return obj


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
source = make_rig("Source", "Hip", "Arm", .2)
target = make_rig("Target", "Body", "Hand", -.5)
root, tip = source.pose.bones["Hip"], source.pose.bones["Arm"]
for frame, factor in ((1, 0.), (4, 1.)):
    root.location = (.3 * factor, .2 * factor, 0.)
    tip.rotation_quaternion = Quaternion((0, 1, 0), .64 * factor)
    root.keyframe_insert(data_path="location", frame=frame)
    tip.keyframe_insert(data_path="rotation_quaternion", frame=frame)
scene.frame_set(2)
target.pose.bones["Body"].keyframe_insert(data_path="location", frame=1)
original = target.animation_data.action
with tempfile.TemporaryDirectory() as tmp:
    mapping = Path(tmp) / "map.json"
    mapping.write_text(json.dumps({"Hip": "Body", "Arm": "Hand"}))
    assert bpy.ops.xbone.retarget_action(source=source.name, bone_map=str(mapping), root="Hip", scale=.5) == {'FINISHED'}
    result = target.animation_data.action
    assert result != original and original.use_fake_user
    assert not any(b.constraints for b in target.pose.bones)
    assert len(bpy.data.objects) == 2
    assert scene.frame_current == 2 and tuple(result.frame_range) == (1., 4.)
    for frame in range(1, 5):
        scene.frame_set(frame)
        expected_pos = (source.pose.bones["Hip"].head - source.data.bones["Hip"].head_local) * .5
        assert (target.pose.bones["Body"].head - target.data.bones["Body"].head_local - expected_pos).length < 1.e-5
        expected_rot = (tip.matrix.to_quaternion() @ tip.bone.matrix_local.to_quaternion().inverted()
                        @ target.data.bones["Hand"].matrix_local.to_quaternion())
        assert abs(expected_rot.dot(target.pose.bones["Hand"].matrix.to_quaternion())) > .99999
    path = str(Path(tmp) / "retarget.blend")
    result_name = result.name
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    assert bpy.data.objects["Target"].animation_data.action.name == result_name
print("PASS: retarget operator, dissimilar rest rolls, JSON mapping, scaled translation and Action persistence")

from xbone_rigging.animation_manager import action_slots, sync_list

scene = bpy.context.scene
target = bpy.data.objects["Target"]
source = bpy.data.objects["Source"]
ad = target.animation_data
original = ad.action
original_slot = ad.action_slot
track = ad.nla_tracks.new()
track.strips.new("Original NLA", 8, original)
track.mute = True
scene.frame_set(17, subframe=.25)
scene.use_preview_range = True
scene.frame_preview_start, scene.frame_preview_end = 5, 23
area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
area.type = 'ANIMATION_MANAGER'
assert isinstance(area.spaces.active, bpy.types.SpaceAnimationManager)
scene.animation_manager.target = target
bpy.context.view_layer.objects.active = source
with bpy.context.temp_override(area=area):
    choices = list(action_slots(target, scene.animation_manager))
    assert all(action != source.animation_data.action for action, slot in choices)
    action, slot = next((a, s) for a, s in choices if a != original)
    assert bpy.ops.anim_manager.select_action(action_uid=action.session_uid, slot_handle=slot.handle) == {'FINISHED'}
    assert ad.action == action and ad.action_slot == slot and not ad.use_nla
    assert (scene.frame_preview_start, scene.frame_preview_end) == tuple(action.frame_range)
    hand = target.pose.bones["Hand"]
    hand.scale.x = .8
    assert bpy.ops.anim_manager.select_action() == {'FINISHED'}
    assert ad.action is None and not ad.use_nla and track.mute
    assert target.data.pose_position == 'POSE' and abs(hand.scale.x - 1.) < 1e-6
    hand.scale.x = .6
    scene.frame_set(11)
    assert bpy.ops.anim_manager.select_action() == {'FINISHED'}
    assert abs(hand.scale.x - .6) < 1e-6 and scene.frame_current == 11
    cache = sync_list(bpy.context, target)
    assert cache.index == 0 and cache.rows[0].action_uid == 0
    cache.index = next(i for i, row in enumerate(cache.rows) if row.action_uid == action.session_uid)
    assert ad.action == action and target.data.pose_position == 'POSE'
    cache.index = 0
    assert ad.action is None and target.data.pose_position == 'POSE' and abs(hand.scale.x - 1.) < 1e-6
    scene.frame_set(17)
    assert bpy.ops.anim_manager.new_action(name="New Test Action", end_frame=40) == {'FINISHED'}
    created = ad.action
    assert created.use_fake_user and ad.action_slot.name_display == target.name and target.data.pose_position == 'POSE'
    assert (scene.frame_preview_start, scene.frame_preview_end, scene.frame_current) == (1, 40, 1)
    assert tuple(created.frame_range) == (1, 40) and not created.layers
    target.pose.bones["Body"].keyframe_insert(data_path="location", frame=8)
    assert not created.is_empty
    assert bpy.ops.anim_manager.restore_playback() == {'FINISHED'}
    assert ad.action == original and ad.action_slot == original_slot and ad.use_nla and track.mute
    assert (scene.frame_preview_start, scene.frame_preview_end, scene.frame_current, scene.frame_subframe) == (
        5, 23, 17, .25)
    assert target.data.pose_position == 'POSE'
# Retarget from the editor with a pinned target and preview the new result immediately.
with tempfile.TemporaryDirectory() as tmp:
    mapping = Path(tmp) / "map.json"
    mapping.write_text(json.dumps({"Hip": "Body", "Arm": "Hand"}))
    with bpy.context.temp_override(area=area):
        assert bpy.ops.xbone.retarget_action(source=source.name, bone_map=str(mapping)) == {'FINISHED'}
        assert ad.action != original and not ad.use_nla and scene.animation_manager.rig == target
        assert bpy.ops.anim_manager.select_action() == {'FINISHED'}
        target.pose.bones["Hand"].location.z = .3
    saved = str(Path(tmp) / "animation_manager.blend")
    bpy.ops.wm.save_as_mainfile(filepath=saved)
    bpy.ops.wm.open_mainfile(filepath=saved)
scene = bpy.context.scene
assert any(a.type == 'ANIMATION_MANAGER' for a in bpy.context.screen.areas)
area = next(a for a in bpy.context.screen.areas if a.type == 'ANIMATION_MANAGER')
with bpy.context.temp_override(area=area):
    assert bpy.ops.anim_manager.select_action() == {'FINISHED'}
    assert abs(scene.animation_manager.target.pose.bones["Hand"].location.z - .3) < 1e-6
assert bpy.ops.anim_manager.restore_playback() == {'FINISHED'}
assert scene.animation_manager.target.animation_data.action.name == result_name
assert scene.frame_current == 17 and scene.frame_subframe == .25
print("PASS: animation editor, pinned target, filtered actions, None, NLA restoration and saved preview")

# Author from the middle of an existing clip. A sparse new Action must not retain its pose.
target = scene.animation_manager.target
source_action = target.animation_data.action
scene.frame_set(4)
body = target.pose.bones["Body"]
old_pose = body.location.copy()
assert old_pose.length > .01
area = next(a for a in bpy.context.screen.areas if a.type == 'ANIMATION_MANAGER')
with bpy.context.temp_override(area=area):
    assert bpy.ops.anim_manager.new_action(name="Independent Take", end_frame=12) == {'FINISHED'}
    take = target.animation_data.action
    assert take != source_action and scene.frame_current == 1 and body.location.length < .00001
    body.location.x = .75
    body.keyframe_insert(data_path="location", index=0, frame=1)
    assert bpy.ops.anim_manager.restore_playback() == {'FINISHED'}
    assert target.animation_data.action == source_action and scene.frame_current == 4
    assert (body.location - old_pose).length < .00001
    assert bpy.ops.anim_manager.select_action(action_uid=take.session_uid, slot_handle=take.slots[0].handle) == {'FINISHED'}
    assert scene.frame_current == 1 and scene.frame_preview_end == 12
    assert abs(body.location.x - .75) < .00001 and abs(body.location.y) < .00001
print("PASS: frame-one authoring and isolation of partial pose channels")

from xbone_rigging.retarget import support_height_offsets

# During a flight phase the lower foot changes sides. Its clearance must not
# key a one-frame spike into the translation root, including across a loop seam.
frames = [1, 2, 3, 4, 5, 6, 7]
height = support_height_offsets(frames, [.1, 0, 0, .07, .13, 0, .1],
                                [.12, .01, .01, .16, -.07, .02, .12], .0037, True)
assert height[1] == height[2] == .01 and height[5] == .02
assert .01 < height[3] < height[4] < .02 and abs(height[0]-height[-1]) < 1e-9
assert not support_height_offsets(frames, [.1]*7, [.03]*7, .0037, False).any()
print("PASS: support offsets preserve planted heights and interpolate across airborne samples")
