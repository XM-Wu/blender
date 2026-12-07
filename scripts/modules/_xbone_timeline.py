# SPDX-License-Identifier: GPL-2.0-or-later
"""Store XBone's evaluated pose as an editable, independently removable bone action."""

import bpy
import numpy as np
from bpy_extras.anim_utils import action_ensure_channelbag_for_slot
from mathutils import Matrix


def constraints(rig, target):
    if target:
        for bone in rig.pose.bones:
            for con in bone.constraints:
                if con.type == 'COPY_TRANSFORMS' and con.target == target:
                    yield bone, con


def suspend_bake(preview):
    preview.active_bake_constraints = [con for _, con in constraints(
        preview.rig, preview.rig.xbone_dynamics.baked_target) if not con.mute]
    for con in preview.active_bake_constraints:
        con.mute = True


def restore_bake(preview):
    for con in getattr(preview, "active_bake_constraints", ()):
        try:
            con.mute = False
        except ReferenceError:
            pass


def update_bake_mutes(rig, disabled):
    cfg = rig.xbone_dynamics
    previously_muted = cfg.get("_chain_toggle_mutes", {})
    muted = {}
    for bone, con in constraints(rig, cfg.baked_target):
        if bone.name in disabled:
            if not con.mute or bone.name in previously_muted:
                con.mute = True
                muted[bone.name] = True
        elif bone.name in previously_muted:
            con.mute = False
    cfg["_chain_toggle_mutes"] = muted


def remove_target(rig, target):
    for bone, con in list(constraints(rig, target)):
        con.driver_remove("influence")
        bone.constraints.remove(con)
    if rig.xbone_dynamics.baked_target == target:
        rig.xbone_dynamics.baked_target = None
        if "_chain_toggle_mutes" in rig.xbone_dynamics:
            del rig.xbone_dynamics["_chain_toggle_mutes"]
    # Duplicating a character can leave both rigs bound to the same baked target.
    if target.users > len(target.users_collection):
        return
    data = target.data
    bpy.data.objects.remove(target, do_unlink=True)
    if not data.users:
        bpy.data.armatures.remove(data)


def _bones(context, target, names, origins, lengths, sheared):
    layer = context.view_layer
    original = layer.objects.active
    mode = original.mode
    selected = list(context.selected_objects)
    parents = {}
    try:
        if mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        for obj in selected:
            obj.select_set(False)
        layer.objects.active = target
        target.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        bones = target.data.edit_bones
        for i, name in enumerate(names):
            bone = bones.new(name)
            bone.head = origins[i]
            bone.tail = origins[i] + (0., max(.001, lengths[i]), 0.)
        for i in np.flatnonzero(sheared):
            bone = bones[names[i]]
            parent = bones.new("XBone Affine Basis")
            parent.head, parent.tail = bone.head.copy(), bone.tail.copy()
            parent.use_deform = False
            bone.parent = parent
            parents[i] = parent.name
    finally:
        if target.mode == 'EDIT':
            bpy.ops.object.mode_set(mode='OBJECT')
        target.select_set(False)
        layer.objects.active = original
        for obj in selected:
            obj.select_set(True)
        if original.mode != mode:
            bpy.ops.object.mode_set(mode=mode)
    return parents


def _key_channels(bag, bone, prop, frames, values):
    linear = bpy.types.Keyframe.bl_rna.properties["interpolation"].enum_items["LINEAR"].value
    interpolation = np.full(len(frames), linear, dtype=np.int32)
    for axis, column in enumerate(values.T):
        curve = bag.fcurves.new(bone.path_from_id(prop), index=axis, group_name=bone.name)
        keys = curve.keyframe_points
        keys.add(len(frames))
        keys.foreach_set("co", np.column_stack((frames, column)).astype(np.float32).ravel())
        keys.foreach_set("interpolation", interpolation)
        curve.update()


def _quaternions(rotations):
    values = np.array([tuple(Matrix(m).to_quaternion()) for m in rotations])
    for i in range(1, len(values)):
        if values[i - 1] @ values[i] < 0:
            values[i] *= -1
    return values


def write_action(context, rig, names, poses, frames):
    old = rig.xbone_dynamics.baked_target
    arm = bpy.data.armatures.new(rig.name + " Dynamics Bake")
    target = bpy.data.objects.new(arm.name, arm)
    context.scene.collection.objects.link(target)
    action = None
    try:
        bases = poses[:, :, :3, :3]
        gram = bases.swapaxes(-1, -2) @ bases
        diagonal = gram.diagonal(axis1=-2, axis2=-1)
        pairs = ((0, 1), (1, 2), (0, 2))
        sheared = np.any([np.any(np.abs(gram[:, :, a, b]) > 1e-6 *
                                np.sqrt(diagonal[:, :, a] * diagonal[:, :, b]), axis=0) for a, b in pairs], axis=0)
        origins = np.array([rig.data.bones[n].head_local[:] for n in names])
        lengths = [rig.data.bones[n].length for n in names]
        parents = _bones(context, target, names, origins, lengths, sheared)
        target.matrix_world = rig.matrix_world.copy()
        arm.display_type = 'STICK'
        anim = target.animation_data_create()
        action = bpy.data.actions.new(rig.name + " Dynamics Bake")
        slot = action.slots.new('OBJECT', target.name)
        anim.action, anim.action_slot = action, slot
        bag = action_ensure_channelbag_for_slot(action, slot)
        for i, name in enumerate(names):
            bone = target.pose.bones[name]
            carrier = bone
            if i in parents:
                # Two ordinary TRS bones can represent even a sheared elastic link.
                u, scales, vt = np.linalg.svd(bases[:, i])
                a, b = np.sign(np.linalg.det(u)), np.sign(np.linalg.det(vt))
                u[:, :, -1] *= a[:, None]
                vt[:, -1, :] *= b[:, None]
                scales[:, -1] *= a * b
                carrier = target.pose.bones[parents[i]]
                q = _quaternions(u)
                _key_channels(bag, bone, "rotation_quaternion", frames, _quaternions(vt))
            else:
                trs = [Matrix(m).decompose() for m in poses[:, i]]
                scales = np.array([s[:] for _, _, s in trs])
                q = np.array([r[:] for _, r, _ in trs])
                for j in range(1, len(q)):
                    if q[j - 1] @ q[j] < 0:
                        q[j] *= -1
            _key_channels(bag, carrier, "location", frames, poses[:, i, :3, 3] - origins[i])
            _key_channels(bag, carrier, "rotation_quaternion", frames, q)
            _key_channels(bag, carrier, "scale", frames, scales)
            con = rig.pose.bones[name].constraints.new('COPY_TRANSFORMS')
            con.name = "XBone Timeline Bake"
            con.target, con.subtarget = target, name
            con.owner_space = con.target_space = 'POSE'
            con.driver_add("influence").driver.expression = f"({frames[0]} <= frame) * (frame <= {frames[-1]})"
        target.hide_set(True)
        target.hide_render = True
        if old:
            remove_target(rig, old)
        rig.xbone_dynamics.baked_target = target
        # An animator can continue to use a take after clearing or replacing its binding.
        action.use_fake_user = True
        return action
    except Exception:
        remove_target(rig, target)
        if action and not action.users:
            bpy.data.actions.remove(action)
        raise
