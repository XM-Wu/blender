# SPDX-License-Identifier: GPL-2.0-or-later
"""Bake armature-space motion samples to editable local FK Action channels."""

import json
import math
from pathlib import Path

import bpy
import numpy as np
from bpy.props import FloatProperty, StringProperty
from bpy_extras.anim_utils import action_ensure_channelbag_for_slot
from mathutils import Matrix, Vector
from . import animation_manager, bone_groups


def groza_fk_map():
    mapping = {"Root_M": "FK.body_C0", "Spine1_M": "Display.spine_C0_fk0_ctl",
               "Spine2_M": "Display.spine_C0_fk1_ctl", "Chest_M": "Display.spine_C0_fk2_ctl",
               "Neck_M": "FK.neck_C0", "Head_M": "FK.neck_C0_head"}
    for side in ("L", "R"):
        for source, target in (("Scapula", "shoulder_{}0"), ("Shoulder", "arm_{}0"),
                               ("Elbow", "arm_{}0_elbow"), ("Wrist", "arm_{}0_wrist"),
                               ("Hip", "leg_{}0"), ("Knee", "leg_{}0_knee"),
                               ("Ankle", "leg_{}0_ankle"), ("Toes", "foot_{}0_0_loc")):
            mapping[f"{source}_{side}"] = "FK." + target.format(side)
        for digit, finger in enumerate(("Index", "Middle", "Ring", "Pinky", "Thumb")):
            component = f"finger_{side}{digit}" if digit < 4 else f"thumb_{side}0"
            for joint, suffix in enumerate(("", "_0_loc", "_1_loc"), 1):
                mapping[f"{finger}Finger{joint}_{side}"] = "FK." + component + suffix
    return mapping


def support_height_offsets(frames, clearances, offsets, contact_band, cyclic):
    """Keep measured support at stance; carry its offset smoothly through flight."""
    times = np.asarray(frames, dtype=float)
    offsets = np.asarray(offsets)
    planted = np.flatnonzero(np.asarray(clearances) <= contact_band)
    if cyclic:
        planted = planted[planted < len(times) - 1]  # Duplicate end pose.
    if not len(planted):
        return np.zeros(len(times))
    knots, heights = times[planted], offsets[planted]
    if cyclic:
        period = times[-1] - times[0]
        knots = np.r_[knots[-1] - period, knots, knots[0] + period]
        heights = np.r_[heights[-1], heights, heights[0]]
    if len(knots) == 1:
        return np.full(len(times), heights[0])
    right = np.clip(np.searchsorted(knots, times, side='right'), 1, len(knots) - 1)
    t = np.clip((times - knots[right - 1]) / (knots[right] - knots[right - 1]), 0., 1.)
    return heights[right - 1] + (heights[right] - heights[right - 1]) * t**2 * (3. - 2. * t)


def bake_samples(context, target, name, mapping, rest, samples, *, root="", scale=1., support=()):
    """Input matrices share Blender armature axes and units. Frames may be fractional.

    Resolve constrained parents through the dependency graph, then key only the local channels
    of the mapped controls. Temporary constraints and objects are removed on failure as well.
    """
    if not mapping or len(set(mapping.values())) != len(mapping):
        raise ValueError("Map each target control exactly once")
    for source, dest in mapping.items():
        if source not in rest or dest not in target.pose.bones:
            raise ValueError(f"Missing mapped bone: {source} / {dest}")
        if target.pose.bones[dest].constraints:
            raise ValueError(f"Map an FK control without its own constraints: {dest}")
    if root and root not in mapping:
        raise ValueError(f"Unmapped translation root: {root}")
    animation = target.animation_data_create()
    previous, slot, nla = animation.action, animation.action_slot, animation.use_nla
    pose_position = target.data.pose_position
    controls = {s: target.pose.bones[n] for s, n in mapping.items()}
    saved = {s: b.matrix_basis.copy() for s, b in controls.items()}
    switches = {key: target[key] for side in ("L", "R") for limb in ("arm", "leg")
                if f"FK.{limb}_{side}0" in mapping.values()
                and (key := f"IK {limb}_{side}0") in target}
    helpers, constraints, tracks, frames, compat = {}, [], {}, [], {}
    result = None
    try:
        target.data.pose_position = 'POSE'
        animation.action = None
        animation.use_nla = False
        for key in switches:
            target[key] = 0.
        target.update_tag()
        for bone in controls.values():
            bone.matrix_basis = Matrix.Identity(4)
        context.view_layer.update()
        reference = {s: b.matrix.copy() for s, b in controls.items()}
        foot_rest = {s: target.pose.bones[n].head.z for s, n in support}
        clearances, offsets, local_up = [], [], []
        first_support_pose = None
        for s, bone in controls.items():
            helper = bpy.data.objects.new(".Retarget " + s, None)
            helpers[s] = helper
            context.scene.collection.objects.link(helper)
            helper.rotation_mode = 'QUATERNION'
            for kind in (('COPY_ROTATION', 'COPY_LOCATION') if s == root else ('COPY_ROTATION',)):
                con = bone.constraints.new(kind)
                constraints.append((bone, con))
                con.target, con.owner_space, con.target_space = helper, 'POSE', 'WORLD'
        correction = {s: rest[s].to_quaternion().inverted() @ reference[s].to_quaternion() for s in controls}
        for frame, pose in samples:
            if frames and frame <= frames[-1]:
                raise ValueError("Sample frames must increase")
            frames.append(frame)
            for s, helper in helpers.items():
                helper.rotation_quaternion = pose[s].to_quaternion() @ correction[s]
            if root:
                helpers[root].location = reference[root].translation + scale * (pose[root].translation - rest[root].translation)
            context.view_layer.update()
            for s, bone in controls.items():
                matrix = bone.matrix.copy()
                if s == root and support:
                    source_z = min(pose[f].translation.z - rest[f].translation.z for f, _ in support) * scale
                    target_z = min(target.pose.bones[n].head.z - foot_rest[f] for f, n in support)
                    clearances.append(source_z)
                    offsets.append(source_z - target_z)
                    # The translation controls may be rotated or scaled relative to armature space.
                    raised = matrix.copy()
                    raised.translation.z += 1.
                    raised_local = target.convert_space(pose_bone=bone, matrix=raised, from_space='POSE', to_space='LOCAL')
                    support_pose = np.array([tuple(pose[f].translation - pose[root].translation) for f, _ in support]
                                            + [(0., 0., pose[root].translation.z)])
                    if first_support_pose is None:
                        first_support_pose = support_pose
                local = target.convert_space(pose_bone=bone, matrix=matrix, from_space='POSE', to_space='LOCAL')
                loc, rot, local_scale = local.decompose()
                if s == root and support:
                    local_up.append(tuple(raised_local.translation - loc))
                tracks.setdefault(bone.path_from_id("location"), []).append(tuple(loc))
                tracks.setdefault(bone.path_from_id("scale"), []).append(tuple(local_scale))
                mode = bone.rotation_mode
                if s in compat:
                    rot.make_compatible(compat[s][0])
                if mode == 'QUATERNION':
                    prop, values = 'rotation_quaternion', rot
                elif mode == 'AXIS_ANGLE':
                    axis, angle = rot.to_axis_angle()
                    prop, values = 'rotation_axis_angle', (angle, *axis)
                else:
                    values = rot.to_euler(mode, compat[s][1]) if s in compat else rot.to_euler(mode)
                    prop = 'rotation_euler'
                compat[s] = rot, values
                tracks.setdefault(bone.path_from_id(prop), []).append(tuple(values))
        if not frames:
            raise ValueError("Source action has no samples")
        if clearances:
            height = max(abs(rest[root].translation.z - rest[f].translation.z) for f, _ in support)
            cyclic = len(frames) > 1 and np.allclose(first_support_pose, support_pose, atol=max(1e-6, height*1e-4), rtol=0.)
            correction = support_height_offsets(frames, clearances, offsets, height * scale * .004, cyclic)
            key = controls[root].path_from_id("location")
            tracks[key] = np.asarray(tracks[key]) + correction[:, None] * np.asarray(local_up)
        result = bpy.data.actions.new(name)
        action_slot = result.slots.new('OBJECT', target.name)
        bag = action_ensure_channelbag_for_slot(result, action_slot)
        for key in switches:
            curve = bag.fcurves.new(f'["{key}"]', index=0)
            curve.keyframe_points.insert(frames[0], 0.)
        linear = bpy.types.Keyframe.bl_rna.properties["interpolation"].enum_items['LINEAR'].value
        for path, rows in tracks.items():
            for index, values in enumerate(zip(*rows)):
                curve = bag.fcurves.new(path, index=index)
                keys = curve.keyframe_points
                constant = max(values) - min(values) < 1.e-7
                times = frames[:1] if constant else frames
                keys.add(len(times))
                keys.foreach_set("co", np.column_stack((times, values[:len(times)])).astype(np.float32).ravel())
                keys.foreach_set("interpolation", np.full(len(times), linear, dtype=np.int32))
                curve.update()
        result.use_frame_range = True
        result.frame_start, result.frame_end = frames[0], frames[-1]
        result.use_fake_user = True
        return result
    except Exception:
        if result:
            bpy.data.actions.remove(result)
        raise
    finally:
        for bone, con in constraints:
            bone.constraints.remove(con)
        for helper in helpers.values():
            bpy.data.objects.remove(helper, do_unlink=True)
        for s, matrix in saved.items():
            controls[s].matrix_basis = matrix
        for key, value in switches.items():
            target[key] = value
        target.update_tag()
        animation.action = previous
        if previous and slot:
            animation.action_slot = slot
        animation.use_nla = nla
        target.data.pose_position = pose_position
        context.view_layer.update()


class XBONE_OT_retarget_action(bpy.types.Operator):
    bl_idname = "xbone.retarget_action"
    bl_label = "Retarget Action"
    bl_description = "Bake the source armature's active action to target FK controls"
    bl_options = {'UNDO'}

    source: StringProperty(name="Source Armature")
    bone_map: StringProperty(name="Bone Map (JSON)", subtype='FILE_PATH',
                             description="Optional object mapping source bone names to target FK control names")
    root: StringProperty(name="Source Translation Root")
    scale: FloatProperty(name="Translation Scale", default=1., min=.0001)

    @classmethod
    def poll(cls, context):
        return bool(animation_manager.can_change(animation_manager.target_rig(context)))

    def draw(self, context):
        self.layout.prop_search(self, "source", context.scene, "objects")
        self.layout.prop(self, "bone_map")
        src = context.scene.objects.get(self.source)
        if src and src.type == 'ARMATURE':
            self.layout.prop_search(self, "root", src.data, "bones")
        else:
            self.layout.prop(self, "root")
        self.layout.prop(self, "scale")

    def invoke(self, context, event):
        target = animation_manager.target_rig(context)
        objects = [o for o in context.selected_objects if o.type == 'ARMATURE' and o != target]
        if len(objects) == 1:
            self.source = objects[0].name
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        target = animation_manager.target_rig(context)
        src = context.scene.objects.get(self.source)
        if not src or src == target or src.type != 'ARMATURE' or not src.animation_data or not src.animation_data.action:
            self.report({'ERROR'}, "Choose another armature with an active action")
            return {'CANCELLED'}
        scene = context.scene
        current = scene.frame_current, scene.frame_subframe
        try:
            if self.bone_map:
                mapping = json.loads(Path(bpy.path.abspath(self.bone_map)).read_text(encoding='utf-8-sig'))
                if not isinstance(mapping, dict) or not all(isinstance(k, str) and isinstance(v, str)
                                                            for k, v in mapping.items()):
                    raise ValueError("Expected a JSON object mapping source names to target names")
            elif 'Root_M' in src.data.bones and 'FK.body_C0' in target.pose.bones:
                mapping = {s: t for s, t in groza_fk_map().items() if s in src.data.bones and t in target.pose.bones}
            else:
                def suitable(bone):
                    if bone.constraints:
                        return False
                    if target.get("rigging_role") != 'RIG':
                        return True
                    return any(c.name in bone_groups.CONTROL_COLLECTIONS or c.get(bone_groups.CONTROL_GATE)
                               for c in bone.bone.collections)

                mapping = {b.name: b.name for b in src.data.bones if b.name in target.pose.bones
                           and suitable(target.pose.bones[b.name])}
            action = src.animation_data.action
            if not mapping or any(s not in src.data.bones for s in mapping):
                raise ValueError("No valid source mapping; supply a bone map")
            start, end = action.frame_range
            scene.frame_set(math.floor(start), subframe=start - math.floor(start))
            target_inverse = target.matrix_world.inverted_safe()
            basis = target_inverse @ src.matrix_world
            rest = {s: basis @ src.data.bones[s].matrix_local for s in mapping}
            samples = []
            for frame in sorted({start, end, *range(math.ceil(start), math.floor(end) + 1)}):
                scene.frame_set(math.floor(frame), subframe=frame - math.floor(frame))
                basis = target_inverse @ src.matrix_world
                samples.append((frame, {s: basis @ src.pose.bones[s].matrix for s in mapping}))
            scene.frame_set(current[0], subframe=current[1])
            result = bake_samples(context, target, target.name + " · " + action.name, mapping, rest, samples,
                                  root=self.root or ("Root_M" if "Root_M" in mapping else ""), scale=self.scale)
            ad = target.animation_data
            if ad.action:
                ad.action.use_fake_user = True
            if context.area and context.area.type == 'ANIMATION_MANAGER':
                animation_manager.preview(scene, target, result, result.slots[0])
                current = scene.frame_current, scene.frame_subframe
            else:
                ad.action = result
                ad.action_slot = result.slots[0]
            self.report({'INFO'}, result.name)
        except (ValueError, KeyError, RuntimeError, OSError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        finally:
            scene.frame_set(current[0], subframe=current[1])
        return {'FINISHED'}
