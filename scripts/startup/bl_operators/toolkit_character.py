# SPDX-License-Identifier: GPL-2.0-or-later

import json
import math
import uuid

import bpy
from bpy.props import EnumProperty, StringProperty
from bpy.types import Operator, Panel
from bpy_extras.anim_utils import animdata_get_channelbag_for_assigned_slot
from mathutils import Euler, Matrix, Quaternion, Vector


PREFIX = "_xb_anim_"
ROTATIONS = {'QUATERNION': 'rotation_quaternion', 'AXIS_ANGLE': 'rotation_axis_angle'}


def custom_values(bone):
    return {k: v for k, v in bone.items()
            if not k.startswith(PREFIX) and type(v) in (bool, int, float)}


def pose_state(bone):
    rotation = ROTATIONS.get(bone.rotation_mode, 'rotation_euler')
    return {k: list(getattr(bone, k)) for k in ('location', rotation, 'scale')}


def convert_rotation(state, mode, bone):
    if mode == bone.rotation_mode:
        return
    if mode == 'QUATERNION':
        rotation = Quaternion(state.pop('rotation_quaternion'))
    elif mode == 'AXIS_ANGLE':
        angle, *axis = state.pop('rotation_axis_angle')
        rotation = Quaternion(axis, angle)
    else:
        rotation = Euler(state.pop('rotation_euler'), mode).to_quaternion()
    if bone.rotation_mode == 'QUATERNION':
        rotation.make_compatible(bone.rotation_quaternion)
        state['rotation_quaternion'] = rotation
    elif bone.rotation_mode == 'AXIS_ANGLE':
        axis, angle = rotation.to_axis_angle()
        state['rotation_axis_angle'] = [angle, *axis]
    else:
        state['rotation_euler'] = rotation.to_euler(bone.rotation_mode, bone.rotation_euler)


def counterpart(obj, bone):
    token = bone.get(PREFIX + "opposite")
    if token:
        for candidate in obj.pose.bones:
            if candidate != bone and candidate.get(PREFIX + "id") == token:
                return candidate
    name = bpy.utils.flip_name(bone.name)
    return obj.pose.bones.get(name) if name != bone.name else None


def channel_locks(bone, path):
    if path == 'location':
        return bone.lock_location
    if path == 'scale':
        return bone.lock_scale
    if path in {'rotation_quaternion', 'rotation_axis_angle'}:
        return (bone.lock_rotation_w, *bone.lock_rotation) if bone.lock_rotations_4d else (False,) * 4
    return bone.lock_rotation


def assign_state(bone, state, props, frame=None):
    for path, values in state.items():
        if path.startswith('rotation') and path != ROTATIONS.get(bone.rotation_mode, 'rotation_euler'):
            continue
        locks = channel_locks(bone, path)
        dst = getattr(bone, path)
        for i, value in enumerate(values):
            if not locks[i]:
                dst[i] = value
                if frame is not None:
                    bone.keyframe_insert(data_path=path, index=i, frame=frame, group=bone.name)
    for name, value in props.items():
        if name in custom_values(bone):
            bone[name] = type(bone[name])(value)
            if frame is not None:
                bone.keyframe_insert(data_path='["' + bpy.utils.escape_identifier(name) + '"]',
                                     frame=frame, group=bone.name)


def mirror_sample(src, dst):
    return mirror_values(pose_state(src), src.rotation_mode, src.bone.matrix_local.to_quaternion(),
                         custom_values(src), src.get(PREFIX + "negate", "").split(","), dst)


def mirror_values(values, mode, rest, props, negate, dst):
    # Reflect local motion through armature rest axes, including differently rolled target bones.
    rest_src = rest.to_matrix()
    rest_dst = dst.bone.matrix_local.to_quaternion().to_matrix()
    change = rest_dst.transposed() @ Matrix.Diagonal((-1, 1, 1)) @ rest_src
    if mode == 'QUATERNION':
        source_rotation = Quaternion(values['rotation_quaternion']).normalized().to_matrix()
    elif mode == 'AXIS_ANGLE':
        angle, *axis = values['rotation_axis_angle']
        source_rotation = Quaternion(axis, angle).to_matrix()
    else:
        source_rotation = Euler(values['rotation_euler'], mode).to_matrix()
    rotation = (change @ source_rotation @ change.transposed()).to_quaternion()
    state = {'location': list(change @ Vector(values['location'])),
             'scale': [sum(change[i][j] ** 2 * values['scale'][j] for j in range(3)) for i in range(3)]}
    if dst.rotation_mode == 'QUATERNION':
        rotation.make_compatible(dst.rotation_quaternion)
        state['rotation_quaternion'] = list(rotation)
    elif dst.rotation_mode == 'AXIS_ANGLE':
        axis, angle = rotation.to_axis_angle()
        state['rotation_axis_angle'] = [angle, *axis]
    else:
        state['rotation_euler'] = list(rotation.to_euler(dst.rotation_mode, dst.rotation_euler))
    props = {k: (-v if k in negate else v) for k, v in props.items()}
    return state, props


class POSE_OT_toolkit_rig(Operator):
    bl_idname = "pose.toolkit_rig"
    bl_label = "Character Tools"
    bl_options = {'REGISTER', 'UNDO'}

    action: EnumProperty(items=[(k, label, "") for k, label in (
        ('SAVE', "Capture Default",), ('RESET', "Restore Default"), ('PAIR', "Pair Bones"),
        ('OPPOSITE', "Select Opposite"), ('MIRROR', "Mirror Pose"),
        ('TO_ACTIVE', "Mirror to Active"), ('ALL', "Mirror Animation"))])
    negate: StringProperty(name="Negate Custom Properties", description="Comma-separated property names for this pair")

    @classmethod
    def poll(cls, context):
        return context.mode == 'POSE' and bool(context.selected_pose_bones)

    def invoke(self, context, event):
        if self.action == 'PAIR':
            return context.window_manager.invoke_props_dialog(self)
        return self.execute(context)

    def draw(self, context):
        self.layout.prop(self, "negate")

    def execute(self, context):
        obj = context.object
        bones = list(context.selected_pose_bones)
        if self.action == 'SAVE':
            for b in bones:
                b[PREFIX + "default"] = json.dumps([pose_state(b), custom_values(b), b.rotation_mode])
            return {'FINISHED'}
        if self.action == 'RESET':
            count = 0
            for b in bones:
                if PREFIX + "default" in b:
                    state, props, mode = json.loads(b[PREFIX + "default"])
                    convert_rotation(state, mode, b)
                    assign_state(b, state, props, context.scene.frame_current + context.scene.frame_subframe
                                 if context.scene.tool_settings.use_keyframe_insert_auto else None)
                    count += 1
            if not count:
                self.report({'WARNING'}, "Capture a default on the selected bones first")
                return {'CANCELLED'}
            return {'FINISHED'}
        if self.action == 'PAIR':
            if len(bones) != 2:
                self.report({'WARNING'}, "Select exactly two bones")
                return {'CANCELLED'}
            for b in bones:
                previous = counterpart(obj, b)
                if previous and previous.get(PREFIX + "opposite") == b.get(PREFIX + "id") and PREFIX + "opposite" in previous:
                    del previous[PREFIX + "opposite"]
                b[PREFIX + "id"] = uuid.uuid4().hex
            for b, other in zip(bones, reversed(bones)):
                b[PREFIX + "opposite"] = other[PREFIX + "id"]
                b[PREFIX + "negate"] = ",".join(k.strip() for k in self.negate.split(","))
            return {'FINISHED'}
        pairs = [(b, counterpart(obj, b)) for b in bones]
        pairs = [(b, other) for b, other in pairs if other]
        if self.action == 'TO_ACTIVE':
            active = context.active_pose_bone
            pairs = [(b, other) for b, other in pairs if other == active]
        if not pairs:
            self.report({'WARNING'}, "Select a mapped source bone (and the active target for one-way mirror)")
            return {'CANCELLED'}
        if self.action == 'OPPOSITE':
            for b in bones:
                b.select = False
            for _, other in pairs:
                other.select = True
            obj.data.bones.active = pairs[-1][1].bone
            return {'FINISHED'}
        if self.action != 'ALL':
            samples = [(dst, *mirror_sample(src, dst)) for src, dst in pairs]
            for dst, state, props in samples:
                assign_state(dst, state, props, context.scene.frame_current + context.scene.frame_subframe
                             if context.scene.tool_settings.use_keyframe_insert_auto else None)
            return {'FINISHED'}
        bag = animdata_get_channelbag_for_assigned_slot(obj.animation_data)
        if not bag or obj.animation_data.use_tweak_mode:
            self.report({'WARNING'}, "Use an assigned Action outside NLA tweak mode")
            return {'CANCELLED'}
        scene = context.scene
        original = scene.frame_current, scene.frame_subframe
        schedule = {}
        clean = []
        for src, dst in pairs:
            prefix = src.path_from_id()
            paths = {src.path_from_id(k): k for k in pose_state(src)}
            props = {prefix + '["' + bpy.utils.escape_identifier(k) + '"]': k for k in custom_values(src)}
            sources = [fc for fc in bag.fcurves if fc.data_path in (paths | props) and fc.keyframe_points]
            times = {k.co.x for fc in sources for k in fc.keyframe_points}
            if not times:
                continue
            attrs = {paths[fc.data_path] for fc in sources if fc.data_path in paths}
            if any(k.startswith('rotation') for k in attrs):
                attrs.add(ROTATIONS.get(dst.rotation_mode, 'rotation_euler'))
            custom = {props[fc.data_path] for fc in sources if fc.data_path in props}
            destinations = {dst.path_from_id(k): channel_locks(dst, k) for k in attrs if k in pose_state(dst)}
            destinations.update({dst.path_from_id() + '["' + bpy.utils.escape_identifier(k) + '"]': (False,)
                                 for k in custom if k in custom_values(dst)})
            for fc in bag.fcurves:
                if fc.data_path in destinations:
                    if destinations[fc.data_path][fc.array_index]:
                        continue
                    if fc.lock or fc.sampled_points or fc.modifiers:
                        self.report({'WARNING'}, "Destination channel locked, sampled or modified: " + fc.data_path)
                        return {'CANCELLED'}
                    clean.append((fc, min(times), max(times), times))
            for t in times:
                schedule.setdefault(t, []).append((src, dst, attrs, custom))
        if not schedule:
            self.report({'WARNING'}, "No source keys found")
            return {'CANCELLED'}
        samples = []
        previous = {}
        try:
            for t, pairs_at_time in sorted(schedule.items()):
                scene.frame_set(math.floor(t), subframe=t % 1)
                for src, dst, attrs, custom in pairs_at_time:
                    state, props = mirror_sample(src, dst)
                    if dst.rotation_mode == 'QUATERNION':
                        rot = Quaternion(state['rotation_quaternion'])
                        if dst.name in previous:
                            rot.make_compatible(previous[dst.name])
                        state['rotation_quaternion'] = list(rot)
                        previous[dst.name] = rot
                    elif 'rotation_euler' in state:
                        rot = Euler(state['rotation_euler'], dst.rotation_mode)
                        if dst.name in previous:
                            rot.make_compatible(previous[dst.name])
                        state['rotation_euler'] = list(rot)
                        previous[dst.name] = rot
                    samples.append((t, dst, {k: v for k, v in state.items() if k in attrs},
                                    {k: v for k, v in props.items() if k in custom}))
            for fc, lo, hi, times in clean:
                for i in reversed(range(len(fc.keyframe_points))):
                    t = fc.keyframe_points[i].co.x
                    if lo <= t <= hi and t not in times:
                        fc.keyframe_points.remove(fc.keyframe_points[i], fast=True)
                fc.update()
            for t, dst, state, props in samples:
                assign_state(dst, state, props, t)
        finally:
            scene.frame_set(original[0], subframe=original[1])
        return {'FINISHED'}


def extract_key(key):
    return (list(key.co), list(key.handle_left), list(key.handle_right), key.interpolation,
            key.handle_left_type, key.handle_right_type, key.type, key.easing, key.amplitude, key.back, key.period)


def paste_key(fc, data, offset):
    co, left, right, interp, lt, rt, kind, easing, amplitude, back, period = data
    key = fc.keyframe_points.insert(co[0] + offset, co[1], options={'FAST'})
    key.interpolation, key.type, key.easing = interp, kind, easing
    key.amplitude, key.back, key.period = amplitude, back, period
    key.handle_left_type, key.handle_right_type = lt, rt
    key.handle_left, key.handle_right = (left[0] + offset, left[1]), (right[0] + offset, right[1])


def mirrored_clip(obj, source, channels, selected, missing):
    result = []
    for name, (other, mode, rest, base, negate) in source.items():
        same = obj.pose.bones.get(name)
        dst = counterpart(obj, same) if same else None
        dst = dst or obj.pose.bones.get(other)
        # One selected bone retargets a single-bone clip, unless it is the copied
        # bone itself (still selected after Copy Clip): that pastes to its opposite.
        if len(source) == 1 and len(selected) == 1 and selected[0].name != name:
            dst = selected[0]
        if not dst:
            missing.append(name)
            continue
        keyed = [(suffix, index, keys) for src, suffix, index, keys in channels if src == name]
        by_channel = {}
        previous_rotation = None
        for t, values, customs in base:
            converted, mirrored = mirror_values(values, mode, Quaternion(rest), customs, negate, dst)
            rotation_path = ROTATIONS.get(dst.rotation_mode, 'rotation_euler')
            if rotation_path == 'rotation_quaternion':
                rot = Quaternion(converted[rotation_path])
                if previous_rotation is not None:
                    rot.make_compatible(previous_rotation)
                previous_rotation = rot
                converted[rotation_path] = list(rot)
            elif rotation_path == 'rotation_euler':
                rot = Euler(converted[rotation_path], dst.rotation_mode)
                if previous_rotation is not None:
                    rot.make_compatible(previous_rotation)
                previous_rotation = rot
                converted[rotation_path] = list(rot)
            for path, values_out in converted.items():
                if not any(s == '.' + path or (s.startswith('.rotation_') and path.startswith('rotation_'))
                           for s, _, _ in keyed):
                    continue
                for index, v in enumerate(values_out):
                    by_channel.setdefault(('.' + path, index), []).append((t, v))
            for k, v in mirrored.items():
                suffix = '["' + bpy.utils.escape_identifier(k) + '"]'
                if any(s == suffix for s, _, _ in keyed):
                    by_channel.setdefault((suffix, 0), []).append((t, v))
        for (suffix, index), points in by_channel.items():
            keys = [[co, co, co, 'LINEAR', 'AUTO_CLAMPED', 'AUTO_CLAMPED', 'KEYFRAME', 'AUTO', 0, 0, 0]
                    for co in points]
            result.append((dst.name, suffix, index, keys))
    return result


class POSE_OT_toolkit_clip(Operator):
    bl_idname = "pose.toolkit_clip"
    bl_label = "Animation Clipboard"
    bl_options = {'REGISTER', 'UNDO'}
    mode: EnumProperty(items=[(k, k.title(), "") for k in ('COPY', 'INSERT', 'REPLACE', 'MIRROR')])

    @classmethod
    def poll(cls, context):
        return context.mode == 'POSE' and context.object is not None

    def execute(self, context):
        obj, scene, wm = context.object, context.scene, context.window_manager
        bag = animdata_get_channelbag_for_assigned_slot(obj.animation_data)
        if obj.animation_data and obj.animation_data.use_tweak_mode:
            self.report({'WARNING'}, "Exit NLA tweak mode first")
            return {'CANCELLED'}
        if self.mode == 'COPY':
            channels = []
            mirror_data = {}
            for b in context.selected_pose_bones or ():
                prefix = b.path_from_id()
                keyed = []
                times = set()
                for fc in bag.fcurves if bag else ():
                    suffix = fc.data_path.removeprefix(prefix)
                    if suffix == fc.data_path or not suffix.startswith(('.', '[')):
                        continue
                    keys = [extract_key(k) for k in fc.keyframe_points if not scene.use_preview_range
                            or scene.frame_preview_start <= k.co.x <= scene.frame_preview_end]
                    if keys:
                        channels.append((b.name, suffix, fc.array_index, keys))
                        keyed.append((suffix, fc))
                        times.update(k[0][0] for k in keys)
                if times:
                    snapshots = []
                    for t in sorted(times):
                        state, customs = pose_state(b), custom_values(b)
                        custom_paths = {'["' + bpy.utils.escape_identifier(k) + '"]': k for k in customs}
                        for suffix, fc in keyed:
                            if suffix.startswith('.') and suffix[1:] in state:
                                state[suffix[1:]][fc.array_index] = fc.evaluate(t)
                            elif suffix in custom_paths:
                                customs[custom_paths[suffix]] = fc.evaluate(t)
                        snapshots.append((t, state, customs))
                    other = counterpart(obj, b)
                    mirror_data[b.name] = (other.name if other else bpy.utils.flip_name(b.name), b.rotation_mode,
                                           list(b.bone.matrix_local.to_quaternion()), snapshots,
                                           b.get(PREFIX + "negate", "").split(","))
            if not channels:
                self.report({'WARNING'}, "No keys on the selected bones in the copy range")
                return {'CANCELLED'}
            wm[PREFIX + 'clip'] = json.dumps(channels)
            wm[PREFIX + 'mirror_clip'] = json.dumps(mirror_data)
            return {'FINISHED'}
        if PREFIX + 'clip' not in wm:
            self.report({'WARNING'}, "Copy an animation clip first")
            return {'CANCELLED'}
        channels = json.loads(wm[PREFIX + 'clip'])
        start = min(keys[0][0][0] for _, _, _, keys in channels)
        end = max(keys[-1][0][0] for _, _, _, keys in channels)
        target = scene.frame_current + scene.frame_subframe
        missing, ready = [], []
        selected = context.selected_pose_bones or []
        if self.mode == 'MIRROR':
            source = json.loads(wm.get(PREFIX + 'mirror_clip', '{}'))
            channels = mirrored_clip(obj, source, channels, selected, missing)
            if not channels:
                self.report({'WARNING'}, "No mapped mirror destination for this clip")
                return {'CANCELLED'}
        remap_one = self.mode != 'MIRROR' and len(selected) == 1 and len({name for name, *_ in channels}) == 1
        for name, suffix, index, keys in channels:
            bone = selected[0] if remap_one else obj.pose.bones.get(name)
            path = bone.path_from_id() + suffix if bone else ''
            try:
                value = obj.path_resolve(path)
                if hasattr(value, '__len__'):
                    if index >= len(value) or not isinstance(value[index], (bool, int, float)):
                        raise ValueError()
                elif index != 0 or not isinstance(value, (bool, int, float)):
                    raise ValueError()
            except (ValueError, IndexError, TypeError):
                missing.append(name + suffix)
                continue
            fc = bag.fcurves.find(path, index=index) if bag else None
            if fc and (fc.lock or len(fc.sampled_points)):
                missing.append(name + suffix)
                continue
            ready.append((bone, path, index, keys))
        if missing:
            self.report({'WARNING'}, "Skipped channels: " + ", ".join(dict.fromkeys(missing)))
        if not ready:
            return {'CANCELLED'}
        adt = obj.animation_data_create()
        if not adt.action:
            adt.action = bpy.data.actions.new(obj.name + " Action")
        for bone, path, index, keys in ready:
            fc = adt.action.fcurve_ensure_for_datablock(obj, data_path=path, index=index, group_name=bone.name)
            if self.mode == 'INSERT':
                for key in reversed(fc.keyframe_points):
                    if key.co.x >= target:
                        key.co_ui = (key.co.x + end - start + 1, key.co.y)
            else:
                for i in reversed(range(len(fc.keyframe_points))):
                    if target <= fc.keyframe_points[i].co.x <= target + end - start:
                        fc.keyframe_points.remove(fc.keyframe_points[i], fast=True)
            for key in keys:
                paste_key(fc, key, target - start)
            fc.update()
            fc.update_autoflags(obj)
        obj.update_tag()
        return {'FINISHED'}


class VIEW3D_PT_toolkit_character(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Animation"
    bl_label = "Character Reuse"

    @classmethod
    def poll(cls, context):
        return context.mode == 'POSE'

    def draw(self, context):
        layout = self.layout
        obj = context.object
        layout.label(text="Selection Sets")
        if obj.selection_sets:
            layout.template_list("UI_UL_list", "toolkit_sets", obj, "selection_sets", obj, "active_selection_set", rows=2)
        row = layout.row(align=True)
        row.operator("pose.selection_set_add_and_assign", text="New from Bones")
        row.operator("pose.selection_set_select", text="Select Set")
        layout.label(text="Default Pose")
        row = layout.row(align=True)
        for label, action in (("Capture", 'SAVE'), ("Restore", 'RESET')):
            row.operator("pose.toolkit_rig", text=label).action = action
        layout.label(text="Mirror in Armature X")
        for entries in ((("Pair Bones", 'PAIR'), ("Select Opposite", 'OPPOSITE')),
                        (("Mirror Pose", 'MIRROR'), ("To Active", 'TO_ACTIVE'))):
            row = layout.row(align=True)
            for label, action in entries:
                row.operator("pose.toolkit_rig", text=label).action = action
        layout.operator("pose.toolkit_rig", text="Mirror Animation").action = 'ALL'
        layout.label(text="Pose Clipboard")
        row = layout.row(align=True)
        row.operator("pose.copy", text="Copy Pose")
        row.operator("pose.paste", text="Paste Pose")
        row.operator("pose.paste", text="Paste Flipped").flipped = True
        layout.label(text="Animation Clipboard")
        row = layout.row(align=True)
        for label, mode in (("Copy Clip", 'COPY'), ("Insert", 'INSERT'), ("Replace", 'REPLACE')):
            row.operator("pose.toolkit_clip", text=label).mode = mode
        layout.operator("pose.toolkit_clip", text="Paste Mirrored Clip").mode = 'MIRROR'
        layout.operator("pose.toolkit_reference_times")


classes = (POSE_OT_toolkit_rig, POSE_OT_toolkit_clip, VIEW3D_PT_toolkit_character)
