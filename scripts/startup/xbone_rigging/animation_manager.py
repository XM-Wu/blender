# SPDX-License-Identifier: GPL-2.0-or-later

import json
import math

import bpy
from bpy.props import BoolProperty, CollectionProperty, FloatProperty, IntProperty, PointerProperty, StringProperty
from bpy.types import Action, Header, Object, Operator, Panel, PropertyGroup, UIList


def target_rig(context):
    if context.area and context.area.type == 'ANIMATION_MANAGER':
        pinned = context.scene.animation_manager.target
        if pinned:
            return pinned if pinned.name in context.view_layer.objects else None
    obj = context.active_object
    rig = obj.find_armature() if obj and obj.type != 'ARMATURE' else obj
    # An SSDR skin follows the character's actions through a generated armature.
    if rig and rig.get("ssdr_set") and hasattr(context.scene, "ssdr"):
        for cset in context.scene.ssdr.sets:
            if cset.armature == rig and cset.rig and cset.rig.name in context.view_layer.objects:
                return cset.rig
    return rig


class ANIMMANAGER_PG_state(PropertyGroup):
    target: PointerProperty(name="Target Armature", type=Object,
                            poll=lambda self, obj: obj.type == 'ARMATURE' and obj.name in self.id_data.objects)

    # Keep the original assignment alive if the file is saved during a preview.
    previewing: BoolProperty()
    rig: PointerProperty(type=Object)
    original_action: PointerProperty(type=Action)
    slot_handle: IntProperty()
    slot_identifier: StringProperty()
    use_nla: BoolProperty()
    was_rest: BoolProperty()
    use_preview_range: BoolProperty()
    start: IntProperty()
    end: IntProperty()
    frame: IntProperty()
    subframe: FloatProperty()
    # Pose values to restore when leaving the editor's isolated playback.
    pose_values: StringProperty()
    none_active: BoolProperty()


def action_slots(rig, state):
    """Include named rig slots and slots already bound to this rig, including NLA strips."""
    bound = set()
    ad = rig.animation_data
    if ad:
        bound.add((ad.action, ad.action_slot_handle))
        stack = [strip for track in ad.nla_tracks for strip in track.strips]
        while stack:
            strip = stack.pop()
            if strip.type == 'META':
                stack.extend(strip.strips)
            elif strip.type == 'CLIP':
                bound.add((strip.action, strip.action_slot_handle))
    if state.rig == rig:
        bound.add((state.original_action, state.slot_handle))
    identifiers = {slot.identifier for action, handle in bound if action
                   for slot in action.slots if slot.handle == handle}
    if ad and ad.last_slot_identifier:
        identifiers.add(ad.last_slot_identifier)
    for action in bpy.data.actions:
        for slot in action.slots:
            if slot.target_id_type == 'OBJECT' and (
                    slot.name_display == rig.name or slot.identifier in identifiers or (action, slot.handle) in bound):
                yield action, slot


def set_range(scene, start, end, enabled):
    scene.use_preview_range = True
    scene.frame_preview_start = start
    scene.frame_preview_end = end
    scene.use_preview_range = enabled


def keyed_pose_channels(action, slot):
    channels = set()
    if action and slot:
        for layer in action.layers:
            for strip in layer.strips:
                bag = strip.channelbag(slot)
                if bag:
                    channels.update((fc.data_path, fc.array_index) for fc in bag.fcurves if not fc.mute)
    return channels


def pose_component(rig, path, index):
    """Resolve keyable bone transforms and scalar rig controls, including escaped bone names."""
    owner_path, _, prop = path.rpartition(".")
    if owner_path.startswith('pose.bones[') and prop in {
            'location', 'scale', 'rotation_quaternion', 'rotation_euler', 'rotation_axis_angle'}:
        try:
            bone = rig.path_resolve(owner_path)
        except ValueError:
            return None
        if isinstance(bone, bpy.types.PoseBone):
            defaults = bone.bl_rna.properties[prop].default_array
            if 0 <= index < len(defaults):
                return getattr(bone, prop), index, defaults[index]
        return None
    if path.endswith('"]'):
        owner_path, sep, key = path.rpartition('["')
        if sep and (not owner_path or owner_path.startswith('pose.bones[')):
            try:
                owner = rig.path_resolve(owner_path) if owner_path else rig
            except ValueError:
                return None
            key = bpy.utils.unescape_identifier(key[:-2])
            if isinstance(owner, (Object, bpy.types.PoseBone)) and isinstance(owner.get(key), (bool, int, float)):
                return owner, key, owner.id_properties_ui(key).as_dict().get('default', owner[key])
    return None


def switch_pose_channels(state, rig, action, slot):
    # An Action only evaluates channels it actually keys. Without clearing outgoing
    # channels, a blank or partially keyed clip inherits the last evaluated pose.
    ad = rig.animation_data
    outgoing = keyed_pose_channels(ad.action, ad.action_slot)
    if ad.use_nla:
        solo = any(t.is_solo for t in ad.nla_tracks)
        strips = [s for t in ad.nla_tracks if not t.mute and (not solo or t.is_solo) for s in t.strips]
        while strips:
            s = strips.pop()
            if s.mute:
                continue
            if s.type == 'META':
                strips.extend(s.strips)
            elif s.type == 'CLIP':
                outgoing.update(keyed_pose_channels(s.action, s.action_slot))
    if action is None:
        # Include manually posed bones as well as keyed ones, so Restore Playback
        # can recover those values too. Leave constraints and drivers operational.
        for bone in rig.pose.bones:
            rotation = {'QUATERNION': 'rotation_quaternion', 'AXIS_ANGLE': 'rotation_axis_angle'}.get(
                bone.rotation_mode, 'rotation_euler')
            for prop in ('location', rotation, 'scale'):
                values = getattr(bone, prop)
                defaults = bone.bl_rna.properties[prop].default_array
                if tuple(values) != tuple(defaults):
                    path = bone.path_from_id(prop)
                    outgoing.update((path, i) for i, value in enumerate(values) if value != defaults[i])
    incoming = keyed_pose_channels(action, slot)
    saved = json.loads(state.pose_values or '{}')
    for path, index in outgoing | incoming:
        key = str(index)
        was_animated = (path, index) in outgoing
        clear = was_animated and (path, index) not in incoming
        if not clear and key in saved.get(path, {}):
            continue
        component = pose_component(rig, path, index)
        if component is None:
            continue
        owner, prop, default = component
        value = owner[prop]
        entry = saved.setdefault(path, {}).setdefault(key, [value, default if was_animated else value])
        reset = default if action is None else entry[1]
        if clear and value != reset:
            owner[prop] = reset
    state.pose_values = json.dumps(saved, separators=(',', ':'))


def restore(scene):
    state = scene.animation_manager
    if state.rig:
        ad = state.rig.animation_data_create()
        for path, components in json.loads(state.pose_values or '{}').items():
            for index, (original, _) in components.items():
                component = pose_component(state.rig, path, int(index))
                if component:
                    owner, prop, _ = component
                    owner[prop] = original
        state.rig.update_tag()
        state.rig.data.pose_position = 'REST' if state.was_rest else 'POSE'
        ad.action = state.original_action
        if ad.action:
            ad.action_slot = next((slot for slot in ad.action.slots if slot.handle == state.slot_handle), None)
        ad.last_slot_identifier = state.slot_identifier
        ad.use_nla = state.use_nla
    set_range(scene, state.start, state.end, state.use_preview_range)
    scene.frame_set(state.frame, subframe=state.subframe)
    state.original_action = None
    state.pose_values = ""
    state.none_active = False
    state.rig = None
    state.previewing = False


def preview(scene, rig, action, slot):
    state = scene.animation_manager
    if state.previewing and state.rig != rig:
        restore(scene)
    ad = rig.animation_data_create()
    if action is None and state.none_active and state.rig == rig and not ad.action and not ad.use_nla:
        return
    if not state.previewing:
        state.original_action = ad.action
        state.slot_handle = ad.action_slot_handle
        state.slot_identifier = ad.last_slot_identifier
        state.use_nla = ad.use_nla
        state.was_rest = rig.data.pose_position == 'REST'
        state.use_preview_range = scene.use_preview_range
        state.start, state.end = scene.frame_preview_start, scene.frame_preview_end
        state.frame, state.subframe = scene.frame_current, scene.frame_subframe
        state.rig = rig
        state.previewing = True
    switch_pose_channels(state, rig, action, slot)
    ad.use_nla = False
    ad.action = action
    rig.data.pose_position = 'POSE'
    state.none_active = action is None
    if action:
        ad.action_slot = slot
    if action and (action.layers or action.use_frame_range):
        start, end = action.frame_range
        set_range(scene, math.floor(start), math.ceil(end), True)
        scene.frame_set(math.floor(start), subframe=start - math.floor(start))
    else:
        set_range(scene, state.start, state.end, state.use_preview_range)
        scene.frame_set(scene.frame_current, subframe=scene.frame_subframe)


def can_change(rig):
    return rig and rig.is_editable and rig.data.is_editable and rig.mode in {'OBJECT', 'POSE'} and not (
        rig.animation_data and rig.animation_data.use_tweak_mode)


class ANIMMANAGER_OT_select(Operator):
    bl_idname = "anim_manager.select_action"
    bl_label = "Preview Action"
    bl_options = {'UNDO', 'INTERNAL'}

    action_uid: IntProperty()
    slot_handle: IntProperty()

    @classmethod
    def poll(cls, context):
        previous = context.scene.animation_manager.rig
        return bool(can_change(target_rig(context)) and (not previous or can_change(previous)))

    def execute(self, context):
        rig = target_rig(context)
        action = slot = None
        if self.action_uid:
            for action, slot in action_slots(rig, context.scene.animation_manager):
                if action.session_uid == self.action_uid and slot.handle == self.slot_handle:
                    break
            else:
                return {'CANCELLED'}
        preview(context.scene, rig, action, slot)
        return {'FINISHED'}


class ANIMMANAGER_OT_restore(Operator):
    bl_idname = "anim_manager.restore_playback"
    bl_label = "Restore Playback"
    bl_options = {'UNDO', 'INTERNAL'}

    @classmethod
    def poll(cls, context):
        state = context.scene.animation_manager
        return bool(state.previewing and (not state.rig or can_change(state.rig)))

    def execute(self, context):
        restore(context.scene)
        return {'FINISHED'}


class ANIMMANAGER_OT_new(Operator):
    bl_idname = "anim_manager.new_action"
    bl_label = "New Action"
    bl_options = {'UNDO'}

    name: StringProperty(name="Name", default="Action")
    end_frame: IntProperty(name="End Frame", min=1, max=1048574, default=24, options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return ANIMMANAGER_OT_select.poll(context)

    def invoke(self, context, event):
        if not self.properties.is_property_set("end_frame"):
            self.end_frame = max(1, round(context.scene.render.fps / context.scene.render.fps_base))
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        if not self.name.strip():
            self.report({'ERROR'}, "Enter an action name")
            return {'CANCELLED'}
        rig = target_rig(context)
        action = bpy.data.actions.new(self.name.strip())
        action.use_fake_user = True
        action.use_frame_range = True
        end = self.end_frame if self.properties.is_property_set("end_frame") else round(
            context.scene.render.fps / context.scene.render.fps_base)
        action.frame_start, action.frame_end = 1, max(1, end)
        preview(context.scene, rig, action, action.slots.new('OBJECT', rig.name))
        return {'FINISHED'}


class ANIMMANAGER_PG_row(PropertyGroup):
    action_uid: IntProperty()
    slot_handle: IntProperty()


def select_row(cache, context):
    rig = target_rig(context)
    if (rig and rig.session_uid == cache.rig_uid and 0 <= cache.index < len(cache.rows)
            and bpy.ops.anim_manager.select_action.poll()):
        row = cache.rows[cache.index]
        bpy.ops.anim_manager.select_action(action_uid=row.action_uid, slot_handle=row.slot_handle)


class ANIMMANAGER_PG_list(PropertyGroup):
    rows: CollectionProperty(type=ANIMMANAGER_PG_row)
    rig_uid: IntProperty()
    index: IntProperty(default=-1, update=select_row)


def sync_list(context, rig):
    state = context.scene.animation_manager
    cache = context.screen.animation_manager_list
    ad = rig.animation_data
    index = 0 if state.none_active and state.rig == rig and not (ad and (ad.action or ad.use_nla)) else -1
    entries = [("None", 0, 0)]
    for action, slot in action_slots(rig, state):
        if ad and ad.action == action and ad.action_slot == slot:
            index = len(entries)
        name = action.name if len(action.slots) == 1 else f"{action.name} · {slot.name_display}"
        entries.append((name, action.session_uid, slot.handle))
    if cache.rig_uid != rig.session_uid or entries != [(r.name, r.action_uid, r.slot_handle) for r in cache.rows]:
        cache.rig_uid = rig.session_uid
        cache.rows.clear()
        for entry in entries:
            row = cache.rows.add()
            row.name, row.action_uid, row.slot_handle = entry
    if cache.index != index:
        # Synchronizing the highlight during draw must not invoke the selection operator.
        cache["index"] = index
    return cache


class ANIMMANAGER_UL_actions(UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname):
        if item.action_uid:
            layout.label(text=item.name, translate=False, icon='ACTION')
        else:
            layout.label(text="None", text_ctxt="Animation Manager", icon='X')

    def draw_filter(self, context, layout):
        layout.prop(self, "filter_name", text="", icon='VIEWZOOM', placeholder="Search Actions")

    def filter_items(self, context, data, propname):
        query = self.filter_name.strip().casefold()
        return [self.bitflag_filter_item if not row.action_uid or query in row.name.casefold() else 0
                for row in getattr(data, propname)], []


class ANIMMANAGER_HT_header(Header):
    bl_space_type = 'ANIMATION_MANAGER'

    def draw(self, context):
        layout = self.layout
        layout.template_header()
        layout.prop(context.scene.animation_manager, "target", text="", icon='ARMATURE_DATA')
        playing = context.screen.is_animation_playing
        layout.operator("screen.animation_play", text="", icon='PAUSE' if playing else 'PLAY')


class ANIMMANAGER_PT_tools(Panel):
    bl_space_type = 'ANIMATION_MANAGER'
    bl_region_type = 'WINDOW'
    bl_label = "Retargeting"

    def draw(self, context):
        self.layout.operator("xbone.retarget_action", icon='ACTION')


class ANIMMANAGER_PT_actions(Panel):
    bl_space_type = 'ANIMATION_MANAGER'
    bl_region_type = 'WINDOW'
    bl_label = "Actions"

    def draw(self, context):
        layout = self.layout
        rig = target_rig(context)
        layout.operator("anim_manager.restore_playback", icon='LOOP_BACK')
        if not rig:
            layout.label(text="Choose a target armature", icon='ARMATURE_DATA')
            return
        layout.label(text=rig.name, translate=False, icon='ARMATURE_DATA')
        cache = sync_list(context, rig)
        row = layout.row()
        row.template_list("ANIMMANAGER_UL_actions", "", cache, "rows", cache, "index", rows=10)
        row.column(align=True).operator("anim_manager.new_action", text="", icon='ADD')


classes = (ANIMMANAGER_PG_state, ANIMMANAGER_PG_row, ANIMMANAGER_PG_list, ANIMMANAGER_UL_actions,
           ANIMMANAGER_OT_select, ANIMMANAGER_OT_restore, ANIMMANAGER_OT_new, ANIMMANAGER_HT_header,
           ANIMMANAGER_PT_tools, ANIMMANAGER_PT_actions)
