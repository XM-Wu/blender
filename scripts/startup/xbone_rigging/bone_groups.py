# SPDX-License-Identifier: GPL-2.0-or-later
"""User-visible skeleton groups backed by native bone collections."""
import bpy
import json
from pathlib import Path
from bpy.props import BoolProperty, StringProperty
from bpy.types import Operator

GROUP = "xbone_skeleton_group"
BASE = "Skeleton"
GUIDE_BASE = "Base Skeleton"
CONTROL_GATE = "xbone_hidden_group_controls"
CONTROL_COLLECTIONS = ("FK", "IK", "Biped Display", "Additional FK")
BONES_WERE_VISIBLE = "xbone_visible_before_hide_bones"


def skeleton_collections(arm):
    return [c for c in arm.collections_all if c.name == BASE or c.get(GROUP)]


def group_visible(collection):
    # Group eyes also govern their controls, independently of the global skeleton switch.
    return collection.get(BONES_WERE_VISIBLE, collection.is_visible)


def set_group_visible(collection, visible):
    if BONES_WERE_VISIBLE in collection:
        collection[BONES_WERE_VISIBLE] = visible
        collection.is_visible = False
    else:
        collection.is_visible = visible


def toggle_skeleton(arm):
    groups = skeleton_collections(arm)
    if any(c.is_visible for c in groups):
        for c in groups:
            if BONES_WERE_VISIBLE not in c or c.is_visible:
                c[BONES_WERE_VISIBLE] = c.is_visible
            c.is_visible = False
    elif any(BONES_WERE_VISIBLE in c for c in groups):
        for c in groups:
            if BONES_WERE_VISIBLE in c:
                c.is_visible = c[BONES_WERE_VISIBLE]
                del c[BONES_WERE_VISIBLE]
    elif base := arm.collections_all.get(BASE):
        # Older files and newly built rigs may start with the base skeleton hidden.
        base.is_visible = True


def sync_group_controls(rig):
    from . import biped_skeleton
    arm = rig.data
    bones = arm.edit_bones if arm.is_editmode else arm.bones
    hidden = {c.name for c in arm.collections_all if c.get(GROUP) and not group_visible(c)}
    if arm.get("xbone_hide_base_controls"):
        hidden.add(BASE)
    guide = rig.get("rigging_guide")
    owners = {}
    if hidden and guide and "biped_display_scale" in guide:
        # Generated skin joints can have anatomical names while controls retain guide names.
        try:
            plan = biped_skeleton.plans(guide)
        except (KeyError, ValueError):
            plan = {}
        for bone in bones:
            spec = plan.get(bone.get("xbiped_legacy_name", bone.name))
            if spec:
                owners.setdefault(spec[2], []).append(bone)
    display = {}
    if owners:
        labels = {b.get("biped_locator"): b.name for b in guide.data.bones}
        with Path(__file__).with_name("biped_display.json").open() as stream:
            for name, item in json.load(stream)["controls"].items():
                display["Display." + name] = labels.get(item["anchor"])
    for bone in bones:
        collections = [c for c in bone.collections if c.name in CONTROL_COLLECTIONS or c.get(CONTROL_GATE)]
        if not collections:
            continue
        name = bone.name
        anchor = display.get(name)
        if not anchor:
            if name.startswith("Display.") and name.endswith(".pole") and bone.parent:
                name = bone.parent.name
            anchor = name.removeprefix("Display.Link.") if name.startswith("Display.Link.") else name.partition(".")[2]
            anchor = anchor.removesuffix("_bend")
        candidates = owners.get(anchor, ())
        direct = bones.get(anchor)
        if direct and skeleton_bone(direct):
            candidates = (direct,)
        # Global controls without a single output joint belong to the base skeleton.
        groups = {c.name for b in candidates for c in b.collections if c.get(GROUP) or c.name == BASE}
        hide = (groups or {BASE}) <= hidden
        for collection in collections:
            gated = bool(collection.get(CONTROL_GATE))
            if hide == gated:
                continue
            if hide:
                dest = next((c for c in collection.children if c.get(CONTROL_GATE)), None)
                if not dest:
                    dest = arm.collections.new(collection.name + " · Hidden Groups", parent=collection)
                    dest[CONTROL_GATE] = True
                dest.is_visible = False
            else:
                dest = collection.parent
            dest.assign(bone)
            collection.unassign(bone)


class XBONE_OT_toggle_rig_group(Operator):
    bl_idname = "xbone.toggle_rig_group"
    bl_label = "Show Group Bones and Controllers"
    bl_options = {'UNDO'}
    group: StringProperty()

    def execute(self, context):
        rig = context.object
        if not rig or rig.get("rigging_role") != "RIG":
            return {'CANCELLED'}
        collection = rig.data.collections_all.get(self.group)
        if not collection:
            return {'CANCELLED'}
        if self.group == BASE:
            hide = not rig.data.get("xbone_hide_base_controls", False)
            if hide:
                rig.data["xbone_base_bones_were_visible"] = group_visible(collection)
            set_group_visible(collection, False if hide else rig.data.get("xbone_base_bones_were_visible", True))
            rig.data["xbone_hide_base_controls"] = hide
        else:
            set_group_visible(collection, not group_visible(collection))
        sync_group_controls(rig)
        return {'FINISHED'}


def guide_base(obj):
    arm = obj.data
    base = arm.collections_all.get(GUIDE_BASE) or arm.collections.new(GUIDE_BASE)
    for b in arm.edit_bones if arm.is_editmode else arm.bones:
        if not any(c == base or c.get(GROUP) for c in b.collections):
            assign(b, base)
    return base


def assign(bone, collection):
    for old in list(bone.collections):
        old.unassign(bone)
    collection.assign(bone)


def skeleton_bone(bone):
    return any(c.name == BASE or c.get(GROUP) for c in bone.collections)


class GroupOperator:
    @classmethod
    def poll(cls, context):
        obj = context.object
        return bool(obj and obj.type == 'ARMATURE' and obj.get("rigging_role") in {'GUIDE', 'RIG'}
                    and obj.is_editable and obj.data.is_editable)


class XBONE_OT_new_bone_group(GroupOperator, Operator):
    bl_idname = "xbone.new_bone_group"
    bl_label = "New Bone Group"
    bl_options = {'REGISTER', 'UNDO'}

    name: StringProperty(name="Name", default="Bone Group")

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        arm = context.object.data
        name = self.name.strip()
        if not name or name in {BASE, GUIDE_BASE, "FK", "IK", "Mechanism", "Biped Display", "Additional FK"} or arm.collections_all.get(name):
            self.report({'WARNING'}, "Choose an unused group name")
            return {'CANCELLED'}
        group = arm.collections.new(name)
        group[GROUP] = True
        if context.object.get("rigging_role") == "GUIDE":
            guide_base(context.object)
        elif any(BONES_WERE_VISIBLE in c for c in skeleton_collections(arm)):
            group[BONES_WERE_VISIBLE] = True
            group.is_visible = False
        return {'FINISHED'}


class XBONE_OT_toggle_guide_base(GroupOperator, Operator):
    bl_idname = "xbone.toggle_guide_base"
    bl_label = "Show Base Skeleton"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return super().poll(context) and context.object.get("rigging_role") == "GUIDE"

    def execute(self, context):
        base = guide_base(context.object)
        base.is_visible = not base.is_visible
        return {'FINISHED'}


class XBONE_OT_assign_bone_group(GroupOperator, Operator):
    bl_idname = "xbone.assign_bone_group"
    bl_label = "Assign Bones to Group"
    bl_options = {'REGISTER', 'UNDO'}

    group: StringProperty()
    descendants: BoolProperty(name="Include Descendants")

    @classmethod
    def poll(cls, context):
        return super().poll(context) and context.mode in {'POSE', 'EDIT_ARMATURE'}

    def execute(self, context):
        obj = context.object
        arm = obj.data
        guide = obj.get("rigging_role") == "GUIDE"
        group = guide_base(obj) if guide and self.group == GUIDE_BASE else arm.collections_all.get(self.group)
        if not group or not (group.name in {BASE, GUIDE_BASE} or group.get(GROUP)):
            return {'CANCELLED'}
        if obj.mode == 'EDIT':
            selected = [b for b in arm.edit_bones if b.select and not b.hide]
        elif obj.mode == 'POSE':
            selected = [p.bone for p in obj.pose.bones if p.select and not p.hide]
        else:
            return {'CANCELLED'}
        bones = set(selected)
        if self.descendants:
            for b in selected:
                bones.update(b.children_recursive)
        if obj.get("rigging_role") == "RIG":
            bones = {b for b in bones if skeleton_bone(b)}
        if not bones:
            self.report({'WARNING'}, "Select a skeleton bone")
            return {'CANCELLED'}
        for b in bones:
            assign(b, group)
            if not guide:
                b["xbone_rig_group_override"] = group.name
        if not guide:
            sync_group_controls(obj)
        return {'FINISHED'}


def draw(body, obj):
    body.operator("xbone.new_bone_group", icon='ADD')
    guide = obj.get("rigging_role") == "GUIDE"
    base_name = GUIDE_BASE if guide else BASE
    groups = [c.name for c in obj.data.collections_all if c.get(GROUP)]
    for name in [base_name, *groups]:
        group = obj.data.collections_all.get(name)
        row = body.row(align=True)
        eye = 'HIDE_OFF' if not group or group_visible(group) else 'HIDE_ON'
        if not guide and name == BASE:
            eye = 'HIDE_ON' if obj.data.get("xbone_hide_base_controls") else 'HIDE_OFF'
        if guide and name == base_name:
            row.operator("xbone.toggle_guide_base", text="", icon=eye, emboss=False)
        elif not guide and group:
            row.operator("xbone.toggle_rig_group", text="", icon=eye, emboss=False).group = name
        elif group:
            row.prop(group, "is_visible", text="", emboss=False, icon=eye)
        row.label(text="Base Skeleton" if name == base_name else name)
        buttons = row.row(align=True)
        buttons.enabled = obj.mode in {'EDIT', 'POSE'}
        for label, branch in (("Selected", False), ("Branch", True)):
            op = buttons.operator("xbone.assign_bone_group", text=label)
            op.group, op.descendants = name, branch


def copy_rig_groups(old_arm, new_arm):
    if old_arm.get("xbone_hide_base_controls"):
        new_arm["xbone_hide_base_controls"] = True
        new_arm["xbone_base_bones_were_visible"] = old_arm.get("xbone_base_bones_were_visible", True)
    for old in old_arm.collections_all:
        if not old.get(GROUP):
            continue
        group = new_arm.collections_all.get(old.name) or new_arm.collections.new(old.name)
        group[GROUP] = True
        group.is_visible = old.is_visible
    if any(BONES_WERE_VISIBLE in c for c in skeleton_collections(old_arm)):
        for group in skeleton_collections(new_arm):
            old = old_arm.collections_all.get(group.name)
            group[BONES_WERE_VISIBLE] = group_visible(old) if old else group.is_visible
            group.is_visible = False
    for previous in old_arm.bones:
        if "xbone_rig_group_override" in previous:
            bone = new_arm.bones.get(previous.name)
            group = next((c for c in previous.collections if c.get(GROUP)), None)
            name = group.name if group else BASE
            if bone and skeleton_bone(bone):
                assign(bone, new_arm.collections_all[name])
                bone["xbone_rig_group_override"] = name


classes = (XBONE_OT_new_bone_group, XBONE_OT_toggle_guide_base, XBONE_OT_assign_bone_group,
           XBONE_OT_toggle_rig_group)
