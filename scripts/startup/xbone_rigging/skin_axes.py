# SPDX-License-Identifier: GPL-2.0-or-later
"""Orient XBiped deform outputs independently of the authored solver and Action bases."""
import hashlib
import json
import re

import bpy
from mathutils import Matrix


VERSION = "xbiped_skin_x_forward"
INPUT = "xbiped_skin_input"


def _display_end(bone):
    return bone.name.startswith("MCH.") and (bone.name.endswith(".end") or "End." in bone.name)


def _continuation(bone, children):
    """Prefer the next division of this chain over a collateral branch."""
    def legacy(b):
        return b.get("xbiped_legacy_name", b.name)

    name = legacy(bone)
    series = re.match(r"^(.*?)(\d+)(\D*)$", name)
    if series:
        prefix, index, suffix = series.groups()
        next_name = prefix + str(int(index) + 1).zfill(len(index)) + suffix
        for child in children:
            if legacy(child) == next_name:
                return child
    # Component boundaries: the spine continues into the neck, and the limb
    # roll samples into the hand/foot, even when accessory bones were added first.
    preferred = ("spine_01",) if name == "pelvis" else ()
    if name.startswith(("spine_C0_", "spine_")):
        preferred = ("neck_C0_0_jnt", "neck_01")
    elif "_jnt" in name:
        preferred = (name.rsplit("_", 2)[0] + "_end_jnt",)
    for child in children:
        if legacy(child) in preferred:
            return child
    # Other forks share one rest frame. Keep the closest continuation of the incoming link.
    reference = (bone.head_local - bone.parent.head_local if bone.parent else bone.matrix_local.col[0].xyz)
    return max(children, key=lambda child: (child.head_local - bone.head_local).normalized().dot(reference))


def _frames(rig):
    skin = {b.name: b for b in rig.data.bones if b.use_deform}
    frames = {}
    for name, bone in skin.items():
        children = [b for b in bone.children if b.name in skin and
                    (b.head_local - bone.head_local).length > 1e-7]
        if not children:
            children = [b for b in bone.children if _display_end(b) and
                        (b.head_local - bone.head_local).length > 1e-7]
        if children:
            axis = _continuation(bone, children).head_local - bone.head_local
        elif bone.parent and bone.parent.name in skin:
            axis = bone.head_local - bone.parent.head_local
        else:
            source = rig.data.bones.get(bone.get(INPUT, "")) or bone
            axis = source.tail_local - source.head_local
        if axis.length <= 1e-7:
            continue
        x = axis.normalized()
        old = bone.matrix_local.to_3x3()
        # Preserve roll using the old Z-up reference, including on mirrored chains.
        y = old.col[2].cross(x)
        if y.length < 1e-6:
            y = old.col[1] - x * old.col[1].dot(x)
        y.normalize()
        frame = Matrix((x, y, x.cross(y))).transposed().to_4x4()
        frame.translation = bone.head_local
        frames[name] = frame
    return frames


def _input_name(bone):
    name = "MCH.SkinBasis." + bone.get("xbiped_legacy_name", bone.name)
    if len(name.encode()) > 63:
        name = name.encode()[:48].decode(errors="ignore") + "." + hashlib.sha1(name.encode()).hexdigest()[:12]
    return name


def _path_mapper(names):
    paths = {f'pose.bones["{bpy.utils.escape_identifier(n)}"]':
             f'pose.bones["{bpy.utils.escape_identifier(h)}"]' for n, h in names.items()}

    def remap(path):
        prefix, sep, prop = path.partition('"].')
        new = paths.get(prefix + '"]')
        if new and sep and (prop in {"location", "scale", "rotation_euler", "rotation_quaternion",
                                     "rotation_axis_angle", "rotation_mode"} or prop.startswith("constraints[")):
            return new + "." + prop
        return path
    return remap


def migrate_actions(rig, names):
    """Move existing local channels to the matching original rest frames, including inactive clips."""
    remap = _path_mapper(names)
    anim = rig.animation_data
    bindings = [anim] if anim and anim.action else []
    if anim:
        bindings.extend(strip for track in anim.nla_tracks for strip in track.strips if strip.type == 'CLIP')
    for action in list(bpy.data.actions):
        for slot in action.slots:
            users = set(slot.users())
            if rig not in users and (users or slot.identifier != "OB" + rig.name):
                continue
            def curves(a, handle):
                return [fc for layer in a.layers for strip in layer.strips for bag in strip.channelbags
                        if bag.slot_handle == handle for fc in bag.fcurves]
            channels = curves(action, slot.handle)
            if not any(remap(fc.data_path) != fc.data_path for fc in channels):
                continue
            if users - {rig} or not action.is_editable:
                local = action.copy()
                target = local.slots[slot.identifier]
                for binding in bindings:
                    if binding.action == action and binding.action_slot == slot:
                        binding.action = local
                        binding.action_slot = target
                channels = curves(local, target.handle)
            for fc in channels:
                fc.data_path = remap(fc.data_path)


def orient(context, rig, *, existing=False):
    if rig.data.get(VERSION):
        return
    frames = _frames(rig)
    names = {n: _input_name(rig.data.bones[n]) for n in frames}
    if any(h in rig.data.bones for h in names.values()) or len(set(names.values())) != len(names):
        raise ValueError("A skin input bone name is already in use")
    mode = rig.mode
    if mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')
    colliders = [(c, c.bone) for c in rig.xbone_dynamics.colliders if c.bone in names]
    for c, _ in colliders:
        c.bone = ""
    bpy.ops.object.mode_set(mode='EDIT')
    edit = rig.data.edit_bones
    mechanism = rig.data.collections["Mechanism"]
    connected = {n for n in names if edit[n].use_connect}
    for name, helper in names.items():
        bone = edit[name]
        source = edit.new(helper)
        source.head, source.tail, source.roll = bone.head, bone.tail, bone.roll
        source.use_deform = False
        for attr in ("inherit_scale", "use_inherit_rotation", "use_local_location"):
            setattr(source, attr, getattr(bone, attr))
        for coll in list(source.collections):
            coll.unassign(source)
        mechanism.assign(source)
    for name, helper in names.items():
        bone = edit[name]
        if bone.parent:
            edit[helper].parent = edit[names.get(bone.parent.name, bone.parent.name)]
            edit[helper].use_connect = name in connected
        # A connected child's head is Blender's parent +Y tail. X-forward
        # joints share their authored pivots through ordinary parenting.
        bone.use_connect = False
        for child in bone.children:
            child.use_connect = False
    inputs = set(names.values())
    for bone in edit:
        if (bone.name not in inputs and bone.name.startswith("MCH.") and not _display_end(bone) and
                bone.parent and bone.parent.name in names):
            bone.parent = edit[names[bone.parent.name]]
    for name, frame in frames.items():
        edit[name].matrix = frame
        edit[name][INPUT] = names[name]
    bpy.ops.object.mode_set(mode='POSE')
    pose = rig.pose.bones
    # Removing a Blender constraint deletes its animation drivers. Move the
    # paths before removing anything from the original owner.
    remap = _path_mapper(names)
    if rig.animation_data:
        for fc in rig.animation_data.drivers:
            fc.data_path = remap(fc.data_path)
    if existing:
        migrate_actions(rig, names)
    for name, helper in names.items():
        out, src = pose[name], pose[helper]
        src.rotation_mode = out.rotation_mode
        src.location, src.scale = out.location, out.scale
        src.rotation_quaternion, src.rotation_euler = out.rotation_quaternion, out.rotation_euler
        src.rotation_axis_angle = out.rotation_axis_angle
        for c in list(out.constraints):
            src.constraints.copy(c)
            out.constraints.remove(c)
        out.matrix_basis = Matrix.Identity(4)
        follow = out.constraints.new('COPY_TRANSFORMS')
        follow.name = "Skin Output"
        follow.target, follow.subtarget = rig, helper
        follow.owner_space, follow.target_space = 'LOCAL', 'LOCAL_OWNER_ORIENT'
        follow.mix_mode = 'BEFORE_FULL'
    # Procedural constraints, including track constraints with a head/tail
    # fraction, must still sample their original basis and segment endpoints.
    for pb in pose:
        for con in pb.constraints:
            if getattr(con, "target", None) == rig and getattr(con, "subtarget", "") in names:
                con.subtarget = names[con.subtarget]
    if rig.animation_data:
        for fc in rig.animation_data.drivers:
            for var in fc.driver.variables:
                for target in var.targets:
                    if target.id == rig:
                        if target.bone_target in names:
                            target.bone_target = names[target.bone_target]
                        if target.data_path:
                            target.data_path = remap(target.data_path)
    if existing and "rigging_generated" in rig:
        owned = json.loads(rig["rigging_generated"])
        constraints = owned["constraints"]
        for name, helper in names.items():
            if name in constraints:
                constraints[helper] = constraints.pop(name)
            constraints[name] = ["Skin Output"]
        for entry in owned["drivers"]:
            entry[0] = remap(entry[0])
        rig["rigging_generated"] = json.dumps(owned)
    rig.data.xbone_primary_axis = 'X'
    rig.data[VERSION] = True
    context.view_layer.update()
    for col, name in colliders:
        col.bone = name
    if rig.mode != mode:
        bpy.ops.object.mode_set(mode=mode)
