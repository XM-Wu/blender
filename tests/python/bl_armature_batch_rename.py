# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy
from bl_operators import skin_layers


def select_edit(arm, names):
    for bone in arm.edit_bones:
        bone.select = bone.select_head = bone.select_tail = bone.name in names


def general_rename(name):
    from bl_operators.wm import BatchRenameAction
    action = {prop.identifier: prop.default_flag if prop.type == 'ENUM' and prop.is_enum_flag else prop.default
              for prop in BatchRenameAction.bl_rna.properties if not prop.is_readonly}
    action.update(type='SET', set_method='NEW', set_name=name)
    return bpy.ops.wm.batch_rename(data_type='BONE', actions=[action])


def test_armature():
    mesh = bpy.context.active_object
    assert mesh.skin_layers.strength == 1.0
    mesh.skin_layers.strength = 0.25
    bpy.ops.object.armature_add(enter_editmode=True)
    rig = bpy.context.edit_object
    arm = rig.data
    root = arm.edit_bones[0]
    root.name = "Arm_002_L"
    # Create the second branch before the grandchild. DFS must still visit the grandchild first.
    for name, parent, x in (("Bridge", root.name, 1), ("Branch", root.name, 2),
                            ("Arm_001_L", "Bridge", 3), ("Untouched", None, 4)):
        bone = arm.edit_bones.new(name)
        bone.head, bone.tail = (x, 0, 0), (x, 1, 0)
        if parent:
            bone.parent = arm.edit_bones[parent]
    bpy.ops.object.mode_set(mode='OBJECT')
    mesh.modifiers.new("Deform", 'ARMATURE').object = rig
    group = mesh.vertex_groups.new(name="Branch")
    group.add([0], 0.75, 'REPLACE')
    group.skin_channel = 187
    # Layer masks and influences are keyed by stable channels rather than joint names.
    skin_layers.initialize(mesh, mesh.modifiers["Deform"])
    mesh["_skin_source"] = mesh.skin_layers.prefix
    skin_layers.composite(mesh)
    base_attr = skin_layers.layer_key(mesh.skin_layers, mesh.skin_layers.layers[0]) + "_187"
    final_attr = mesh.skin_layers.prefix + "_r187"
    assert mesh.data.attributes[base_attr].data[0].value == .75
    # The same armature data may have several objects, each with its own dynamic setup.
    instance = bpy.data.objects.new("Shared pose", arm)
    bpy.context.collection.objects.link(instance)
    for owner in (rig, instance):
        cfg = owner.xbone_dynamics
        chain = cfg.chains.add()
        chain.root, chain.tip, chain.tuning_joint = "Arm_002_L", "Branch", "Arm_001_L"
        chain.terminal_joints.add().bone = "Branch"
        cfg.groups.add().name = "Branch"
        chain.group_id = "Branch"
        collider = cfg.colliders.add()
        collider.bone, collider.end = "Arm_001_L", "Branch"
    transform = rig.pose.bones["Untouched"].constraints.new('TRANSFORM')
    transform.target, transform.subtarget = rig, "Arm_001_L"
    transform.target_space = 'CUSTOM'
    transform.space_object, transform.space_subtarget = rig, "Branch"
    constraint = mesh.constraints.new('COPY_ROTATION')
    constraint.target, constraint.subtarget = rig, "Arm_001_L"
    rig.pose.bones["Arm_001_L"].keyframe_insert(data_path="location", frame=1)
    bpy.ops.object.mode_set(mode='EDIT')
    select_edit(arm, {"Arm_002_L", "Arm_001_L", "Branch"})
    assert bpy.ops.armature.batch_rename_hierarchy(base_name="Arm", side='LEFT') == {'FINISHED'}
    assert arm.edit_bones["Arm_001_L"].parent is None
    assert arm.edit_bones["Arm_002_L"].parent.name == 'Bridge'
    assert arm.edit_bones["Arm_003_L"].parent.name == 'Arm_001_L'
    assert {"Bridge", "Untouched"} <= set(arm.edit_bones.keys())
    assert constraint.subtarget == 'Arm_002_L'
    assert mesh.vertex_groups['Arm_003_L'].weight(0) == 0.75
    assert mesh.vertex_groups['Arm_003_L'].skin_channel == 187
    assert mesh.skin_layers.strength == 0.25
    for owner in (rig, instance):
        chain = owner.xbone_dynamics.chains[0]
        assert (chain.root, chain.tip, chain.tuning_joint) == ("Arm_001_L", "Arm_003_L", "Arm_002_L")
        assert chain.terminal_joints[0].bone == "Arm_003_L" and chain.group_id == "Branch"
        collider = owner.xbone_dynamics.colliders[0]
        assert (collider.bone, collider.end) == ("Arm_002_L", "Arm_003_L")

    bpy.ops.object.mode_set(mode='POSE')
    for bone in rig.pose.bones:
        bone.select = bone.name.startswith("Arm_")
    assert bpy.ops.armature.batch_rename_hierarchy(base_name="Limb", side='NONE') == {'FINISHED'}
    assert constraint.subtarget == "Limb_002"
    assert mesh.vertex_groups["Limb_003"].weight(0) == 0.75
    skin_layers.composite(mesh)
    assert mesh.vertex_groups["Limb_003"] in skin_layers.channels(mesh)
    assert mesh.data.attributes[final_attr].data[0].value == .75
    transform = rig.pose.bones["Untouched"].constraints[0]
    assert (transform.subtarget, transform.space_subtarget) == ("Limb_002", "Limb_003")
    assert instance.xbone_dynamics.chains[0].tip == "Limb_003"
    action = rig.animation_data.action
    channelbag = action.layers[0].strips[0].channelbag(rig.animation_data.action_slot)
    assert all(fc.data_path == 'pose.bones["Limb_002"].location' for fc in channelbag.fcurves)

    # An unrelated group must still fail before changing any bone or skin binding.
    rig.data.bones["Untouched"].name = "Blocked_003"
    mesh.vertex_groups.new(name="Cloth_001")
    names = set(arm.bones.keys())
    for base in ("Cloth", "骨" * 30, "   "):
        try:
            bpy.ops.armature.batch_rename_hierarchy(base_name=base)
        except RuntimeError:
            pass
        else:
            raise AssertionError(f"Expected rejection for {base!r}")
        assert set(arm.bones.keys()) == names and constraint.subtarget == "Limb_002"
    # Existing numbers are reserved even when the series has gaps.
    assert bpy.ops.armature.batch_rename_hierarchy(base_name="Blocked") == {'FINISHED'}
    assert {"Blocked_003", "Blocked_004", "Blocked_005", "Blocked_006"} <= set(arm.bones.keys())
    assert constraint.subtarget == "Blocked_005"
    bpy.ops.object.mode_set(mode='OBJECT')


def test_extend_chain():
    bpy.ops.mesh.primitive_plane_add()
    mesh = bpy.context.object
    bpy.ops.object.armature_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    parent = bones.active
    for i in range(1, 6):
        child = bones.new(f"First.{i:03}")
        child.head, child.tail = parent.tail, (0, 0, i + 1)
        child.parent = parent
        parent = child
    bpy.ops.armature.select_all(action='SELECT')
    rename = bpy.ops.armature.batch_rename_hierarchy
    assert rename(base_name="myjoint", side='LEFT') == {'FINISHED'}
    existing = [f"myjoint_{i:03}_L" for i in range(1, 7)]
    assert all(name in bones for name in existing)

    for i, name in enumerate(("myjoint_999_R", "myjoint_250", "myjoint_extra_085_L", "myjoint_500_L.001")):
        bone = bones.new(name)
        bone.head, bone.tail = (i, 0, 0), (i, 1, 0)
    parent = bones[existing[-1]]
    new_names = ["joint.001", "joint.002", "joint.003"]
    for i, name in enumerate(new_names, 7):
        child = bones.new(name)
        child.head, child.tail = parent.tail, (0, 0, i)
        child.parent = parent
        parent = child
    mesh.modifiers.new("Deform", 'ARMATURE').object = rig
    mesh.vertex_groups.new(name=new_names[0]).add([0], .75, 'REPLACE')
    chain = rig.xbone_dynamics.chains.add()
    chain.root, chain.tip = new_names[0], new_names[-1]
    select_edit(rig.data, new_names)
    assert rename(base_name="myjoint", side='LEFT') == {'FINISHED'}
    added = [f"myjoint_{i:03}_L" for i in range(7, 10)]
    assert [bones[name].parent.name for name in added] == [existing[-1], *added[:2]]
    assert all(name in bones for name in existing)
    assert (chain.root, chain.tip) == (added[0], added[2])
    assert mesh.vertex_groups[added[0]].weight(0) == .75
    # Redoing the same batch leaves its numbers available. Right-side numbering can grow past 999.
    assert rename(base_name="myjoint", side='LEFT') == {'CANCELLED'}
    assert rename(base_name="myjoint", side='RIGHT') == {'FINISHED'}
    assert (chain.root, chain.tip) == ("myjoint_1000_R", "myjoint_1002_R")
    bpy.ops.object.mode_set(mode='OBJECT')


def test_xbone():
    import xbone_dynamics as dynamics

    bpy.ops.object.xbone_add(enter_editmode=True)
    arm = bpy.context.edit_object.data
    arm.edit_bones.active.name = "Root"
    for x in (1, 2, 3):
        bpy.context.scene.cursor.location = (x, x, 0)
        bpy.ops.armature.xbone_joint_add()
    select_edit(arm, set(arm.edit_bones.keys()) - {"Root"})
    assert bpy.ops.armature.batch_rename_hierarchy(base_name="Finger", side='RIGHT') == {'FINISHED'}
    assert bpy.ops.armature.symmetrize() == {'FINISHED'}
    for i in (1, 2, 3):
        right = arm.edit_bones[f"Finger_{i:03d}_R"]
        left = arm.edit_bones[bpy.utils.flip_name(right.name)]
        assert left.name == f"Finger_{i:03d}_L"
        assert abs(left.head.x + right.head.x) < 1e-5
        assert left.parent.name == ('Root' if i == 1 else f"Finger_{i-1:03d}_L")
    # Mirror editing includes implied counterparts in the context. Rename only explicit picks.
    arm.use_mirror_x = True
    select_edit(arm, {"Finger_001_R"})
    assert bpy.ops.armature.batch_rename_hierarchy(base_name="Only", side='RIGHT') == {'FINISHED'}
    assert "Only_001_R" in arm.edit_bones and "Finger_001_L" in arm.edit_bones

    # The preview can keep running while its driven joint and its pose override are renamed.
    bpy.ops.object.mode_set(mode='POSE')
    rig = bpy.context.object
    cfg = rig.xbone_dynamics
    chain = cfg.chains.add()
    chain.root, chain.tip = "Only_001_R", "Finger_003_R"
    cfg.enabled = True
    for pb in rig.pose.bones:
        pb.select = pb.name == "Only_001_R"
    rig.pose.bones["Only_001_R"].xbone_dynamics_override.use_radius = True
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        dynamics._session.tick(3)
        particles = [p.copy() for p in dynamics._session.chains[0].positions]
        assert bpy.ops.armature.batch_rename_hierarchy(base_name="Live") == {'FINISHED'}
        assert chain.root == dynamics._session.chains[0].names[0] == "Live_001"
        assert rig.pose.bones["Live_001"].xbone_dynamics_override.use_radius
        assert max((a - b).length for a, b in zip(particles, dynamics._session.chains[0].positions)) < 1e-5
        dynamics._session.tick(2)
    finally:
        bpy.ops.xbone.dynamics_stop()
    assert all(not pb.constraints for pb in rig.pose.bones)


def test_shared_weight_conflict():
    bpy.ops.object.mode_set(mode='OBJECT')
    bpy.ops.object.armature_add()
    other = bpy.context.object
    bpy.ops.object.armature_add()
    rig = bpy.context.object
    bpy.ops.mesh.primitive_cube_add()
    obj = bpy.context.object
    obj.modifiers.new("Deform", 'ARMATURE').object = rig
    group = obj.vertex_groups.new(name="Bone")
    group.add([0], .625, 'REPLACE')
    duplicate = obj.copy()
    bpy.context.collection.objects.link(duplicate)
    duplicate.modifiers[0].object = other
    bpy.context.view_layer.objects.active = rig
    rig.select_set(True)
    bpy.ops.object.mode_set(mode='POSE')
    rig.pose.bones[0].select = True
    for command in (lambda: bpy.ops.armature.batch_rename_hierarchy(base_name="Unsafe"),
                    lambda: general_rename("Unsafe")):
        try:
            command()
        except RuntimeError as exc:
            assert "conflicting targets" in str(exc)
        else:
            raise AssertionError("A shared weight cannot independently follow two rigs")
    assert rig.pose.bones[0].name == other.pose.bones[0].name == group.name == "Bone"
    assert group.weight(0) == .625

    # Different source bones can independently resolve to the same name on their rigs.
    # A shared mesh cannot merge their channels, or start feeding the previously unweighted rig.
    bpy.ops.object.mode_set(mode='OBJECT')
    rig.data.bones[0].name = "SourceA"
    other.data.bones[0].name = "SourceB"
    second = obj.vertex_groups.new(name="SourceB")
    second.add([0], .375, 'REPLACE')
    bpy.ops.object.select_all(action='DESELECT')
    for owner in (rig, other):
        owner.select_set(True)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.armature.select_all(action='SELECT')
    for two_groups in (True, False):
        if not two_groups:
            obj.vertex_groups.remove(second)
        try:
            general_rename("Common")
        except RuntimeError as exc:
            assert "vertex group" in str(exc)
        else:
            raise AssertionError("Independent rigs must preserve each group's bone identity")
        assert rig.data.edit_bones[0].name == "SourceA" and other.data.edit_bones[0].name == "SourceB"
        assert group.name == "SourceA" and group.weight(0) == .625


def test_general_batch_autonumber():
    bpy.ops.object.mode_set(mode='OBJECT')
    bpy.ops.mesh.primitive_cube_add()
    mesh = bpy.context.object
    bpy.ops.object.armature_add(enter_editmode=True)
    rig = bpy.context.object
    arm = rig.data
    arm.edit_bones.active.name = "Joint.007"
    for index, name in enumerate(("First", "Second"), 1):
        b = arm.edit_bones.new(name)
        b.head, b.tail = (index, 0, 0), (index, 1, 0)
        mesh.vertex_groups.new(name=name).add([0], index * .25, 'REPLACE')
    mesh.modifiers.new("Deform", 'ARMATURE').object = rig
    cfg = rig.xbone_dynamics.chains.add()
    cfg.root, cfg.tip = "First", "Second"
    select_edit(arm, {"First", "Second"})
    blocker = mesh.vertex_groups.new(name="Joint.009")
    # The second resolved name would steal an unrelated group. Neither bone may change.
    try:
        general_rename("Joint.007")
    except RuntimeError as exc:
        assert "vertex group already named Joint.009" in str(exc)
    else:
        raise AssertionError("A generated suffix must be checked before any renames")
    assert (cfg.root, cfg.tip) == ("First", "Second")
    assert list(arm.edit_bones.keys()) == ["Joint.007", "First", "Second"]
    mesh.vertex_groups.remove(blocker)
    assert general_rename("Joint.007") == {'FINISHED'}
    assert (cfg.root, cfg.tip) == ("Joint.008", "Joint.009")
    assert mesh.vertex_groups[cfg.root].weight(0) == .25
    assert mesh.vertex_groups[cfg.tip].weight(0) == .5
    # Compare the generic operator to the native RNA setter for dot-only suffixes,
    # numeric base names and truncated multibyte names.
    for requested in (".007", "007", "权重骨" * 8):
        blocker = arm.edit_bones.new(requested)
        select_edit(arm, {cfg.root, cfg.tip})
        selected = list(bpy.context.selected_editable_bones)
        original = [bone.name for bone in selected]
        for bone in selected:
            bone.name = requested
        expected = [bone.name for bone in selected]
        for bone, name in zip(selected, original):
            bone.name = name
        assert general_rename(requested) == {'FINISHED'}
        assert [bone.name for bone in selected] == expected
        arm.edit_bones.remove(blocker)


def test_multiple_armatures():
    bpy.ops.object.mode_set(mode='OBJECT')
    rigs = []
    for name in ("First", "Second"):
        bpy.ops.object.armature_add()
        rig = bpy.context.object
        rig.data.name = name
        rigs.append(rig)
    for rig in rigs:
        rig.select_set(True)
    bpy.context.view_layer.objects.active = rigs[1]
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.armature.select_all(action='SELECT')
    assert bpy.ops.armature.batch_rename_hierarchy(base_name="Joint") == {'FINISHED'}
    assert "Joint_001" in rigs[1].data.edit_bones and "Joint_002" in rigs[0].data.edit_bones


if __name__ == "__main__":
    test_armature()
    test_extend_chain()
    test_xbone()
    test_shared_weight_conflict()
    test_general_batch_autonumber()
    test_multiple_armatures()
    print("PASS hierarchy rename, native and layered skin weights, shared rigs, dynamics and live preview")
