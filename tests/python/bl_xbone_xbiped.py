# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise the two knee centers at the controls and on the actual skin skeleton."""
import json
import math
import tempfile
from pathlib import Path

import bpy
from mathutils import Matrix, Quaternion, Vector
import xbone_rigging
from xbone_rigging import selector_board


def update(rig):
    rig.update_tag()
    bpy.context.view_layer.update()


def close(actual, expected, message, tolerance=0.00015):
    assert (actual - expected).length < tolerance, (message, tuple(actual), tuple(expected))


def check_leg(rig, comp):
    side = comp.split("_")[1][0].lower()
    p = rig.pose.bones
    tip = comp + "_ankle"
    knee = comp + "_knee"
    ctl = p["IK." + tip]
    fk = p["FK." + knee]
    prefix = "MCH.Triangle." + comp + "."
    hip, mid, ankle = [p[n].bone.head_local.copy() for n in (comp, knee, tip)]
    u, v = mid - hip, ankle - mid
    axis = u.cross(v).normalized()
    a, b = u.length, v.length
    strength = "knee_glide"
    blend = ctl["blend_property"]
    rig[blend] = 0.
    update(rig)
    rest = fk.matrix.copy()

    ui = ctl.id_properties_ui(strength).as_dict()
    assert ui["default"] == 1 and ui["max"] == 4
    assert ctl["knee_glide_start"] == ctl.id_properties_ui("knee_glide_start").as_dict()["default"] == 90.
    for angle, gain, start in ((30, 1, 90), (90, 1, 90), (90, 1, 60), (90, 1, 0),
                               (105, 4, 110), (140, 4, 110), (160, 4, 180), (165, 1, 150),
                               (150, 1, 90), (160, 2, 90), (105, 4, 90), (160, 4, 90)):
        ctl[strength] = gain
        ctl["knee_glide_start"] = float(start)
        frame = Matrix.Rotation(math.radians(angle) - u.angle(v), 4, axis) @ rest
        frame.translation = rest.translation
        fk.matrix = frame
        update(rig)
        f = fk.head.copy()
        t = p[knee].head.copy()
        end = p[tip].head.copy()
        close(t, p[prefix + "fkPivot"].head, "FK tibia")
        close(end, p["FK." + tip].head, "FK ankle")
        assert abs((t - end).length - b) < 0.00015 and abs((f - p[comp].head).length - a) < 0.00015
        assert abs(math.degrees((f - p[comp].head).angle(end - t)) - angle) < .03
        glide = (t - f).length
        if angle >= max(155, start + 65):
            assert abs(glide - .035*b*gain) < .00015
        if gain > 1:
            coupling = p["MCH.Reach." + comp]["knee_coupling"]
            assert abs(coupling - glide/(.035*b*gain)) < .001
        if angle <= start:
            assert glide < 0.00015
        else:
            assert glide > .001 and abs((t - f).dot((end - t).normalized())) < 0.00015
        close(p["MCH.Curve." + comp + ".femoralEnd"].head, f, "FK upper skin anchor")
        close(p["Display." + comp + "_mid_ctl"].head, t, "FK lower skin anchor")
        before = {n: p[n].matrix.copy() for n in (comp, knee, tip, f"knee_support_upper_{side}", f"knee_{side}", f"foot_{side}")}
        for mode in ('IK', 'FK'):
            assert bpy.ops.xbone.match_limb(control=ctl.name, mode=mode) == {'FINISHED'}
            update(rig)
            for name, previous in before.items():
                close(p[name].head, previous.translation, (angle, mode, name), .00045)
                assert abs(p[name].matrix.to_quaternion().dot(previous.to_quaternion())) > .999, (angle, mode, name)
            if mode == 'IK':
                close(p[prefix + "mid"].head, f, "IK femur")
                close(p[prefix + "tibia"].head, t, "IK tibia")
                close(p[tip].head, p[ctl["foot_effector"]].head, "IK effector")

    ctl[strength] = 1.
    rig[blend] = 1.
    update(rig)
    planted = p[tip].head.copy()
    femur = p[prefix + "mid"]
    tibia = p[prefix + "tibia"]
    assert (femur.head - tibia.head).length > .03 * b
    # Check that changing glide changes weighted joint positions with the same IK target.
    skin = p[f"knee_{side}"]
    before = skin.head.copy()
    ctl[strength] = 0.
    update(rig)
    close(tibia.head, femur.head, "glide off")
    close(p[tip].head, planted, "pinned ankle")
    assert (skin.head - before).length > .001
    ctl[strength] = 1.
    update(rig)
    close(skin.head, before, "glide on")
    shaft = p[f"calf_{side}"]
    foot = p[f"foot_{side}"]
    twisted = shaft.matrix.to_quaternion()
    foot_frame = foot.matrix.copy()
    ctl["knee_internal_rotation"] = 0.
    update(rig)
    angle = twisted.rotation_difference(shaft.matrix.to_quaternion()).angle
    assert abs(min(angle, math.tau - angle) - math.radians(6)) < .002, (comp, angle)
    assert abs(foot_frame.to_quaternion().dot(foot.matrix.to_quaternion())) > .99999
    close(foot.head, foot_frame.translation, "tibial rotation / planted ankle")
    ctl["knee_internal_rotation"] = 6.
    pole = p[ctl["pole_control"]]
    pole.location.x += .1
    update(rig)
    close(p[tip].head, planted, "pole / ankle")
    pole.location.x -= .1

    body = p["FK.body_C0"]
    body.location.z -= .035
    update(rig)
    close(p[tip].head, planted, "moving parent / planted foot")
    body.location.z += .035
    update(rig)
    ctl["roll"] = 24.0
    pose_goal = ctl.matrix.copy()
    pose_goal.translation += Vector((.045, .023, -.020))
    ctl.matrix = pose_goal
    update(rig)
    locked = {n: p[n].matrix.copy() for n in (comp, knee, tip, f"knee_{side}", f"foot_{side}")}
    for mode in ('FK', 'IK'):
        assert bpy.ops.xbone.match_limb(control=ctl.name, mode=mode) == {'FINISHED'}
        for name, saved in locked.items():
            close(p[name].head, saved.translation, ("rolled knee", mode, name), .0005)
    rig[blend] = .5
    update(rig)
    for name, saved in locked.items():
        close(p[name].head, saved.translation, ("matched blend", name), .0005)
    rig[blend] = 1.
    update(rig)
    assert ctl["maxstretch"] == ctl.id_properties_ui("maxstretch").as_dict()["default"] == 1.0
    ctl["reverse"] = 1.
    update(rig)
    reversed_knee = p[knee].head.copy()
    for mode in ('FK', 'IK'):
        assert bpy.ops.xbone.match_limb(control=ctl.name, mode=mode) == {'FINISHED'}
        close(p[knee].head, reversed_knee, ("reversed knee", mode), .0005)
    ctl["reverse"] = 0.
    update(rig)
    foot_roll = p["Display.foot_" + comp.split("_")[1] + "_roll_ctl"]
    foot_roll.rotation_euler.x = .22
    update(rig)
    close(p[tip].head, p[ctl["foot_effector"]].head, "reverse-foot IK")
    foot_roll.rotation_euler.x = 0.
    update(rig)
    far = ctl.matrix.copy()
    far.translation.z -= 2 * a + 2 * b
    ctl.matrix = far
    update(rig)
    close(tibia.head, femur.head, "extended knee")
    assert (p[tip].head - p[ctl["foot_effector"]].head).length > .05
    ctl.matrix = pose_goal
    update(rig)


def check_bend_control(rig, comp):
    p = rig.pose.bones
    arm = comp.startswith("arm")
    ctl = p["IK." + comp + ("_wrist" if arm else "_ankle")]
    bend = p[ctl["elbow_fk_control" if arm else "knee_fk_control"]]
    assert bend.custom_shape and not bend.bone.use_deform and not bend.bone.hide_select
    assert bend.bone.collections.get("FK")
    assert bend.name in selector_board.pages(selector_board.layout_source(rig))[0].names
    rig[ctl["blend_property"]] = 0.
    for name in ctl["fk_controls"]:
        p[name].matrix_basis = Matrix.Identity(4)
    update(rig)
    assert not bend.hide
    hip, knee, ankle = (p[n] for n in ctl["joints"])
    hip_rest, knee_rest, ankle_rest = (joint.head.copy() for joint in (hip, knee, ankle))
    skin = p[("elbow_" if arm else "knee_") + comp.split("_")[1][0].lower()]
    skin_rest = skin.head.copy()
    upper_length = (knee_rest - hip_rest).length
    lower_length = (ankle_rest - knee_rest).length
    rest_angle = (knee_rest-hip_rest).angle(ankle_rest-knee_rest)
    for degrees in (25, 120):
        bend.rotation_euler.x = math.radians(degrees)
        update(rig)
        femur = p["MCH.Curve." + comp + (".humeralPivot" if arm else ".femoralPivot")].head
        close(hip.head, hip_rest, "hip fixed")
        close(femur, bend.head, "handle follows moving knee")
        assert abs((femur-hip.head).length-upper_length) < .00015
        assert abs((ankle.head-knee.head).length-lower_length) < .00015
        assert (skin.head-skin_rest).length > .02*upper_length and (ankle.head-ankle_rest).length > .05
        angle = (femur-hip.head).angle(ankle.head-knee.head)
        assert abs(math.degrees(angle-rest_angle)-degrees) < .05, (comp, degrees, angle)
    saved = [(joint, joint.matrix.copy()) for joint in (hip, knee, ankle, skin)]
    for mode in ('IK', 'FK'):
        assert bpy.ops.xbone.match_limb(control=ctl.name, mode=mode) == {'FINISHED'}
        update(rig)
        assert bend.hide == (mode == 'IK')
        for joint, matrix in saved:
            close(joint.head, matrix.translation, (comp, mode, joint.name), .0005)
            assert abs(joint.matrix.to_quaternion().dot(matrix.to_quaternion())) > .999
    assert abs(bend.rotation_euler.x-math.radians(120)) < .0001


def check_elbow(rig, comp):
    p = rig.pose.bones
    ctl = p["IK." + comp + "_wrist"]
    elbow = p[comp + "_elbow"]
    wrist = p[comp + "_wrist"]
    bend = p[ctl["elbow_fk_control"]]
    proximal = p["MCH.Curve." + comp + ".humeralPivot"]
    length = (wrist.bone.head_local - elbow.bone.head_local).length
    assert ctl["maxstretch"] == 1
    assert ctl.id_properties_ui("elbow_glide").as_dict()["max"] == 4
    bend.rotation_euler.x = math.radians(151)
    for gain in (0, 1, 2, 4):
        ctl["elbow_glide"] = gain
        update(rig)
        assert abs((elbow.head - proximal.head).length - gain*.035*length) < .00025
        original = wrist.matrix.copy()
        assert bpy.ops.xbone.match_limb(control=ctl.name, mode='IK') == {'FINISHED'}
        update(rig)
        close(wrist.head, ctl.head, "elbow match / wrist pinned")
        close(wrist.head, original.translation, "FK to wrist IK")
        assert abs(wrist.matrix.to_quaternion().dot(original.to_quaternion())) > .999
        assert bpy.ops.xbone.match_limb(control=ctl.name, mode='FK') == {'FINISHED'}
    bpy.ops.xbone.match_limb(control=ctl.name, mode='IK')
    ctl["rotation_space"] = 1
    update(rig)
    fixed = wrist.matrix.copy()
    ctl["elbow_glide"] = 0
    update(rig)
    close(wrist.head, fixed.translation, "wrist lock changing elbow glide")
    assert abs(wrist.matrix.to_quaternion().dot(fixed.to_quaternion())) > .999
    orientation = p[ctl["wrist_rotation"]]
    orientation.matrix = orientation.matrix @ Matrix.Rotation(.4, 4, 'X')
    update(rig)
    close(wrist.head, fixed.translation, "independent wrist rotation")
    assert abs(wrist.matrix.to_quaternion().dot(fixed.to_quaternion())) < .99
    ctl["elbow_glide"] = 2.
    update(rig)
    shaft = p["lowerarm_" + comp.split("_")[1][0].lower()]
    twisted = shaft.matrix.to_quaternion()
    wrist_frame = wrist.matrix.copy()
    ctl["forearm_rotation"] = 0.
    update(rig)
    twist = twisted.rotation_difference(shaft.matrix.to_quaternion()).angle
    assert abs(min(twist, math.tau-twist) - math.radians(6)) < .003, (comp, twist)
    close(wrist.head, wrist_frame.translation, "forearm rotation / wrist position")
    assert abs(wrist_frame.to_quaternion().dot(wrist.matrix.to_quaternion())) > .99999
    ctl["forearm_rotation"] = 6.
    pole = p[ctl["pole_control"]]
    original_pole = pole.matrix.copy()
    shifted = original_pole.copy()
    shifted.translation += Vector((.05, .03, .1))
    before = elbow.head.copy()
    pole.matrix = shifted
    update(rig)
    assert (elbow.head-before).length > .001
    close(wrist.head, wrist_frame.translation, "moving elbow pole / pinned wrist")
    pole.matrix = original_pole
    update(rig)


bpy.ops.wm.read_factory_settings(use_empty=True)
cursor_position = Vector((3, -4, 2))
bpy.context.scene.cursor.location = cursor_position
assert bpy.ops.xbone.biped_guide(template='xbiped') == {'FINISHED'}
guide = bpy.context.object
close(guide.matrix_world.translation, Vector((0, 0, 0)), "guide at world origin")
assert guide["xbiped"]
for side in ("L0", "R0"):
    assert guide.data.bones[f"leg_{side}_ankle"]["maxstretch"] == 1
assert bpy.ops.xbone.build_rig() == {'FINISHED'}
rig = bpy.context.object
close(rig.matrix_world.translation, Vector((0, 0, 0)), "rig at world origin")
close(bpy.context.scene.cursor.location, cursor_position, "cursor position preserved")
with Path(xbone_rigging.__file__).with_name("biped_bind.json").open() as stream:
    reference = json.load(stream)
skin = {b["xbiped_legacy_name"]: b.parent["xbiped_legacy_name"] if b.parent else None
        for b in rig.data.bones if b.use_deform and "xbiped_legacy_name" in b}
assert skin == {name: entry[0] for name, entry in reference.items()}
assert {b.name for b in rig.data.bones if b.use_deform and "xbiped_legacy_name" not in b} == {
    f"{support}_{side}" for side in "lr"
    for support in ("hip_outward", "hip_downward", "hip_backward", "hip_reverse", "knee_outer", "knee_inner", "elbow_outer",
                    "hip_outward_tip", "hip_downward_tip", "hip_backward_tip", "hip_reverse_tip")}
for comp in ("leg_L0", "leg_R0"):
    check_leg(rig, comp)
    check_bend_control(rig, comp)
for comp in ("arm_L0", "arm_R0"):
    check_bend_control(rig, comp)
    check_elbow(rig, comp)
assert not any(not f.driver.is_valid for f in rig.animation_data.drivers)
rig_name = rig.name
rig.pose.bones["IK.leg_R0_ankle"]["knee_glide"] = 2.5
rig.pose.bones["IK.leg_R0_ankle"]["knee_glide_start"] = 75.
rig.pose.bones["IK.leg_R0_ankle"]["knee_inner_max_scale"] = 1.75
rig.pose.bones["IK.leg_R0_ankle"]["hip_outward_max_scale"] = 1.75
rig.pose.bones["IK.leg_R0_ankle"]["hip_outward_start"] = 75.
rig.pose.bones["IK.leg_R0_ankle"]["hip_outward_full"] = 150.
rig.pose.bones["IK.leg_R0_ankle"]["hip_downward_start"] = 45.
rig.pose.bones["IK.leg_R0_ankle"]["hip_downward_full"] = 110.
rig.pose.bones["IK.leg_R0_ankle"]["hip_downward_max_scale"] = 2.
rig.pose.bones["IK.leg_R0_ankle"]["hip_backward_max_scale"] = 1.8
rig.pose.bones["IK.leg_R0_ankle"]["hip_support_x_only"] = False
update(rig)
saved = {n: rig.pose.bones[n].head.copy() for n in
         ("leg_L0_knee", "knee_l", "leg_R0_knee", "foot_r",
          "arm_L0_elbow", "elbow_l", "arm_R0_wrist")}
assert bpy.ops.xbone.edit_source_guide() == {'FINISHED'}
# Simulate a previous-version guide and one explicitly authored rig override.
bpy.ops.object.mode_set(mode='OBJECT')
old = guide.data.bones["leg_L0_ankle"]
old["maxstretch"] = 1.5
old.id_properties_ui("maxstretch").update(default=0.)
rig.pose.bones["IK.leg_R0_ankle"]["maxstretch"] = 1.25
assert bpy.ops.xbone.build_rig() == {'FINISHED'} and bpy.context.object == rig
with tempfile.TemporaryDirectory() as directory:
    path = str(Path(directory) / "xbiped.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    rig = bpy.data.objects[rig_name]
    assert rig["rigging_guide"]["xbiped"]
    assert "knee_glide" in rig.pose.bones["IK.leg_R0_ankle"]
    assert rig.pose.bones["IK.leg_R0_ankle"]["knee_glide"] == 2.5
    assert rig.pose.bones["IK.leg_R0_ankle"]["knee_glide_start"] == 75.
    assert rig.pose.bones["IK.leg_L0_ankle"]["knee_glide_start"] == 90.
    assert rig.pose.bones["IK.leg_R0_ankle"]["knee_inner_max_scale"] == 1.75
    assert rig.pose.bones["IK.leg_R0_ankle"]["hip_outward_max_scale"] == 1.75
    assert rig.pose.bones["IK.leg_R0_ankle"]["hip_outward_start"] == 75.
    assert rig.pose.bones["IK.leg_R0_ankle"]["hip_outward_full"] == 150.
    assert rig.pose.bones["IK.leg_R0_ankle"]["hip_downward_start"] == 45.
    assert rig.pose.bones["IK.leg_R0_ankle"]["hip_downward_full"] == 110.
    assert rig.pose.bones["IK.leg_R0_ankle"]["hip_downward_max_scale"] == 2.
    assert rig.pose.bones["IK.leg_R0_ankle"]["hip_backward_max_scale"] == 1.8
    assert not rig.pose.bones["IK.leg_R0_ankle"]["hip_support_x_only"]
    assert not any(rig.pose.bones["hip_backward_r"].lock_rotation)
    assert rig.pose.bones["IK.leg_L0_ankle"]["maxstretch"] == 1.
    assert rig.pose.bones["IK.leg_R0_ankle"]["maxstretch"] == 1.25
    assert abs(rig.pose.bones["FK.leg_L0_knee_bend"].rotation_euler.x-math.radians(120)) < .0001
    for name, location in saved.items():
        close(rig.pose.bones[name].head, location, ("rebuilt and reopened", name), .0005)
    assert not any(not f.driver.is_valid for f in rig.animation_data.drivers)
print("XBiped elbow and knee glide, skin joints, IK/FK, wrist rotation, rebuild and reload passed")

# Exercise conversion on a pre-anatomical rig with a live vertex group and animation path.
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.xbone.biped_guide(template='xbiped')
guide = bpy.context.object
from xbone_rigging import builder, skin_names
rig = builder.build(bpy.context, guide)
knee = rig.pose.bones["leg_L0_4_jnt"]
for frame, value in ((1, .2), (2, .7)):
    knee["test_channel"] = value
    knee.keyframe_insert(data_path='["test_channel"]', frame=frame)
mesh = bpy.data.meshes.new("Naming test")
mesh.from_pydata([(0, 0, 0)], [], [])
obj = bpy.data.objects.new("Naming test", mesh)
bpy.context.collection.objects.link(obj)
obj.modifiers.new("Bind", 'ARMATURE').object = rig
group = obj.vertex_groups.new(name="leg_L0_4_jnt")
group.add([0], .8, 'REPLACE')
group.skin_channel = 123
conflict = obj.vertex_groups.new(name="calf_l")
try:
    skin_names.apply(rig)
except ValueError as error:
    assert "calf_l" in str(error)
assert group.name == "leg_L0_4_jnt" and "thigh_l" not in rig.data.bones
obj.vertex_groups.remove(conflict)
assert skin_names.apply(rig) == len(reference)
assert obj.vertex_groups["knee_l"].skin_channel == 123
assert abs(obj.vertex_groups["knee_l"].weight(0) - .8) < 1e-6
for frame, value in ((1, .2), (2, .7)):
    bpy.context.scene.frame_set(frame)
    assert abs(rig.pose.bones["knee_l"]["test_channel"] - value) < .0001
assert bpy.ops.xbone.edit_source_guide() == {'FINISHED'}
bpy.ops.object.mode_set(mode='OBJECT')
guide.data.bones["leg_L0"]["div0"] = 3
assert bpy.ops.xbone.build_rig() == {'FINISHED'}
assert rig.data.bones["knee_l"]["xbiped_legacy_name"] == "leg_L0_5_jnt"
assert abs(obj.vertex_groups["knee_l"].weight(0) - .8) < 1e-6
assert rig.data.bones["thigh_roll_03_l"].parent.name == "thigh_roll_02_l"
print("XBiped legacy migration, conflict preflight, keyed paths and variable leg divisions passed")


def check_hip_support(rig, side):
    pose = rig.pose.bones
    comp = "leg_" + side + "0"
    suffix = side.lower()
    ctl = pose["IK." + comp + "_ankle"]
    rig[ctl["blend_property"]] = 0.
    update(rig)
    fk = pose["FK." + comp]
    rest_fk = fk.matrix.copy()
    support = pose["hip_outward_" + suffix]
    end = pose["MCH.HipOutwardEnd." + suffix]
    lower = pose["hip_downward_" + suffix]
    lower_end = pose["MCH.HipDownwardEnd." + suffix]
    back = pose["hip_backward_" + suffix]
    back_end = pose["MCH.HipBackwardEnd." + suffix]
    thigh = pose["thigh_" + suffix]
    # The procedural supports keep their original Y-length solver frames.
    # Weigh the probe mesh to the public X-forward bones and compare against
    # those original animated endpoints throughout the test.
    public = {pose[b.bone["xbiped_skin_input"]].name: b for b in pose if "xbiped_skin_input" in b.bone}
    def source(b):
        return pose[b.bone["xbiped_skin_input"]]
    support, lower, back = map(source, (support, lower, back))
    fold_rest_axis = Vector((0, -1, 0))
    close((lower.bone.tail_local - lower.bone.head_local).normalized(), fold_rest_axis, "fold rest axis")
    close((lower.tail - lower.head).normalized(), fold_rest_axis, "neutral fold direction")
    close((back.bone.tail_local - back.bone.head_local).normalized(), Vector((0, 1, 0)), "+Y rest axis")
    assert public[back.name].parent.name == "pelvis" and not back_end.bone.use_deform
    assert public[lower.name].parent.name == "pelvis" and not lower_end.bone.use_deform
    opposite = pose["hip_outward_" + ("r" if side == "L" else "l")]
    assert public[support.name].parent.name == "pelvis" and not end.bone.use_deform
    rest_length = support.bone.length
    outward = (support.tail - support.head).normalized()
    assert outward.x * (1 if side == "L" else -1) > .99
    hip = pose[comp]
    reverse = source(pose["hip_reverse_" + suffix])
    parents = (support, lower, back, reverse)
    tips = [source(pose[f"hip_{direction}_tip_{suffix}"]) for direction in ("outward", "downward", "backward", "reverse")]
    for parent, tip in zip(parents, tips):
        assert public[tip.name].parent == public[parent.name] and public[tip.name].bone.use_deform
        close(public[parent.name].bone.matrix_local.col[0].xyz,
              (tip.bone.head_local - parent.bone.head_local).normalized(), "X-forward hip support")
        assert abs(tip.bone.length / parent.bone.length - .15) < 1e-4
        close(tip.bone.head_local, parent.bone.tail_local, "connected hip tip at rest")
    down = (pose["MCH.Curve." + comp + ".femoralPivot"].head - hip.head).normalized()
    axis = down.cross(outward).normalized()
    mesh = bpy.data.meshes.new("Outer hip skin")
    mesh.from_pydata([b.bone.tail_local for b in (*parents, *tips)], [], [])
    obj = bpy.data.objects.new(mesh.name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.matrix_world = rig.matrix_world
    for i, bone in enumerate((*parents, *tips)):
        obj.vertex_groups.new(name=public[bone.name].name).add([i], 1, 'REPLACE')
    obj.modifiers.new("Bind", 'ARMATURE').object = rig

    def check_thigh_follow(scale):
        parent = support.parent
        pelvis_delta = parent.matrix.to_quaternion() @ parent.bone.matrix_local.to_quaternion().inverted()
        thigh_delta = thigh.matrix.to_quaternion() @ thigh.bone.matrix_local.to_quaternion().inverted()
        vertices = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices
        for i, bone in enumerate(parents):
            rest_rot = bone.bone.matrix_local.to_quaternion()
            relative = rest_rot.inverted() @ pelvis_delta.inverted() @ thigh_delta @ rest_rot
            locked = ctl["hip_support_x_only"]
            if locked:
                angle = relative.to_swing_twist('X')[1] + bone.rotation_euler.x
                local = Quaternion((1, 0, 0), angle)
            else:
                local = relative @ bone.rotation_euler.to_quaternion()
            orientation = pelvis_delta @ rest_rot @ local
            assert abs(orientation.dot(bone.matrix.to_quaternion())) > .99999, bone.name
            assert tuple(public[bone.name].lock_rotation) == (False, locked, locked)
            expected = hip.head + orientation @ Vector((0, bone.bone.length * bone.scale.y, 0))
            close(bone.head, hip.head, "hip pivot")
            close(bone.tail, expected, "local X extension")
            close(vertices[i].co, expected, "weighted skin follows hip support")
            tip = tips[i]
            close(tip.head, expected, "tip follows parent tail")
            close(tip.tail, expected + (bone.tail - bone.head) * .15, "tip inherits stretch once")
            close(vertices[len(parents) + i].co, tip.tail, "weighted tip vertex")
        assert abs(lower.scale.y - scale) < 1e-4

    assert ctl["hip_support_x_only"]
    assert ctl["hip_outward_start"] == 90. and ctl["hip_outward_full"] == 180.
    ctl["hip_outward_start"], ctl["hip_outward_full"] = 60., 135.
    ctl["hip_downward_start"], ctl["hip_downward_full"], ctl["hip_downward_max_scale"] = 80., 115., 2.
    ctl["hip_backward_start"], ctl["hip_backward_full"], ctl["hip_backward_max_scale"] = 60., 135., 1.8
    reverse_axis = (hip.bone.head_local - pose[comp + "_knee"].bone.head_local).normalized()
    close((reverse.bone.tail_local - reverse.bone.head_local).normalized(), reverse_axis, "reverse rest axis")
    for bone in (support, lower, back, reverse):
        assert abs(bone.bone.length - .12 * (hip.bone.head_local - pose[comp + "_knee"].bone.head_local).length) < 1e-6
    ctl["hip_reverse_start"], ctl["hip_reverse_full"], ctl["hip_reverse_max_scale"] = 60., 135., 1.5
    for angle, scale in ((0, 1), (59, 1), (60, 1), (97.5, 1.25), (135, 1.5), (165, 1.5), (0, 1)):
        frame = Matrix.Rotation(math.radians(angle), 4, axis) @ rest_fk
        frame.translation = rest_fk.translation
        fk.matrix = frame
        update(rig)
        assert abs(support.length / rest_length - scale) < 1e-4, (angle, support.scale[:])
        assert abs(opposite.scale.y - 1) < 1e-4
        close(support.head, hip.head, "fixed hip pivot")
        lower_scale = 1 if angle <= 80 else 2 if angle >= 115 else 1.5
        assert abs(lower.scale.y - lower_scale) < 1e-4
        assert abs(back.scale.y - (1 + 1.6 * (scale - 1))) < 1e-4
        check_thigh_follow(lower_scale)
        assert abs(reverse.scale.y - scale) < 1e-4
        vertices = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices
        close(vertices[len(parents)].co, end.head, "outer hip tip display endpoint")
        if angle == 97.5:
            assert bpy.ops.xbone.match_limb(control=ctl.name, mode='IK') == {'FINISHED'}
            update(rig)
            assert abs(support.scale.y - scale) < 1e-4
            assert abs(lower.scale.y - lower_scale) < 1e-4
            assert abs(back.scale.y - 1.4) < 1e-4
            check_thigh_follow(lower_scale)
            ctl["hip_support_x_only"] = False
            update(rig)
            check_thigh_follow(lower_scale)
            assert tuple(opposite.lock_rotation) == (False, True, True)
            ctl["hip_support_x_only"] = True
            ctl["hip_downward_max_scale"] = 1.
            update(rig)
            assert abs(lower.scale.y - 1) < 1e-4 and abs(support.scale.y - scale) < 1e-4
            assert abs(back.scale.y - 1.4) < 1e-4
            check_thigh_follow(1.)
            ctl["hip_downward_max_scale"] = 2.
            ctl["hip_outward_max_scale"] = 1.
            update(rig)
            assert abs(support.length - rest_length) < 1e-5
            ctl["hip_outward_max_scale"] = 2.
            update(rig)
            assert abs(support.scale.y - 1.5) < 1e-4
            ctl["hip_outward_full"] = ctl["hip_outward_start"]
            update(rig)
            assert abs(support.scale.y - 1) < 1e-4
            ctl["hip_outward_full"] = 135.
            ctl["hip_outward_max_scale"] = 1.5
            assert bpy.ops.xbone.match_limb(control=ctl.name, mode='FK') == {'FINISHED'}
    # A quarter turn about armature X carries the rest -Y shaft toward -Z.
    frame = Matrix.Rotation(math.radians(90), 4, 'X') @ rest_fk
    frame.translation = rest_fk.translation
    fk.matrix = frame
    update(rig)
    assert (lower.tail - lower.head).normalized().z < -.95
    check_thigh_follow(lower.scale.y)
    # Axial twist and moving the entire character must not activate a hip support.
    frame = Matrix.Rotation(math.radians(150), 4, down) @ rest_fk
    frame.translation = rest_fk.translation
    fk.matrix = frame
    update(rig)
    assert abs(support.scale.y - 1) < 1e-4
    check_thigh_follow(1.)
    # Rotation limits also apply to values assigned directly or via animation.
    for bone in (support, lower, back, reverse):
        bone.rotation_euler = (.24, -.21, .17)
    update(rig)
    check_thigh_follow(1.)
    ctl["hip_support_x_only"] = False
    update(rig)
    check_thigh_follow(1.)
    ctl["hip_support_x_only"] = True
    for bone in (support, lower, back, reverse):
        bone.rotation_euler = (0, 0, 0)
    fk.matrix = rest_fk
    update(rig)


def check_bisector(rig, comp, kind, tip_name, pivot):
    p = rig.pose.bones
    mid_name = comp + "_" + kind
    tip_name = comp + "_" + tip_name
    ctl, fk = p["IK." + tip_name], p["FK." + mid_name]
    prefix = kind + "_outer"
    output = p[prefix + "_" + comp[-2].lower()]
    support = p[output.bone["xbiped_skin_input"]]
    rig[ctl["blend_property"]] = 0.
    ctl[prefix + "_start"], ctl[prefix + "_full"], ctl[prefix + "_max_scale"] = 60., 150., 2.
    update(rig)
    proximal, mid, tip = p["MCH.Curve." + comp + "." + pivot + "Pivot"], p[mid_name], p[tip_name]
    def segments():
        return (proximal.head - p[comp].head).normalized(), (tip.head - mid.head).normalized()
    u, v = segments()
    axis = u.cross(v).normalized()
    rest = fk.matrix.copy()
    skin = bpy.data.meshes.new("Bisector skin")
    supports = [(output, support)]
    if kind == "knee":
        inner_output = p["knee_inner_" + comp[-2].lower()]
        inner = p[inner_output.bone["xbiped_skin_input"]]
        supports.append((inner_output, inner))
        assert inner_output.parent == output.parent
        close(inner.bone.tail_local - inner.bone.head_local, support.bone.head_local - support.bone.tail_local,
              "opposing knee supports at rest")
    skin.from_pydata([bone.bone.tail_local for _, bone in supports], [], [])
    obj = bpy.data.objects.new(skin.name, skin)
    bpy.context.collection.objects.link(obj)
    obj.matrix_world = rig.matrix_world
    for i, (public, _) in enumerate(supports):
        obj.vertex_groups.new(name=public.name).add([i], 1, 'REPLACE')
    obj.modifiers.new("Bind", 'ARMATURE').object = rig

    def verify(angle, length_ratio):
        a, b = segments()
        assert abs(math.degrees(a.angle(b)) - angle) < .15
        assert abs(support.scale.y - length_ratio) < .002
        if angle <= 8:
            assert support.constraints[-1].influence < 1e-5
        elif angle == 11.5:
            assert abs(support.constraints[-1].influence - .5) < .002
        close(support.head, (proximal.head + mid.head) * .5, "bend center", .0003)
        if angle >= 15:
            assert (support.tail - support.head).normalized().dot((a - b).normalized()) > .999
        if kind == "knee":
            close(inner.head, support.head, "shared knee pivot")
            close((inner.tail - inner.head).normalized(), (support.head - support.tail).normalized(),
                  "opposing knee supports", .0003)
            assert abs(inner.scale.y - (1 + (length_ratio - 1) * .5)) < .002
        vertices = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices
        for i, (public, bone) in enumerate(supports):
            close(vertices[i].co, bone.tail, ("weighted bend support", public.name), .0003)

    for angle, ratio in ((0, 1), (4, 1), (8, 1), (11.5, 1), (15, 1), (60, 1), (105, 1.5), (150, 2), (30, 1)):
        frame = Matrix.Rotation(math.radians(angle) - u.angle(v), 4, axis) @ rest
        frame.translation = rest.translation
        fk.matrix = frame
        update(rig)
        verify(angle, ratio)
        if angle == 105:
            for mode in ('IK', 'FK'):
                assert bpy.ops.xbone.match_limb(control=ctl.name, mode=mode) == {'FINISHED'}
                update(rig)
                verify(angle, ratio)


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.xbone.biped_guide(template='xbiped')
bpy.ops.xbone.build_rig()
rig = bpy.context.object
rig.rotation_euler.x = math.radians(112)
rig.location = (2, 3, 4)
rig.scale = (1.3, 1.3, 1.3)
for side in "LR":
    check_hip_support(rig, side)
    check_bisector(rig, "leg_" + side + "0", "knee", "ankle", "femoral")
    check_bisector(rig, "arm_" + side + "0", "elbow", "wrist", "humeral")
assert not any(not f.driver.is_valid for f in rig.animation_data.drivers)
print("XBiped lateral hip supports: thresholds, actual skin deformation, IK/FK and independent gains passed")

# A fitted guide can have a tiny sideways offset even with a forward knee pole
# or a backward elbow pole. The near-straight bisector alone would point sideways.
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.xbone.biped_guide(template='xbiped')
guide = bpy.context.object
bpy.ops.object.mode_set(mode='EDIT')
edit = guide.data.edit_bones
limbs = [(f"{kind}_{s}0", mid, end) for s in "LR"
         for kind, mid, end in (("leg", "knee", "ankle"), ("arm", "elbow", "wrist"))]
for comp, mid, end in limbs:
    a, b, c = (edit[n].head.copy() for n in (comp, comp + "_" + mid, comp + "_" + end))
    along = (c - a).normalized()
    lateral = along.cross(b - a).normalized()
    pivot = a + along * (b - a).dot(along) + lateral * (.015 * (b - a).length)
    edit[comp + "_" + mid].translate(pivot - b)
bpy.ops.object.mode_set(mode='OBJECT')
bpy.ops.xbone.build_rig()
rig = bpy.context.object
for comp, mid, end in limbs:
    bones = rig.data.bones
    a, b, c = (bones[n].head_local for n in (comp, comp + "_" + mid, comp + "_" + end))
    upper, lower = (b - a).normalized(), (c - b).normalized()
    along = (upper + lower).normalized()
    pole = bones["Pole." + comp + "_" + mid].head_local - b
    expected = (pole - along * pole.dot(along)).normalized()
    assert expected.dot((upper - lower).normalized()) < .5
    support = rig.pose.bones[mid + "_outer_" + comp[-2].lower()]
    close(support.bone.matrix_local.col[0].xyz.normalized(), expected, "rest pole direction")
    close(support.matrix.col[0].xyz.normalized(), expected, "neutral pose pole direction")
