# SPDX-License-Identifier: GPL-2.0-or-later
"""Two-center elbow and knee flexion for XBiped. All runtime evaluation uses native constraints and drivers."""

from dataclasses import dataclass
import math
from mathutils import Matrix, Quaternion, Vector

from .limb_parameters import drive
from .builder import copy_pose
from . import biped_display


# An artistic profile in character proportions. The slider scales the peak
# displacement of the lower segment relative to the upper segment.
BASE_TRAVEL = 0.035  # fraction of lower segment length at unit gain
MAX_GAIN = 4
BEND_POLE_LIMIT = 8.0
BEND_BISECTOR_FULL = 15.0


@dataclass(frozen=True)
class Limb:
    joint: str
    upper: str
    lower: str
    follow: str
    upper_pivot: str
    twist: str


KNEE = Limb("knee", "Femur", "tibia", "Thigh", "femoral", "knee_internal_rotation")
ELBOW = Limb("elbow", "Humerus", "ulna", "UpperArm", "humeral", "forearm_rotation")


def limb(comp):
    return ELBOW if comp.startswith("arm_") else KNEE


def set_limb_defaults(guide):
    """Migrate the inherited Shifter limit once; retain edited XBiped guide settings."""
    for bone in guide.data.bones:
        if bone.get("ik_limb") not in {"leg_L0", "leg_R0", "arm_L0", "arm_R0"}:
            continue
        if "maxstretch" not in bone:
            bone["maxstretch"] = 1.0
        ui = bone.id_properties_ui("maxstretch")
        if ui.as_dict()["default"] != 1.0:
            if bone["maxstretch"] == 1.5:
                bone["maxstretch"] = 1.0
            ui.update(min=1, default=1.0)


def support_bone(arm, name, head, tail, parent, collection, deform=False):
    bone = arm.edit_bones.new(name)
    bone.head, bone.tail, bone.parent = head, tail, parent
    bone.use_deform = deform
    for group in list(bone.collections):
        group.unassign(bone)
    arm.collections[collection].assign(bone)
    return bone


def create_hip_supports(arm, guide):
    """Build the lateral hip support and opposing thigh-following supports."""
    legs = {b["ik_limb"]: b for b in guide.data.bones if b.get("ik_limb") in {"leg_L0", "leg_R0"}}
    hips = {comp: tip.parent.parent for comp, tip in legs.items()}
    lateral = (hips["leg_L0"].head_local - hips["leg_R0"].head_local).normalized()
    if not lateral.length_squared:
        lateral = Vector((1, 0, 0))
    # "downward" names the support's role in the lifted pose. Both sides start
    # along armature-local -Y and inherit the corresponding thigh's rotation.
    fold_rest_axis = Vector((0, -1, 0))
    edit = arm.edit_bones
    pelvis = edit["spine_C0_0_jnt"]
    bindings = []

    for comp, tip in legs.items():
        hip = hips[comp]
        side = comp[-2].lower()
        down = tip.parent.head_local - hip.head_local
        outward = lateral if side == 'l' else -lateral
        length = .12 * down.length
        start = hip.head_local
        supports = []
        for direction, axis in (("outward", outward), ("downward", fold_rest_axis), ("backward", -fold_rest_axis),
                                ("reverse", -down.normalized())):
            support = support_bone(arm, f"hip_{direction}_{side}", start, start + axis * length, pelvis, "Skeleton", True)
            extension = axis * length * .15
            tip_bone = support_bone(arm, f"hip_{direction}_tip_{side}", support.tail,
                                    support.tail + extension, support, "Skeleton", True)
            # XBone draws the short skin segment between the tip joint and this display endpoint.
            end = support_bone(arm, f"MCH.Hip{direction.title()}End.{side}", tip_bone.tail,
                               tip_bone.tail + extension * .15, tip_bone, "Skeleton")
            end.hide_select = True
            supports.append(("hip_" + direction, support.name))
        frame = support_bone(arm, "MCH.HipRest." + side, start, start + down, pelvis, "Mechanism")
        probe = support_bone(arm, "MCH.ThighDirection." + side, (0, 0, 0), (0, .01, 0), None, "Mechanism")
        bindings.append((comp, tip.name, hip.name, supports, frame.name, probe.name))

    return bindings


def configure_hip_supports(rig, bindings):
    pose = rig.pose.bones
    for comp, tip, hip, supports, frame, probe in bindings:
        copy_pose(pose[frame], rig, hip, 'COPY_LOCATION')
        # Use the femur end before knee glide. Its Y coordinate in the reference
        # frame gives the cosine of the swing after dividing by the thigh length.
        sample = copy_pose(pose[probe], rig, "MCH.Curve." + comp + ".femoralPivot", 'COPY_LOCATION')
        sample.target_space = 'CUSTOM'
        sample.space_object, sample.space_subtarget = rig, frame
        control = pose["IK." + tip]
        control["hip_support_x_only"] = True
        control.id_properties_ui("hip_support_x_only").update(
            default=True, description="Limit this leg's four hip supports to rotation about their own local X axes")
        axis_switch = {"locked": (control, "hip_support_x_only")}
        angle = "degrees(acos(clamp(y/max(1e-8,sqrt(x*x+y*y+z*z)),-1,1)))"
        for prefix, support in supports:
            copy_pose(pose[support], rig, hip, 'COPY_LOCATION')
            bone = pose[support]
            bone.rotation_mode = 'XYZ'
            bone.lock_rotation = (False, True, True)
            for axis in (1, 2):
                drive(bone, "lock_rotation", "locked", axis_switch, axis)
            follow = copy_pose(bone, rig, comp + "_0_jnt", 'TRANSFORM')
            follow.owner_space, follow.target_space = 'LOCAL', 'LOCAL_OWNER_ORIENT'
            follow.map_from = follow.map_to = 'ROTATION'
            follow.from_rotation_mode = 'SWING_TWIST_X'
            follow.from_min_x_rot = follow.to_min_x_rot = -math.pi
            follow.from_max_x_rot = follow.to_max_x_rot = math.pi
            follow.mix_mode_rot = 'ADD'
            drive(follow, "influence", "locked", axis_switch)
            free = copy_pose(bone, rig, comp + "_0_jnt", 'COPY_ROTATION')
            free.owner_space, free.target_space = 'LOCAL', 'LOCAL_OWNER_ORIENT'
            free.mix_mode = 'BEFORE'
            drive(free, "influence", "1-locked", axis_switch)
            limit = bone.constraints.new('LIMIT_ROTATION')
            limit.owner_space = 'LOCAL'
            limit.use_limit_y = limit.use_limit_z = True
            limit.use_transform_limit = True
            drive(limit, "influence", "locked", axis_switch)
            driver = stretch_driver(pose[support], control, prefix, angle, 90., 180.)
            for axis in "XYZ":
                var = driver.variables.new()
                var.name, var.type = axis.lower(), 'TRANSFORMS'
                target = var.targets[0]
                target.id, target.bone_target = rig, probe
                target.transform_space, target.transform_type = 'LOCAL_SPACE', 'LOC_' + axis


def stretch_driver(bone, control, prefix, angle, start, full, variables=None):
    inputs = dict(variables or {})
    for suffix, var, value in (("_start", "a", start), ("_full", "b", full)):
        key = prefix + suffix
        control[key] = value
        control.id_properties_ui(key).update(min=0., max=180., default=value)
        inputs[var] = (control, key)
    maximum = prefix + "_max_scale"
    control[maximum] = 1.5
    control.id_properties_ui(maximum).update(min=1., soft_max=3., default=1.5,
                                             description="Peak length multiplier; 1 disables extension")
    inputs["m"] = (control, maximum)
    return drive(bone, "scale", f"1+max(0,m-1)*smoothstep(a,b,{angle}) if b>a else 1", inputs, 1)


def create_bend_supports(arm, guide):
    bindings = []
    for tip in guide.data.bones:
        comp = tip.get("ik_limb")
        if comp not in {"leg_L0", "leg_R0", "arm_L0", "arm_R0"}:
            continue
        mid, root = tip.parent, tip.parent.parent
        pivot = mid.head_local
        upper, lower = pivot - root.head_local, tip.head_local - pivot
        ray_length = min(upper.length, lower.length)
        length = .12 * ray_length
        u, v = upper.normalized(), lower.normalized()
        spec = limb(comp)
        side = comp[-2].lower()
        outer = u - v
        if u.dot(v) >= math.cos(math.radians(BEND_POLE_LIMIT)):
            # Near extension the geometric bend plane is ill-conditioned. Use
            # the authored pole projected perpendicular to the limb's mid-axis.
            along = (u + v).normalized()
            pole = arm.edit_bones["Pole." + mid.name].head - pivot
            outer = pole - along * pole.dot(along)
            if outer.length <= ray_length * 1e-6:
                facing = Vector((0, -1 if spec == KNEE else 1, 0))
                outer = facing - along * facing.dot(along)
                if outer.length < 1e-6:
                    outer = along.orthogonal()
        outer.normalize()
        parent = arm.edit_bones[comp + "_0_jnt"]
        supports = []
        directions = [("outer", outer, 'TRACK_Y')]
        if spec == KNEE:
            directions.append(("inner", -outer, 'TRACK_NEGATIVE_Y'))
        for label, direction, track_axis in directions:
            name = f"{spec.joint}_{label}_{side}"
            support = support_bone(arm, name, pivot, pivot + direction * length, parent, "Skeleton", True)
            end = support_bone(arm, "MCH." + name + ".end", support.tail,
                               support.tail + direction * length * .15, support, "Skeleton")
            end.hide_select = True
            supports.append((name, track_axis))

        def ray(label, point, axis):
            return support_bone(arm, "MCH." + comp + ".bisector" + label,
                                point, point + axis * ray_length, None, "Mechanism").name
        rays = (ray("Upper", pivot, u), ray("Lower", pivot, -v))
        y_axis = Vector((0, 1, 0))
        proximal = "MCH.Curve." + comp + "." + spec.upper_pivot + "Pivot"
        # Fitted guides can have a solver offset at neutral. Bind the four
        # anatomical pivots like the skin skeleton so a straight control pose
        # does not deform any vertices merely because the guide was fitted.
        pivots = tuple((ray(label, point, y_axis), source) for label, point, source in (
            ("Root", root.head_local, root.name), ("UpperPivot", pivot, proximal),
            ("LowerPivot", pivot, mid.name), ("Tip", tip.head_local, tip.name)))
        center = ray("Center", pivot, y_axis)
        target = ray("Aim", pivot + outer * length, y_axis)
        probe = ray("Delta", Vector((0, 0, 0)), y_axis)
        bindings.append((comp, tip.name, supports, pivots, rays, center, target, probe, ray_length))
    return bindings


def configure_bend_supports(rig, bindings):
    pose = rig.pose.bones
    bind_points = []
    for comp, tip, supports, pivots, rays, center, target, probe, length in bindings:
        for marker, source in pivots:
            copy_pose(pose[marker], rig, source)
            bind_points.append(marker)
        root, proximal, mid, terminal = (marker for marker, _ in pivots)
        for ray, pivot, point in zip(rays, (proximal, mid), (root, terminal)):
            copy_pose(pose[ray], rig, pivot, 'COPY_LOCATION')
            copy_pose(pose[ray], rig, point, 'DAMPED_TRACK').track_axis = 'TRACK_NEGATIVE_Y'
        # The difference of the two unit segment directions points out of the bend.
        # Averaging equal-length ray tips cancels any upper/lower length disparity.
        for owner, fraction in ((center, 0.), (target, 1.)):
            for ray, influence in zip(rays, (1., .5)):
                c = copy_pose(pose[owner], rig, ray, 'COPY_LOCATION')
                c.head_tail, c.influence = fraction, influence
        delta = pose[probe]
        local = copy_pose(delta, rig, target, 'COPY_LOCATION')
        local.target_space = 'CUSTOM'
        local.space_object, local.space_subtarget = rig, center
        delta["bend_degrees"] = 0.
        # |(u-v)/2| = sin(bend/2), measured in armature space independently of object scale.
        driver = drive(delta, '["bend_degrees"]',
                       f"2*degrees(asin(clamp(sqrt(x*x+y*y+z*z)/{length:.12g},0,1)))", {})
        for axis in "XYZ":
            var = driver.variables.new()
            var.name, var.type = axis.lower(), 'TRANSFORMS'
            t = var.targets[0]
            t.id, t.bone_target = rig, probe
            t.transform_space, t.transform_type = 'LOCAL_SPACE', 'LOC_' + axis
        inputs = {"bend": (delta, "bend_degrees")}
        for name, track_axis in supports:
            support = pose[name]
            copy_pose(support, rig, center, 'COPY_LOCATION')
            aim = copy_pose(support, rig, target, 'DAMPED_TRACK')
            aim.track_axis = track_axis
            drive(aim, "influence", f"smoothstep({BEND_POLE_LIMIT},{BEND_BISECTOR_FULL},bend)", inputs)
            stretch_driver(support, pose["IK." + tip], name.rsplit("_", 1)[0], "bend", 60., 150., inputs)
    return bind_points


def create_fk(edit, helper, comp, tip, pole_direction):
    spec = limb(comp)
    root, mid_joint = tip.parent.parent, tip.parent
    upper_end = mid_joint.head_local - root.head_local
    lower_start = tip.head_local - mid_joint.head_local
    y = lower_start.normalized()
    x = (pole_direction - y * pole_direction.dot(y)).normalized()
    if not x.length_squared:
        x = y.orthogonal().normalized()
    basis = Matrix((x, y, x.cross(y))).transposed().to_4x4()
    fk_upper, fk_lower, fk_tip = (edit["FK." + bone.name] for bone in (root, mid_joint, tip))

    def marker(label, position, parent):
        frame = basis.copy()
        frame.translation = position
        return helper(comp + "." + label, frame, parent)

    # A positive local X bend counter-rotates the upper segment and folds the lower segment
    # back. Both segments stay rigid and the original FK channels remain additive.
    hinge = Matrix((x.cross(y), y, -x)).transposed().to_4x4()
    hinge.translation = fk_upper.head
    upper_follow = helper(comp + ".fk" + spec.follow + "Follow", hinge, fk_upper)
    hinge.translation = fk_lower.head
    control = edit.new("FK." + comp + "_" + spec.joint + "_bend")
    control.head, control.tail = fk_lower.head, fk_lower.head + y * lower_start.length * 0.21
    control.matrix = hinge
    control.parent = upper_follow
    control.use_deform = False
    for coll in list(control.collections):
        coll.unassign(control)
    for coll in fk_lower.collections:
        coll.assign(control)
    fk_lower.parent = control
    edit["MCH.FKOutput." + root.name].parent = upper_follow
    center = marker("fk" + spec.upper, fk_lower.head, upper_follow)
    up = marker("fkUpperRay", fk_lower.head + upper_end.normalized() * lower_start.length, center)
    end = marker("fkLowerRay", fk_lower.head + lower_start, fk_lower)
    axes = marker("fkGlideAxes", fk_lower.head, fk_lower)
    slider = marker("fk" + spec.lower.capitalize(), fk_lower.head, axes)
    pivot = helper(comp + ".fkPivot", fk_lower.matrix.copy(), fk_lower)
    edit["MCH.FKOutput." + mid_joint.name].parent = pivot
    fk_tip.parent = pivot
    for label in ("fkDelta", "ikDelta", "glideDelta"):
        helper(comp + "." + label, Matrix.Identity(4), None)
    return (fk_lower.name, center.name, up.name, end.name, axes.name, slider.name, pivot.name, lower_start.length)


def configure_bend(rig, comp, target, lower_length):
    spec = limb(comp)
    bend = rig.pose.bones["FK." + comp + "_" + spec.joint + "_bend"]
    bend.rotation_mode = 'XYZ'
    bend.lock_location = bend.lock_scale = (True, True, True)
    bend.lock_rotation = (False, True, True)
    # Outboard arc on the side of the joint, clear of the central mid control.
    lateral = lower_length * .19 * (1 if comp.endswith("L0") else -1)
    radius = lower_length * .16
    arc = [(lateral, radius * math.cos(t), radius * math.sin(t))
           for t in (math.radians(i) for i in range(-60, 211, 9))]
    base = arc[-3]
    arrow = [(base[0] - radius * .18, base[1], base[2]), arc[-1],
             (base[0] + radius * .18, base[1], base[2])]
    widget = biped_display.shape(bend.name, [arc, arrow])
    biped_display.configure(bend, widget, 18 if comp.endswith("L0") else 14)
    target[spec.joint + "_fk_control"] = bend.name
    bend["limb_control"] = target.name
    follow = rig.pose.bones["MCH.Triangle." + comp + ".fk" + spec.follow + "Follow"]
    follow.rotation_mode = 'XYZ'
    driver = follow.driver_add("rotation_euler", 0).driver
    var = driver.variables.new()
    var.name = "bend"
    var.targets[0].id = rig
    # The raw animator channel is independent of the parent's evaluated pose.
    var.targets[0].data_path = bend.path_from_id("rotation_euler") + "[0]"
    driver.expression = "-0.1*bend"
    driver = bend.driver_add("hide").driver
    var = driver.variables.new()
    var.name = "blend"
    var.targets[0].id = rig
    var.targets[0].data_path = '["' + target["blend_property"] + '"]'
    driver.expression = "blend >= 1"


def match_pole(rig, target, matrices):
    """Recover the input pole from the bend plane before roll and reverse."""
    root, lower_start, end_point = (m.translation for m in matrices)
    comp = rig.pose.bones[target["joints"][-1]].bone["ik_limb"]
    upper_end = lower_start + rig.pose.bones["MCH.Triangle." + comp + ".glideDelta"].head
    axis = (end_point - root).normalized()
    radial = upper_end - root - axis * (upper_end - root).dot(axis)
    if radial.length_squared < 1e-12 or not axis.length_squared:
        return rig.pose.bones[target["pole_control"]].head.copy()
    sign = 1 if comp.endswith("R0") else -1
    cancel_roll = Quaternion(axis, -math.radians(target["roll"]) * sign)
    direction = cancel_roll @ radial.normalized()
    if target["reverse"] > 0.5:
        direction.negate()
    radius = radial.length + 0.6 * ((upper_end - root).length + (end_point - lower_start).length)
    return upper_end - radial + direction * radius


def align_neutral_elbows(rig, layer):
    """Fit the IK bend plane and twist frames to the evaluated neutral FK arm."""
    pose = rig.pose.bones
    targets = [p for p in pose if p.get("elbow_glide_pivot") and p.get("ik_match_frames")]
    if not targets:
        return
    blends = {t["blend_property"]: rig[t["blend_property"]] for t in targets}
    try:
        for key in blends:
            rig[key] = 0.0
        rig.update_tag()
        layer.update()
        references = [[pose[n].matrix.copy() for n in t["joints"]] for t in targets]
        for target, matrices in zip(targets, references):
            pole = pose[target["pole_control"]]
            frame = pole.matrix.copy()
            frame.translation = match_pole(rig, target, matrices)
            angle = rig.data.bones[target["joints"][1]].get("xbone_elbow_pole_angle", 0.0)
            shoulder, _, wrist = (m.translation for m in matrices)
            axis = wrist - shoulder
            if angle and axis.length_squared > 1e-12:
                turn = Quaternion(axis.normalized(), angle)
                frame.translation = shoulder + turn @ (frame.translation - shoulder)
                for i in (0, 1):
                    matrices[i] = turn.to_matrix().to_4x4() @ matrices[i]
            pole.matrix = frame
        for key in blends:
            rig[key] = 1.0
        rig.update_tag()
        layer.update()
        for target, matrices in zip(targets, references):
            # A pole determines the elbow pivot, but leaves axial twist undetermined.
            for name, reference in zip(target["ik_match_frames"], matrices):
                frame = pose[name]
                aligned = reference.copy()
                aligned.translation = frame.head
                frame.matrix = aligned
                layer.update()
            if "wrist_rotation" in target:
                wrist = pose[target["wrist_rotation"]]
                offset = wrist.matrix.inverted_safe() @ pose[target["wrist_result"]].matrix
                wrist.matrix = matrices[-1] @ offset.inverted_safe()
                layer.update()
    finally:
        for key, value in blends.items():
            rig[key] = value
        rig.update_tag()
        layer.update()


def distance(owner, name, first, second):
    owner[name] = 0.0
    driver = owner.driver_add('["' + name + '"]').driver
    driver.type = 'AVERAGE'
    var = driver.variables.new()
    var.type = 'LOC_DIFF'
    for target, bone in zip(var.targets, (first, second)):
        target.id = owner.id_data
        target.bone_target = bone
    return owner, name


def solve(rig, target, comp, fk, calc, a, b, d, length):
    pose = rig.pose.bones
    prefix = "MCH.Triangle." + comp + "."
    mid_joint, center, up, end, axes, slider, pivot, rest_length = fk
    spec = limb(comp)
    glide = spec.joint + "_glide"
    configure_bend(rig, comp, target, rest_length)
    target[glide] = 1.0
    target.id_properties_ui(glide).update(min=0, max=MAX_GAIN, default=1.0,
                                                 description="Deep-flexion travel multiplier (1 = 3.5% of lower segment length)")
    target[spec.twist] = 6.0
    target.id_properties_ui(spec.twist).update(
        min=0.0, max=30.0, default=6.0, description="Peak inward rotation of the lower segment in degrees")
    target[spec.joint + "_glide_pivot"] = pivot
    copy_pose(pose[center], rig, mid_joint, 'COPY_LOCATION')
    aim = copy_pose(pose[axes], rig, end, 'DAMPED_TRACK')
    aim.track_axis = 'TRACK_Y'
    anterior = copy_pose(pose[axes], rig, up, 'LOCKED_TRACK')
    anterior.lock_axis, anterior.track_axis = 'LOCK_Y', 'TRACK_X'
    # Both direction rays originate at the FK bend pivot, including when the FK
    # control is translated. Twist alone must not change the measured bend.
    owner = pose[center]
    upper = distance(owner, "upper_ray", mid_joint, up)
    lower = distance(owner, "lower_ray", mid_joint, end)
    chord = distance(owner, "ray_chord", up, end)
    cos_fk = calc("fk_" + spec.joint + "_cos", "clamp((u*u+v*v-w*w)/max(1e-12,2*u*v),-1,1)", u=upper, v=lower, w=chord)
    gain = calc("glide_gain", f"clamp(g,0,{MAX_GAIN})", g=(target, glide))
    peak = calc("glide_peak", f"{BASE_TRAVEL}*b*g", b=b, g=gain)
    folded = peak
    profile = "smoothstep(-0.5,0.906307787,-c)"  # Elbow flexion from 60 to 155 degrees.
    profile_inputs = {}
    if spec == KNEE:
        target["knee_glide_start"] = 90.0
        target.id_properties_ui("knee_glide_start").update(
            min=0., max=180., default=90., description="Knee flexion in degrees at which sliding begins (0 = straight)")
        start = (target, "knee_glide_start")
        profile_inputs["start_cos"] = calc("glide_start_cos", "-cos(radians(min(start,90)))", start=start)
        profile_inputs["delay"] = calc("glide_delay", "radians(max(0,start-90))", start=start)
        # Keep a gradual ramp even when the animator delays onset until deep flexion.
        knee_profile = "smoothstep(start_cos,0.906307787,-cos(max(0,{}-delay)))"
        profile = knee_profile.format("acos(clamp(c,-1,1))")
        folded = calc("glide_folded", "p*" + knee_profile.format("pi"), p=peak, **profile_inputs)
    fk_weight = calc("glide_fk_weight", "g*" + profile, g=gain, c=cos_fk, **profile_inputs)
    drive(pose[slider], "location", f"{rest_length * BASE_TRAVEL:.12g}*w", {"w": fk_weight}, 0)
    copy_pose(pose[pivot], rig, slider, 'COPY_LOCATION')

    # H=root, F=upper end, T=lower start, A=effector. FT is perpendicular
    # to TA. Thus FA^2=b^2+s^2. Solve HFA, then recover T analytically.
    # The slide depends on the true angle between HF and TA. Fixed-point
    # refinement covers travel up to 14 percent of the lower segment.
    reach = calc("triangle_reach", "clamp(d,max(1e-7,sqrt((a-b)*(a-b)+p*p)),a+b)", d=d, a=a, b=b, p=folded)
    s = calc("glide_seed", "0.0")
    for i in range(7):
        effective = calc(f"glide_length_{i}", "sqrt(b*b+s*s)", b=b, s=s)
        projected = calc(f"glide_cos_{i}", "clamp((d*d-a*a-e*e)/max(1e-12,2*a*e),-1,1)",
                         d=reach, a=a, e=effective)
        cosine = calc(f"bend_cos_{i}", "(q*b-sqrt(max(0,1-q*q))*s)/max(1e-9,e)", q=projected, b=b, s=s, e=effective)
        s = calc(f"glide_{i}", "p*" + profile, p=peak, c=cosine, **profile_inputs)
    # The secondary axial rotation uses this same solved fraction. It acts
    # about the lower segment axis so the effector position and orientation stay pinned.
    ik_weight = calc("glide_ik_weight", f"s/max(1e-9,b*{BASE_TRAVEL})", s=s, b=b)
    weight_bone, _ = fk_weight
    coupling = spec.joint + "_coupling"
    weight_bone[coupling] = 0.0
    driver = drive(weight_bone, f'["{coupling}"]', "(f+(i-f)*blend)/max(1,g)",
                   {"f": fk_weight, "i": ik_weight, "g": gain})
    var = driver.variables.new()
    var.name = "blend"
    var.targets[0].id = rig
    var.targets[0].data_path = '["' + target["blend_property"] + '"]'
    along = calc("triangle_along", "clamp((a*a+d*d-b*b-s*s)/(2*d),-a,a)", a=a, b=b, d=reach, s=s)
    side = calc(spec.upper.lower() + "_x", "sqrt(max(0,a*a-y*y))*(-1 if r>0.5 else 1)", a=a, y=along, r=(target, "reverse"))
    # E=A-F=(-x,d-y). In the bend plane T=F+s*(s*E+b*perp(E))/(b^2+s^2).
    variables = {"s": s, "b": b, "x": side, "y": along, "d": reach, "r": (target, "reverse")}
    for axis, expr in enumerate(("x+s*(-s*x+b*(d-y)*(-1 if r>0.5 else 1))/max(1e-18,b*b+s*s)",
                                 "y+s*(s*(d-y)+b*x*(-1 if r>0.5 else 1))/max(1e-18,b*b+s*s)")):
        drive(pose[prefix + spec.lower], "location", f"({expr})*{length:.12g}", variables, axis)

    # Difference vectors keep the two roll-spline spans attached to their own
    # joint centers while preserving animator offsets on the shared mid control.
    for name, upper_end, lower_start in (("fkDelta", mid_joint, pivot), ("ikDelta", prefix + "mid", prefix + spec.lower)):
        delta = pose[prefix + name]
        copy_pose(delta, rig, upper_end, 'COPY_LOCATION')
        subtract = copy_pose(delta, rig, lower_start, 'COPY_LOCATION')
        subtract.use_offset = True
        subtract.invert_x = subtract.invert_y = subtract.invert_z = True
    delta = pose[prefix + "glideDelta"]
    copy_pose(delta, rig, prefix + "fkDelta", 'COPY_LOCATION')
    mix = copy_pose(delta, rig, prefix + "ikDelta", 'COPY_LOCATION')
    drv = mix.driver_add("influence").driver
    drv.type = 'AVERAGE'
    var = drv.variables.new()
    var.targets[0].id = rig
    var.targets[0].data_path = '["' + target["blend_property"] + '"]'
    return reach, along
