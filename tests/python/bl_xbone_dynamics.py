# SPDX-License-Identifier: GPL-2.0-or-later
"""Run in an XBone build. Pass -- --demo to open the interactive sample."""

import math
import sys
import tempfile
import time
import traceback
from pathlib import Path

import bpy
from bpy.app.translations import pgettext_data as data_
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts" / "startup"))
import xbone_dynamics as dynamics

if not hasattr(bpy.types.Object, "xbone_dynamics"):
    dynamics.register()


def mesh_object(name, verts, faces, color):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.color = (*color, 1)
    for p in mesh.polygons:
        p.use_smooth = True
    return obj


def make_demo(*, reset=True):
    if reset:
        bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.edit_object
    rig.name = data_("XBone Ponytail Preview")
    rig.show_in_front = True
    edits = rig.data.edit_bones
    edits.active.name = "Head"
    pivot = edits.active.head.copy()
    points = [Vector(p) + pivot for p in [(0.26, 0, 0.18), (0.49, 0, 0.20), (0.73, 0, 0.12),
                                            (0.95, 0, -0.02), (1.15, 0, -0.16), (1.34, 0, -0.25)]]
    names = [f"Hair.{i:02d}" for i in range(len(points))]

    def joint(parent, name, point):
        bpy.ops.armature.select_all(action='DESELECT')
        edits.active = edits[parent]
        edits.active.select = edits.active.select_head = edits.active.select_tail = True
        bpy.context.scene.cursor.location = point
        bpy.ops.armature.xbone_joint_add()
        edits.active.name = name

    for i, p in enumerate(points):
        joint(names[i-1] if i else "Head", names[i], p)
    shoulder = pivot + Vector((0.48, 0, -0.45))
    for name, y in (("Shoulder.L", -0.29), ("Shoulder.R", 0.29)):
        joint("Head", name, shoulder + Vector((0, y, 0)))
    bpy.ops.object.mode_set(mode='OBJECT')

    verts, faces = [], []
    for i, p in enumerate(points):
        radius = 0.09 * (1 - i / len(points)) + 0.012
        for k in range(12):
            angle = math.tau * k / 12
            verts.append(p + radius * Vector((0, math.cos(angle), math.sin(angle))))
            if i:
                a, b = (i-1)*12+k, (i-1)*12+(k+1)%12
                faces.append((a, b, b+12, a+12))
    faces.extend((tuple(reversed(range(12))), tuple(range(len(verts)-12, len(verts)))))
    hair = mesh_object(data_("Ponytail Skin"), verts, faces, (0.58, 0.2, 0.055))
    hair.parent = rig
    for i, name in enumerate(names):
        hair.vertex_groups.new(name=name).add(list(range(i*12, i*12+12)), 1, 'REPLACE')
    hair.modifiers.new("XBone", 'ARMATURE').object = rig
    for label, center, scale in ((data_("Head"), pivot, (.31, .27, .34)),
                                 (data_("Neck"), pivot + Vector((0.03, 0, -0.29)), (.15, .16, .22)),
                                 (data_("Upper Body"), pivot + Vector((0.12, 0, -0.55)), (.45, .40, .24)),
                                 (data_("Shoulders"), shoulder, (.16, .43, .16))):
        bpy.ops.mesh.primitive_uv_sphere_add(segments=32, ring_count=16, location=center)
        obj = bpy.context.object
        obj.name, obj.scale, obj.color = label, scale, (0.21, 0.42, 0.49, 1)
        obj.parent = rig
        group = obj.vertex_groups.new(name="Head")
        group.add(list(range(len(obj.data.vertices))), 1, 'REPLACE')
        obj.modifiers.new("XBone", 'ARMATURE').object = rig
        for poly in obj.data.polygons:
            poly.use_smooth = True

    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active = rig
    rig.select_set(True)
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    c = cfg.chains.add()
    c.root, c.tip = names[0], names[-1]
    collider = cfg.colliders.add()
    collider.shape, collider.bone, collider.end = 'CAPSULE', "Shoulder.L", "Shoulder.R"
    collider.radius = 0.16
    bpy.context.scene.cursor.location = pivot
    for area in bpy.context.screen.areas:
        if area.type == 'PROPERTIES':
            area.spaces.active.context = 'PHYSICS'
        if area.type == 'VIEW_3D':
            space = area.spaces.active
            space.shading.color_type = 'OBJECT'
            space.overlay.show_floor = space.overlay.show_cursor = False
            space.overlay.show_extras = False
            space.overlay.show_bones = True
            space.region_3d.view_location = pivot + Vector((0.47, 0, -0.12))
            space.region_3d.view_rotation = Vector((0, 1, -0.14)).to_track_quat('-Z', 'Y')
            space.region_3d.view_distance = 3.4
    return rig, hair


def verify_axial_elasticity():
    rig, hair = make_demo()
    layer = bpy.context.view_layer
    cfg = rig.xbone_dynamics
    cfg.colliders.clear()
    cfg.gravity = 0.
    chain = cfg.chains[0]
    group = dynamics.new_group(cfg)
    chain.group_id = group.name
    assert dynamics.axial_limits(chain) is None
    group.use_axial_elasticity = True
    group.max_stretch, group.max_compression = 25., 10.
    # Cover packed and reference solvers, plus independent inheritance of each setting.
    for override, scale, upper, lower in (
            (set(), (1., 1., 1.), 1.25, .9),
            ({'max_stretch'}, (1.2, .8, 1.1), 1.08, .9),
            ({'max_compression'}, (1., 1., 1.), 1.25, 1.),
            ({'use_axial_elasticity'}, (1., 1., 1.), 1., 1.)):
        chain.overrides = override
        chain.use_axial_elasticity = False
        chain.max_stretch, chain.max_compression = 8., 0.
        rig.location.x, rig.scale = 0., scale
        layer.update()
        assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
        preview = dynamics._session
        preview.tick(1)
        state = preview.chains[0]
        lengths = [(b - a).length for a, b in zip(state.positions, state.positions[1:])]
        root = state.names[0]
        for delta in (-.12, .24):
            rig.location.x += delta
            preview.tick(1)
            evaluated = rig.evaluated_get(layer.depsgraph)
            ratios = [(b-a).length / l for a, b, l in zip(state.positions, state.positions[1:], lengths)]
            assert min(ratios) >= lower - 1e-5 and max(ratios) <= upper + 1e-5, ratios
            assert abs((max(ratios) if delta < 0 else min(ratios)) - (upper if delta < 0 else lower)) < 1e-4
            for name, point in zip(state.names, state.positions):
                assert (evaluated.matrix_world @ evaluated.pose.bones[name].head - point).length < 1e-5
            # First ring has full root weight; check the actual Armature modifier output.
            deform = evaluated.pose.bones[root].matrix @ rig.data.bones[root].matrix_local.inverted()
            skin = hair.evaluated_get(layer.depsgraph)
            for i in range(12):
                assert (skin.data.vertices[i].co - deform @ hair.data.vertices[i].co).length < 1e-5
            assert tuple(rig.pose.bones[root].scale) == (1., 1., 1.)
        for _ in range(180):
            preview.tick(1)
        assert max(abs((b-a).length / l - 1.) for a, b, l in zip(state.positions, state.positions[1:], lengths)) < .002
        assert bpy.ops.xbone.dynamics_stop() == {'FINISHED'}
        skin = hair.evaluated_get(layer.depsgraph)
        assert max((v.co-w.co).length for v, w in zip(skin.data.vertices, hair.data.vertices)) < 1e-5


def verify_chain_stability(cfg):
    # Same reach, motion, material and timestep. Only the subdivision count changes.
    gravity = Vector((0, 0, -9.81))
    for segments in (6, 12, 24, 48):
        rest = [Vector((1.2 * i / segments, 0, 0)) for i in range(segments + 1)]
        chain = dynamics.ChainState([])
        chain.reset(rest)
        for _ in range(360):
            chain.advance(rest, cfg, gravity, [])
        largest_turn = 0.
        lag = 0.
        for frame in range(240):
            t = (frame + 1) * dynamics.STEP
            offset = Vector((0, .25 * math.sin(math.tau * t) if frame < 120 else 0, 0))
            pose = [p + offset for p in rest]
            before = chain.positions[-1] - chain.positions[-2]
            chain.advance(pose, cfg, gravity, [])
            after = chain.positions[-1] - chain.positions[-2]
            if frame < 120:
                lag = max(lag, abs(chain.positions[-1].y - offset.y))
            if frame >= 180:
                largest_turn = max(largest_turn, math.atan2(before.cross(after).length, before.dot(after)))
        assert lag > .01, ("no delayed motion", segments)
        assert math.degrees(largest_turn) < 3, (segments, math.degrees(largest_turn))
        assert max(abs((b - a).length - 1.2 / segments)
                   for a, b in zip(chain.positions, chain.positions[1:])) < 1e-5
    # A curved input with uneven spacing must remain at rest with no external force.
    pose = [Vector(p) for p in ((0, 0, 0), (.2, 0, 0), (.31, .09, 0), (.31, .09, .08))]
    chain.reset(pose)
    for _ in range(60):
        chain.advance(pose, cfg, Vector((0, 0, 0)), [])
    assert max((a-b).length for a, b in zip(pose, chain.positions)) < 2e-5


def verify_short_chain_substeps(cfg):
    # A curved skirt strand with a short first link can oscillate indefinitely
    # under gravity even with a completely stationary animated pose.
    pose = [Vector((0, .1, 1))]
    for i in range(10):
        angle = math.radians(42 / (1 + .45 * i))
        length = .018 + .001 * i
        pose.append(pose[-1] + Vector((0, math.sin(angle), -math.cos(angle))) * length)
    gravity = Vector((0, 0, -9.81))
    state = dynamics.ChainState([])
    state.reset(pose)
    peak = 0.
    for frame in range(300):
        before = state.positions[1] - state.positions[0]
        state.advance(pose, cfg, gravity, [])
        after = state.positions[1] - state.positions[0]
        if frame >= 240:
            peak = max(peak, math.degrees(math.atan2(before.cross(after).length, before.dot(after))))
    assert peak < .1, peak
    assert state.positions[0] == pose[0] and state.previous_dt == dynamics.STEP / 4

    # A long link needs just one step. Equivalent incoming velocities must
    # agree even if the previous frame used a different subdivision count.
    pose = [Vector((0, 0, 0)), Vector((0, 0, -.3))]
    results = []
    for last_dt in (dynamics.STEP, dynamics.STEP / 4):
        state = dynamics.ChainState([])
        state.reset(pose)
        state.previous_dt = last_dt
        state.previous[1].x -= .1 * last_dt
        state.advance(pose, cfg, gravity, [])
        assert state.previous_dt == dynamics.STEP
        results.append(state.positions[1])
    assert (results[0] - results[1]).length < 1e-6
    print("PASS: short-chain settling and velocity continuity across substep changes")


def verify_native_capsule_steps(cfg):
    from _xbone_collision import interpolate_capsules
    native = dynamics.native.chain_kernel() is not None
    rest = [Vector((i * .04, .01 * math.sin(i), .5 - i * .015)) for i in range(8)]
    gravity = Vector((0, 0, -9.81))
    caps = [(Vector((.17, -.055, .35)), Vector((.17, .055, .35)), .04)]
    py, batched_py, batched_native, free = [dynamics.ChainState([]) for _ in range(4)]
    for st in (py, batched_py, batched_native, free):
        st.reset(rest)
    prior = caps
    dt = dynamics.STEP / 2
    contact_response = 0.
    for frame, steps in enumerate((1, 4, 2, 5, 3, 1, 4, 2) * 3):
        offset = Vector((.04 * math.sin(frame * .35), .015 * math.sin(frame * .1), 0))
        pose = [v + offset for v in rest]
        current = [(a + offset, b + offset + Vector((.01 * math.sin(frame * .2), 0, 0)), r)
                   for a, b, r in caps]
        start = py.positions[0].copy()
        # Compare integrations of the same input interval from the same
        # particle state, rather than accumulating round-off over many impacts.
        for st in (batched_py, batched_native):
            st.positions = [v.copy() for v in py.positions]
            st.previous = [v.copy() for v in py.previous]
            st.previous_dt = py.previous_dt
        previous = prior
        for step in range(1, steps + 1):
            fraction = step / steps
            sample = [v + (start - pose[0]) * (1. - fraction) for v in pose]
            contacts = interpolate_capsules(prior, current, fraction)
            py.advance(sample, cfg, gravity, contacts, frame_dt=dt, previous_colliders=previous)
            previous = contacts
        batched_py.advance(pose, cfg, gravity, current, frame_dt=dt, repeats=steps, previous_colliders=prior)
        assert max((a - b).length for a, b in zip(py.positions, batched_py.positions)) < .0001
        if native:
            batched_native.advance(pose, cfg, gravity, current, frame_dt=dt, repeats=steps,
                                   packed_capsules=dynamics.native.pack_capsules(current),
                                   previous_colliders=prior,
                                   previous_packed=dynamics.native.pack_capsules(prior))
            assert max((a - b).length for a, b in zip(py.positions, batched_native.positions)) < .001
        free.advance(pose, cfg, gravity, [], frame_dt=dt, repeats=steps)
        contact_response = max(contact_response, max((a - b).length for a, b in zip(py.positions, free.positions)))
        prior = current
    assert contact_response > .01, "collider never touched the strand"
    print("PASS: moving shaft contact matches individual physics ticks across irregular catch-up batches")


def verify_native_fork_steps(cfg):
    if not dynamics.native.fork_kernel():
        return
    # Non-consecutive parent indices, a coincident pair and a zero-length pivot.
    parents = [-1, 0, 0, 1, 1, 2, 3, 5]
    rest = [Vector(p) for p in ((0, 0, 0), (.12, .04, 0), (.12, -.04, 0),
                                (.2, .05, .01), (.2, .05, .01), (.12, -.04, 0),
                                (.24, .07, .02), (.21, -.08, .02))]
    states = [dynamics.ChainState([str(i) for i in range(len(rest))], parents) for _ in range(2)]
    for state in states:
        state.reset(rest)
    packed = dynamics.native.pack_capsules([])
    values = [None] + [(30., .24, 3., .35, 0.)] * (len(rest) - 1)
    for frame in range(40):
        pose = [p + Vector((0., .03 * math.sin(.2 * frame), 0.)) for p in rest]
        for state, capsules in zip(states, (None, packed)):
            state.advance(pose, cfg, Vector((0, 0, -9.81)), [], values=values,
                          packed_capsules=capsules, repeats=1 + frame % 3)
        assert max((a - b).length for a, b in zip(states[0].positions, states[1].positions)) < .0005
        for p, kids in enumerate(states[1].children):
            # A single rotation preserves distances between siblings as well as link lengths.
            for j in kids:
                for k in [p, *kids]:
                    length = (states[1].positions[j] - states[1].positions[k]).length
                    assert abs(length - (rest[j] - rest[k]).length) < 1e-6
    print("PASS: native fork matches reference through moving anchors and catch-up steps")


def verify(rig, hair):
    scene = bpy.context.scene
    frame = scene.frame_current
    layer = bpy.context.view_layer
    tip = rig.xbone_dynamics.chains[0].tip

    def sample():
        layer.update()
        out = rig.evaluated_get(layer.depsgraph)
        skinned = hair.evaluated_get(layer.depsgraph)
        return out.pose.bones[tip].head.copy(), skinned.data.vertices[-1].co.copy()

    verify_chain_stability(rig.xbone_dynamics.chains[0])
    verify_short_chain_substeps(rig.xbone_dynamics.chains[0])
    verify_native_capsule_steps(rig.xbone_dynamics.chains[0])
    verify_native_fork_steps(rig.xbone_dynamics.chains[0])
    initial = sample()
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    preview = dynamics._session
    for _ in range(90):
        preview.tick(1)
    moved = sample()
    chain = preview.chains[0]
    assert (initial[0] - moved[0]).length > 0.1, (initial, moved)
    assert (chain.positions[-1] - moved[0]).length < 0.002, (chain.positions[-1], moved[0])
    assert (initial[1] - moved[1]).length > 0.1
    c = rig.xbone_dynamics.colliders[0]
    for i, (a, b) in enumerate(zip(chain.positions, chain.positions[1:])):
        _, p, q = dynamics.closest_pair(a, b, rig.pose.bones[c.bone].head, rig.pose.bones[c.end].head)
        assert (p - q).length >= c.radius + rig.xbone_dynamics.chains[0].radius - 0.003
        src = rig.data.bones[chain.names[i+1]].head_local - rig.data.bones[chain.names[i]].head_local
        assert abs((b-a).length - src.length) < 0.0001
    rig.location.x += 0.22
    preview.tick(1)
    assert abs(chain.positions[0].x - rig.pose.bones[chain.names[0]].head.x - 0.22) < 0.001
    assert bpy.ops.xbone.dynamics_stop() == {'FINISHED'}
    assert scene.frame_current == frame
    assert all((a-b).length < 1e-5 for a, b in zip(initial, sample()))
    assert rig.animation_data is None
    assert not any(o.get(dynamics.TARGET_TAG) for o in bpy.data.objects)
    assert not bpy.app.timers.is_registered(dynamics.advance_timer)
    # Isolate an interior contact with both endpoints outside the sphere.
    cfg = rig.xbone_dynamics.chains[0]
    cfg.root_angle = math.pi
    ab = [Vector((0, 0, 0)), Vector((1, 0, 0))]
    center = Vector((0.5, 0.04, 0))
    probe = dynamics.ChainState(["A", "B"])
    probe.reset(ab)
    probe.advance(ab, cfg, Vector((0, 0, 0)), [(center, center, 0.12)])
    t, p, q = dynamics.closest_pair(*probe.positions, center, center)
    assert 0.1 < t < 0.9 and (p-q).length >= 0.12 + cfg.radius - 0.001
    cfg.root_angle = math.radians(8)
    for _ in range(80):
        probe.advance(ab, cfg, Vector((0, 0, -90)), [])
    assert (probe.positions[1]-ab[0]).angle(ab[1]) <= cfg.root_angle + 0.001
    # Run the production timer callback with a fixed elapsed interval.
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    preview = dynamics._session
    preview.clock.last_time = time.monotonic() - 3.1 * dynamics.STEP
    assert dynamics.advance_timer() > 0
    assert (sample()[0] - initial[0]).length > 0.001
    layer.objects.active = hair
    assert bpy.ops.xbone.dynamics_stop() == {'FINISHED'}
    assert not bpy.ops.xbone.dynamics_stop.poll()
    layer.objects.active = rig
    rig.pose.bones["Head"].rotation_mode = 'XYZ'
    rig.pose.bones["Head"].rotation_euler.y = 0.3
    rig.pose.bones["Head"].keyframe_insert(data_path="rotation_euler")
    posed = sample()
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    for _ in range(6):
        dynamics._session.tick(1)
    with tempfile.TemporaryDirectory() as tmp:
        path = str(Path(tmp) / "dynamics.blend")
        rig_name = rig.name
        bpy.ops.wm.save_as_mainfile(filepath=path)
        assert dynamics._session is None
        assert all((a-b).length < 1e-5 for a, b in zip(posed, sample()))
        bpy.ops.wm.open_mainfile(filepath=path)
        restored = bpy.data.objects[rig_name]
        assert restored.xbone_dynamics.enabled and len(restored.xbone_dynamics.chains) == 1
        assert not any(o.get(dynamics.TARGET_TAG) for o in bpy.data.objects)
        assert not any(b.constraints for b in restored.pose.bones)
        assert restored.animation_data.action is not None and not restored.animation_data.drivers
    verify_parameter_undo(restored)
    print("PASS: XBone paused preview, skinned tip, segment lengths, capsule clearance, anchor and stop")


def verify_parameter_undo(rig):
    uid = rig.session_uid
    layer = bpy.context.view_layer
    rig_name = rig.name
    initial_gravity = rig.xbone_dynamics.gravity
    initial_damping = rig.xbone_dynamics.chains[0].damping
    bpy.ops.ed.undo_push(message="Before tuning")
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    rig.xbone_dynamics.gravity = 3.5
    bpy.ops.ed.undo_push(message="Change gravity")
    rig.xbone_dynamics.chains[0].damping = 13
    bpy.ops.ed.undo_push(message="Change damping")
    # Picking a mesh while testing should not change which armature resumes.
    layer.objects.active = next(o for o in layer.objects if o.type == 'MESH')
    for op, gravity, damping in ((bpy.ops.ed.undo, 3.5, initial_damping),
                                 (bpy.ops.ed.undo, initial_gravity, initial_damping),
                                 (bpy.ops.ed.redo, 3.5, initial_damping),
                                 (bpy.ops.ed.redo, 3.5, 13)):
        for _ in range(4):
            dynamics._session.tick(1)
        tip = dynamics._session.chains[0].positions[-1].copy()
        last_dt = dynamics._session.chains[0].previous_dt
        assert op() == {'FINISHED'}
        preview = dynamics._session
        assert preview and preview.rig.session_uid == uid
        assert preview.rig.xbone_dynamics.gravity == gravity
        assert preview.rig.xbone_dynamics.chains[0].damping == damping
        assert (preview.chains[0].positions[-1] - tip).length < 1e-5
        assert preview.chains[0].previous_dt == last_dt
        assert bpy.app.timers.is_registered(dynamics.advance_timer)
        moving = preview.chains[0].names[:-1]
        assert not preview.rig.animation_data.drivers
        assert sum(bool(o.get(dynamics.TARGET_TAG)) for o in bpy.data.objects) == 1
        assert all(preview.rig.pose.bones[n].constraints[-1].target == preview.state for n in moving)
        assert all(len(preview.rig.pose.bones[n].constraints) == 1 for n in moving)
    assert bpy.ops.xbone.dynamics_stop() == {'FINISHED'}
    bpy.ops.ed.undo()
    assert dynamics._session is None
    assert not bpy.app.timers.is_registered(dynamics.advance_timer)
    assert not bpy.data.objects[rig_name].animation_data.drivers
    assert not any(o.get(dynamics.TARGET_TAG) for o in bpy.data.objects)
    print("PASS: live undo/redo of preview parameters, particle continuity and stopped-session cleanup")


def verify_depth_tuning(rig):
    cfg = rig.xbone_dynamics
    chain = cfg.chains[cfg.chain_index]
    state = dynamics.chain_state(rig, chain)
    left = state.names.index("LeftTip")
    right = state.names.index("RightA")
    neutral = state.segment_values(chain, rig)
    curve_op = bpy.ops.xbone.dynamics_depth_curve
    override_op = bpy.ops.xbone.dynamics_joint_override

    for column, (key, _, _) in enumerate(dynamics.PARAMETERS):
        chain.curve_parameter = key
        assert curve_op(action='ENABLE') == {'FINISHED'}
        mapping = chain.depth_curves.nodes[key].mapping
        for d in state.fractions:
            assert abs(mapping.evaluate(mapping.curves[0], d) - 1.) < 1e-5
        points = mapping.curves[0].points
        points[-1].location = (1., .5)
        points.new(.5, 1.5)
        for p in points:
            p.handle_type = 'VECTOR'
        mapping.update()
        values = state.segment_values(chain, rig)
        assert abs(mapping.evaluate(mapping.curves[0], .5) - 1.5) < .01
        assert abs(values[left][column] - neutral[left][column] * .5) < 1e-5
        assert abs(values[1][column] - neutral[1][column]) < 1e-5

    chain.curve_parameter = 'damping'
    assert curve_op(action='DISABLE') == {'FINISHED'}
    assert abs(state.segment_values(chain, rig)[left][2] - chain.damping) < 1e-6
    assert curve_op(action='ENABLE') == {'FINISHED'}
    chain.tuning_joint = "LeftTip"
    rig.data.bones.active = rig.data.bones["LeftTip"]
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        preview = dynamics._session
        mapping = chain.depth_curves.nodes['damping'].mapping
        mapping.curves[0].points[-1].location = (1., .25)
        mapping.update()
        preview.tick(1)
        assert dynamics._session is preview and abs(state.segment_values(chain, rig)[left][2] - .25 * chain.damping) < 1e-5
        mapping.curves[0].points[-1].location = (1., .5)
        mapping.update()
        before = state.segment_values(chain, rig)
        assert override_op(parameter='swing') == {'FINISHED'}
        entry = rig.pose.bones["LeftTip"].xbone_dynamics_override
        assert abs(entry.swing - before[left][3]) < 1e-5
        entry.swing = 0.
        assert override_op(parameter='radius') == {'FINISHED'}
        entry.radius = .09
        values = state.segment_values(chain, rig)
        assert values[left][:3] == before[left][:3] and values[left][3] == 0.
        assert abs(values[left][4] - .09) < 1e-5 and values[right] == before[right]
        rig_name = rig.name
        bpy.ops.ed.undo_push(message="Joint override")
        entry.radius = .12
        bpy.ops.ed.undo_push(message="Change bone radius")
        assert bpy.ops.ed.undo() == {'FINISHED'}
        rig = bpy.data.objects[rig_name]
        chain = rig.xbone_dynamics.chains[0]
        assert dynamics._session and abs(rig.pose.bones["LeftTip"].xbone_dynamics_override.radius - .09) < 1e-5
        assert bpy.ops.ed.redo() == {'FINISHED'}
        rig = bpy.data.objects[rig_name]
        chain = rig.xbone_dynamics.chains[0]
        preview = dynamics._session
        assert preview and abs(rig.pose.bones["LeftTip"].xbone_dynamics_override.radius - .12) < 1e-5
        frame = bpy.context.scene.frame_current
        for _ in range(20):
            preview.tick(1)
        evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
        def direction_angle(name):
            p, b = evaluated.pose.bones[name], rig.data.bones[name]
            return (p.head - p.parent.head).angle(b.head_local - b.parent.head_local)
        assert direction_angle("LeftTip") < .001 and direction_angle("RightA") > .01
        assert bpy.context.scene.frame_current == frame
        assert override_op(parameter='swing') == {'FINISHED'}
        assert state.segment_values(chain, rig)[left][3] == before[left][3]
    finally:
        bpy.ops.xbone.dynamics_stop()

    # Duplicated objects may share the curve datablock. Editing a private copy
    # must not change the other rig's curve.
    dup = rig.copy()
    bpy.context.scene.collection.objects.link(dup)
    old = dup.xbone_dynamics.chains[0].depth_curves
    assert old == chain.depth_curves
    assert curve_op(action='UNLINK') == {'FINISHED'}
    assert old != chain.depth_curves
    saved_name = rig.name
    rig.data.bones["LeftTip"].name = "Fine tip"
    assert abs(rig.pose.bones["Fine tip"].xbone_dynamics_override.radius - .12) < 1e-5
    with tempfile.TemporaryDirectory() as folder:
        path = str(Path(folder) / "tuned.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        rig = bpy.data.objects[saved_name]
        cfg = rig.xbone_dynamics
        chain = cfg.chains[0]
        state = dynamics.chain_state(rig, chain)
        value = state.segment_values(chain, rig)[state.names.index("Fine tip")]
        assert abs(value[4] - .12) < 1e-5 and abs(value[2] - .5 * chain.damping) < 1e-5
        tree_name = chain.depth_curves.name
        assert bpy.ops.xbone.dynamics_edit(action='REMOVE_CHAIN', index=0) == {'FINISHED'}
        assert tree_name not in bpy.data.node_groups
    print("PASS editable depth curves, live per-joint overrides, fork isolation, undo, rename and reload")


def verify_subtree():
    """A fork has one driven rotation and one shared pivot for all of its branches."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    edit = rig.data.edit_bones
    root = edit.active
    root.name = "Trunk"
    root.head, root.tail = (0, 0, 0), (0, .1, 0)
    def joint(name, parent, xyz):
        bone = edit.new(name)
        bone.head = xyz
        bone.tail = Vector(xyz) + Vector((0, .1, 0))
        bone.parent = edit[parent]
    joint("Fork", "Trunk", (.3, 0, .04))
    joint("Left", "Fork", (.53, -.2, .07))
    joint("Right", "Fork", (.51, .17, .08))
    joint("LeftTip", "Left", (.79, -.3, .08))
    joint("RightA", "Right", (.72, .31, .13))
    joint("RightB", "Right", (.75, .13, .03))
    bpy.ops.object.mode_set(mode='OBJECT')
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    c = cfg.chains.add()
    c.root, c.all_descendants = "Trunk", True
    s = bpy.context.scene
    frame = s.frame_current
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        preview = dynamics._session
        chain = preview.chains[0]
        assert len(chain.names) == 7
        assert {chain.names[i] for i in chain.drivers} == {"Trunk", "Fork", "Left", "Right"}
        for _ in range(20):
            preview.tick(1)
        evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
        for i, name in enumerate(chain.names):
            assert (evaluated.pose.bones[name].head - chain.positions[i]).length < 3e-5, name
            assert len(rig.pose.bones[name].constraints) == int(i in chain.drivers)
        for name in ("LeftTip", "RightA", "RightB"):
            assert (evaluated.pose.bones[name].head - rig.data.bones[name].head_local).length > .015
        for parent, first, second in (("Fork", "Left", "Right"), ("Right", "RightA", "RightB")):
            def angle(get):
                return (get(first) - get(parent)).angle(get(second) - get(parent))
            assert abs(angle(lambda n: evaluated.pose.bones[n].head) -
                       angle(lambda n: rig.data.bones[n].head_local)) < 1e-4
        assert s.frame_current == frame
    finally:
        bpy.ops.xbone.dynamics_stop()
    assert not any(b.constraints for b in rig.pose.bones)
    # Existing dynamics settings must discover joints inserted afterwards.
    bpy.ops.object.mode_set(mode='EDIT')
    for b in rig.data.edit_bones:
        b.select = b.select_head = b.select_tail = b.name in {"Fork", "Left", "Right"}
    assert bpy.ops.armature.subdivide(number_cuts=1) == {'FINISHED'}
    bpy.ops.object.mode_set(mode='OBJECT')
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        dynamics._session.tick(2)
        assert len(dynamics._session.chains[0].names) == 9
    finally:
        bpy.ops.xbone.dynamics_stop()
    print("PASS XBone subtree, nested forks, shared pivots, pose output and stop")
    # Chain presets must affect a whole branching subtree even with global gravity enabled.
    initial_settings = {key: getattr(c, key) for key in dynamics.CHAIN_PRESETS['CHEST']}
    custom_gravity = c.use_custom_gravity
    for preset in ('SKIRT', 'CHEST'):
        assert bpy.ops.xbone.dynamics_chain_preset(preset=preset) == {'FINISHED'}
        assert c.use_custom_gravity and c.gravity == dynamics.CHAIN_PRESETS[preset]['gravity']
        assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
        try:
            preview = dynamics._session
            preview.tick(0)
            chain = preview.chains[0]
            initial = chain.positions[-1].copy()
            for _ in range(20):
                preview.tick(1)
            delta = (chain.positions[-1] - initial).length
            assert (delta < 1e-5 if preset == 'CHEST' else delta > .001), (preset, delta)
        finally:
            bpy.ops.xbone.dynamics_stop()
    for key, value in initial_settings.items():
        setattr(c, key, value)
    c.use_custom_gravity = custom_gravity
    verify_depth_tuning(rig)


def window_test(rig):
    """Exercise the real timer and the native 3D View header in both gizmo modes."""
    from types import SimpleNamespace

    tip = rig.xbone_dynamics.chains[0].tip
    initial = rig.pose.bones[tip].head.copy()
    frame = bpy.context.scene.frame_current
    drawn = set()
    area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')

    def observed_header(header, context):
        def operator(identifier, **kw):
            if identifier == "xbone.dynamics_stop" and kw.get("icon") == 'PAUSE':
                drawn.add(context.space_data.show_gizmo)
            return header.layout.operator(identifier, **kw)
        dynamics.header_stop(SimpleNamespace(layout=SimpleNamespace(operator=operator)), context)

    bpy.types.VIEW3D_HT_header.prepend(observed_header)
    start = time.monotonic()

    def check():
        try:
            if dynamics._session is None:
                area.spaces.active.show_gizmo = True
                assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
                return .1
            if True in drawn:
                area.spaces.active.show_gizmo = False
            if (len(drawn) < 2 or (rig.pose.bones[tip].head - initial).length < .05) and time.monotonic() - start < 12:
                return .1
            assert drawn == {True, False}
            assert (rig.pose.bones[tip].head - initial).length >= .05
            assert bpy.context.scene.frame_current == frame
            assert bpy.ops.xbone.dynamics_stop() == {'FINISHED'}
            assert not bpy.ops.xbone.dynamics_stop.poll()
            assert (rig.pose.bones[tip].head - initial).length < .001
            print("PASS: live timer, header stop in both gizmo modes and pose recovery", flush=True)
        except Exception:
            traceback.print_exc()
        bpy.types.VIEW3D_HT_header.remove(observed_header)
        bpy.ops.wm.quit_blender()
        return None

    bpy.app.timers.register(check, first_interval=.25)


def move_gizmo_test():
    """Run in the interactive sample with --enable-event-simulate -- --gizmo-test."""
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    win = bpy.context.window_manager.windows[0]
    area = next(a for a in win.screen.areas if a.type == 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active
    rig = win.view_layer.objects.active
    assert rig.xbone_dynamics.enabled

    def event(kind, value, x, y):
        win.event_simulate(type=kind, value=value, x=x, y=y)

    def drag():
        with bpy.context.temp_override(window=win, area=area, region=region):
            bpy.ops.wm.tool_set_by_id(name='builtin.move')
        space.show_gizmo = space.show_gizmo_object_translate = True
        view = space.region_3d
        view.view_perspective = 'ORTHO'
        view.view_rotation = Vector((0, 1, -.22)).to_track_quat('-Z', 'Y')
        view.view_location = rig.matrix_world.translation
        view.view_distance = 4
        yield
        import xblender_gel as gel
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.4,
                                              location=rig.location + Vector((.2, -.6, 0)))
        slime = win.view_layer.objects.active
        bpy.ops.object.volumetric_gel_edit(action='ADD')
        slime.volumetric_gel.collider = rig
        slime.volumetric_gel.radius = .1
        start_location = rig.location.copy()
        for bones_live, gel_live in ((False, False), (True, False), (False, True), (True, True)):
            if gel_live:
                bpy.ops.object.select_all(action='DESELECT')
                slime.select_set(True)
                win.view_layer.objects.active = slime
                assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
            bpy.ops.object.select_all(action='DESELECT')
            rig.select_set(True)
            win.view_layer.objects.active = rig
            rig.location = start_location
            if bones_live:
                assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
            yield
            origin = rig.location.copy()
            xy = location_3d_to_region_2d(region, view, rig.matrix_world.translation)
            x = round(region.x + xy.x + bpy.context.preferences.view.gizmo_size * .7 *
                      bpy.context.preferences.system.ui_scale)
            y = round(region.y + xy.y)
            for kind, value, dx in (('MOUSEMOVE', 'NOTHING', 0), ('LEFTMOUSE', 'PRESS', 0),
                                    ('MOUSEMOVE', 'NOTHING', 15), ('MOUSEMOVE', 'NOTHING', 70)):
                event(kind, value, x + dx, y)
                yield
            delta = rig.location - origin
            assert delta.x > .01 and abs(delta.y) + abs(delta.z) < .0001, (bones_live, gel_live, delta)
            if bones_live or gel_live:
                assert (delta - baseline).length < .001, (bones_live, gel_live, delta, baseline)
            else:
                baseline = delta.copy()
            event('LEFTMOUSE', 'RELEASE', x + 70, y)
            yield
            if gel_live:
                assert gel._live and gel._live.grip is None
                assert bpy.ops.object.volumetric_gel_live(running=False) == {'FINISHED'}
            if bones_live:
                assert bpy.ops.xbone.dynamics_stop() == {'FINISHED'}
        print("PASS: identical transform gizmo drags with bone, gel, both and neither preview", flush=True)

    events = drag()
    def step():
        try:
            next(events)
            return .2
        except StopIteration:
            pass
        except Exception:
            traceback.print_exc()
        bpy.ops.wm.quit_blender()
        return None
    bpy.app.timers.register(step, first_interval=.6)


def verify_nested_chains():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    edit = rig.data.edit_bones
    parent = edit.active
    parent.name = "Chest"
    for i, name in enumerate(("ChestEnd", "Cloth", "ClothMid", "ClothEnd"), 1):
        joint = edit.new(name)
        joint.head = (.1 * i, 0, 0)
        joint.tail = (.1 * i, .05, 0)
        joint.parent = parent
        parent = joint
    bpy.ops.object.mode_set(mode='OBJECT')
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    for name, gravity in (("Cloth", 0), ("Chest", 8)):
        c = cfg.chains.add()
        c.root, c.all_descendants = name, True
        c.use_custom_gravity, c.gravity = True, gravity
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        preview = dynamics._session
        cloth, chest = preview.chains
        assert chest.names == ["Chest", "ChestEnd", "Cloth"]
        for _ in range(12):
            preview.tick(2)
        assert chest.positions[-1].z < -.005
        assert (cloth.anchor - chest.positions[-1]).length < 1e-4
        first = cloth.positions[-1].copy()
        cfg.chains[0].gravity = 40
        for _ in range(10):
            preview.tick(1)
        assert (cloth.positions[-1] - first).length > .001
        evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
        for name, position in zip(cloth.names, cloth.positions):
            assert (evaluated.pose.bones[name].head - position).length < 1e-4
    finally:
        bpy.ops.xbone.dynamics_stop()
    assert not any(b.constraints for b in rig.pose.bones)
    print("PASS nested independent cloth and chest chains")

    # Stop at ChestEnd so its outgoing link to Cloth is a rigid attachment.
    cfg.chain_index = 1
    rig.data.bones.active = rig.data.bones["ChestEnd"]
    edit = bpy.ops.xbone.dynamics_edit
    assert edit(action='TERMINAL') == {'FINISHED'}
    assert cfg.chains[1].terminal_joints[0].bone == "ChestEnd"
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        preview = dynamics._session
        cloth, chest = preview.chains
        assert preview.depths == [1, 0] and preview.order == [1, 0]
        assert chest.names == ["Chest", "ChestEnd"] and not rig.pose.bones["ChestEnd"].constraints
        for _ in range(16):
            preview.tick(1)
            bones = rig.evaluated_get(bpy.context.evaluated_depsgraph_get()).pose.bones
            mount = bones["ChestEnd"].matrix @ rig.data.bones["ChestEnd"].matrix_local.inverted()
            assert (cloth.anchor - mount @ rig.data.bones["Cloth"].head_local).length < 1e-5
        assert chest.positions[-1].z < -.005
    finally:
        bpy.ops.xbone.dynamics_stop()
    assert edit(action='REMOVE_TERMINAL', index=0) == {'FINISHED'}
    assert dynamics.chain_state(rig, cfg.chains[1]).names == ["Chest", "ChestEnd", "Cloth"]

    # A child attached to a simulated joint must see the same intermediate
    # parent poses whether the input arrives individually or in one display frame.
    base = rig.location.copy()
    results = []
    for batched in (False, True):
        rig.location = base
        bpy.context.view_layer.update()
        assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
        try:
            p = dynamics._session
            for i in range(1, 5):
                if not batched or i == 4:
                    rig.location.x = base.x + .008 * i
                    p.tick(4 if batched else 1)
            results.append([point.copy() for chain in p.chains for point in chain.positions])
        finally:
            bpy.ops.xbone.dynamics_stop()
    assert max((a - b).length for a, b in zip(*results)) < .0001

    # A local FK control drives a nested chain while the whole rig is dragged.
    # Compare evaluated heads as well as particles with the staged graph solve.
    bpy.ops.object.mode_set(mode='EDIT')
    bones = rig.data.edit_bones
    mount = bones.new("Mount")
    mount.head, mount.tail = (0, 0, -.2), (0, 0, -.1)
    bones["Chest"].parent = mount
    control = bones.new("Chest FK")
    control.head, control.tail, control.parent = bones["Chest"].head, bones["Chest"].tail, mount
    display = bones.new("Attachment Display")
    display.head, display.tail = (0, 0, 0), (0, .1, 0)
    bpy.ops.object.mode_set(mode='OBJECT')
    display = rig.pose.bones["Attachment Display"]
    follow = display.constraints.new('COPY_LOCATION')
    follow.target, follow.subtarget = rig, "ClothMid"
    con = rig.pose.bones["Chest"].constraints.new('COPY_TRANSFORMS')
    con.target, con.subtarget = rig, "Chest FK"
    con.target_space = con.owner_space = 'LOCAL'
    cfg.use_scene_collision = False
    ctrl = rig.pose.bones["Chest FK"]
    ctrl.rotation_mode = 'XYZ'
    traces = []
    for reference in (True, False):
        rig.location, ctrl.rotation_euler.z = base, 0
        p = dynamics.Preview(rig, bpy.context.scene, bpy.context.view_layer)
        p.install()
        trace = []
        try:
            bpy.context.view_layer.update()
            evaluated = rig.evaluated_get(bpy.context.view_layer.depsgraph)
            assert p._local_pose_inputs(evaluated) is not None
            if reference:
                p._local_pose_inputs = lambda evaluated: None
            for i in range(8):
                rig.location.x += .002
                ctrl.rotation_euler.z += .02
                p.tick(1 if i % 2 else 3)
                evaluated = rig.evaluated_get(bpy.context.view_layer.depsgraph)
                trace.append(evaluated.pose.bones[display.name].head.copy())
                for chain in p.chains:
                    trace.extend(point.copy() for point in chain.positions)
                    trace.extend(evaluated.pose.bones[n].head.copy() for n in chain.names)
            if not reference:
                assert display.name in p.state["_xbone_fk_names"]
                assert p.state["_xbone_fk_rig_uid"] == rig.session_uid
                extra = display.constraints.new('LIMIT_LOCATION')
                p.tick(1)
                assert p.state["_xbone_fk_rig_uid"] == 0
                display.constraints.remove(extra)
                con.influence = .5
                bpy.context.view_layer.update()
                assert p._local_pose_inputs(rig.evaluated_get(bpy.context.view_layer.depsgraph)) is None
        finally:
            p.close()
        traces.append(trace)
    assert max((a - b).length for a, b in zip(*traces)) < .0001


def verify_dynamics_groups():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    mount = bones.active
    mount.name = "Mount"
    for i, name in enumerate(("Left", "Right", "Front")):
        parent = mount
        for j, suffix in enumerate(("", "Mid", "Tip")):
            bone = bones.new(name + suffix)
            bone.head = (i, j * .25, 0)
            bone.tail = (i, (j + 1) * .25, 0)
            bone.parent = parent
            parent = bone
    bpy.ops.armature.select_all(action='DESELECT')
    for name in ("Left", "Right", "RightMid", "RightTip"):
        bones[name].select = True
    bones.active = bones["Right"]
    edit = bpy.ops.xbone.dynamics_edit
    assert edit(action='ENABLE') == {'FINISHED'}
    cfg = rig.xbone_dynamics
    groups, chains = cfg.groups, cfg.chains
    assert len(groups) == 1 and {c.root for c in chains} == {"Left", "Right", "RightMid"}
    assert chains[cfg.chain_index].root == "Right"
    group = groups[0]
    group.label = "Hair"
    assert group.lateral_mode == 'NONE'
    group.lateral_mode = 'LOOP'
    group.lateral_stiffness = .7
    group_id = group.name
    assert all(c.group_id == group_id and not c.overrides for c in chains)
    assert edit(action='ADD_ROOTS') == {'FINISHED'} and len(chains) == 3
    bpy.ops.object.mode_set(mode='POSE')
    cfg.chain_index = 0
    initial_order = [c.root for c in cfg.chains]
    assert edit(action='CHAIN_DOWN') == {'FINISHED'}
    assert [c.root for c in cfg.chains][:2] == initial_order[:2][::-1]
    assert edit(action='CHAIN_UP') == {'FINISHED'} and [c.root for c in cfg.chains] == initial_order

    def chain(name):
        return next(c for c in cfg.chains if c.root == name)

    def activate(name):
        cfg.chain_index = next(i for i, c in enumerate(cfg.chains) if c.root == name)

    def select(*names):
        bpy.ops.pose.select_all(action='DESELECT')
        for name in names:
            rig.pose.bones[name].select = True
        if names:
            rig.data.bones.active = rig.data.bones[names[0]]

    assert dynamics.chain_state(rig, chain("Right")).names == ["Right", "RightMid"]
    preset = bpy.ops.xbone.dynamics_chain_preset
    assert preset(preset='TAIL', for_group=True) == {'FINISHED'}
    assert group.stiffness == dynamics.CHAIN_PRESETS['TAIL']['stiffness']
    toggle = bpy.ops.xbone.dynamics_chain_override
    batch = bpy.ops.xbone.dynamics_copy_to_roots
    activate("Left")
    assert toggle(parameter='damping') == {'FINISHED'}
    assert chain("Left").damping == group.damping
    chain("Left").damping = 17
    group.damping = 3
    select("Left", "Right")
    assert batch(parameter='damping') == {'FINISHED'}
    assert chain("Right").overrides == {'damping'} and chain("Right").damping == 17
    assert not chain("RightMid").overrides
    assert toggle(parameter='damping') == {'FINISHED'}
    assert batch(parameter='damping') == {'FINISHED'}
    assert not chain("Right").overrides
    assert toggle(parameter='damping') == {'FINISHED'} and chain("Left").damping == 17

    group.curve_parameter = 'stiffness'
    assert bpy.ops.xbone.dynamics_depth_curve(action='ENABLE', for_group=True) == {'FINISHED'}
    curve = group.depth_curves.nodes['stiffness'].mapping
    for point in curve.curves[0].points:
        point.location.y = .5
    curve.update()
    assert toggle(parameter='depth_curves') == {'FINISHED'}
    assert chain("Left").depth_curves != group.depth_curves
    assert edit(action='GROUP') == {'FINISHED'}
    groups[1].label = "Cloth"
    assert groups[1].damping == 17 and groups[1].depth_curves != chain("Left").depth_curves
    select("Front")
    assert edit(action='ADD_ROOTS') == {'FINISHED'}
    assert chain("Front").group_id != group_id
    activate("Left")
    select("Front", "Right")
    assert batch(parameter='damping') == {'FINISHED'}
    assert chain("Front").overrides == {'damping'} and chain("Front").damping == 17
    assert chain("Right").overrides == {'damping'}
    # All-parameter batch edits are one undo step. Topology is never copied.
    bpy.ops.ed.undo_push(message="Before group batch")
    assert batch(parameter='ALL') == {'FINISHED'}
    bpy.ops.ed.undo_push(message="After group batch")
    rig_name = rig.name
    for operation, copied in ((bpy.ops.ed.undo, False), (bpy.ops.ed.redo, True)):
        assert operation() == {'FINISHED'}
        rig = bpy.data.objects[rig_name]
        cfg = rig.xbone_dynamics
        groups, chains = cfg.groups, cfg.chains
        assert ('gravity' in chain("Front").overrides) == copied
        assert chain("Front").root == "Front" and chain("Front").tip == "FrontTip"
        assert chain("RightMid").overrides == set()
    assert chain("Front").depth_curves != chain("Left").depth_curves
    assert chain("Right").overrides == {'damping', 'depth_curves'}
    # The other fields still inherit the common group on the same-group target.
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        preview = dynamics._session
        assert len(preview.lateral_networks) == 1
        key, network = preview.lateral_networks[0]
        assert key == group_id and {cfg.chains[i].root for i in network.members} == {'Left', 'Right'}
        group = groups[0]
        group.stiffness = 48
        for state, c in zip(preview.chains, chains):
            values = state.segment_values(c, rig)[1]
            if c.group_id == group_id:
                assert abs(values[0] - 24) < 1e-5
                assert values[2] == (3 if c.root == "RightMid" else 17)
        preview.tick(3)
        assert dynamics._session is preview
    finally:
        bpy.ops.xbone.dynamics_stop()

    name = rig.name
    with tempfile.TemporaryDirectory() as tmp:
        path = str(Path(tmp) / "groups.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        rig = bpy.data.objects[name]
        cfg = rig.xbone_dynamics
        group = cfg.groups[group_id]
        assert group.label == "Hair" and chain("Left").group_id == group_id
        assert group.lateral_mode == 'LOOP' and abs(group.lateral_stiffness - .7) < 1e-6
        assert chain("Left").overrides == {'depth_curves', 'damping'}
        assert chain("Left").depth_curves != group.depth_curves and group.depth_curves
        # Removing a group makes the current effective configuration independent.
        assert edit(action='REMOVE_GROUP', index=0) == {'FINISHED'}
        assert len(cfg.groups) == 1 and cfg.groups[0].label == "Cloth"
        for root in ("Left", "Right", "RightMid"):
            c = chain(root)
            assert not c.group_id and not c.overrides and c.stiffness == 48
            assert abs(dynamics.inherited_values(c, [0])[0][0] - 24) < 1e-5
        assert chain("RightMid").damping == 3 and chain("Right").damping == 17
        assert chain("Front").group_id == cfg.groups[0].name
    print("PASS: selected roots, nested groups, live inheritance, batch overrides and group round trip")


def verify_chain_tree_assignment():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add()
    rig = bpy.context.object
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    # Old files store group membership, the two indices and no active row type.
    for root in ("Left", "Right"):
        chain = cfg.chains.add()
        chain.root, chain.tip = root, root + "Tip"
    dynamics.new_group(cfg)
    dynamics.new_group(cfg)
    first, second = cfg.groups
    first.damping, second.damping = 8, 4
    chain = cfg.chains[1]
    chain.group_id, chain.overrides, chain.damping = first.name, {'damping'}, 19
    chain.terminal_joints.add().bone = "RightEnd"
    cfg.chain_index = 1
    cfg.property_unset("active_item_type")
    assert cfg.active_item_type == 'CHAIN' and dynamics.current_chain(bpy.context) == chain

    cfg.group_index = 1
    assert dynamics.selected_group(cfg) == second and dynamics.current_chain(bpy.context) is None
    assert not dynamics.XBD_PT_joint_overrides.poll(bpy.context)
    second.expanded = False
    cfg.chain_index = 0
    assert cfg.active_item_type == 'CHAIN' and dynamics.current_chain(bpy.context) == cfg.chains[0]

    edit = bpy.ops.xbone.dynamics_edit
    assert edit(action='ASSIGN_GROUP', index=-1, group_id=second.name) == {'CANCELLED'}
    assert edit(action='ASSIGN_GROUP', index=1, group_id="missing") == {'CANCELLED'}
    assert edit(action='ASSIGN_GROUP', index=1, group_id=first.name) == {'CANCELLED'}
    assert chain.group_id == first.name and chain.overrides == {'damping'}
    # Dragging an unselected chain affects the payload, irrespective of the active row.
    assert edit(action='ASSIGN_GROUP', index=1, group_id=second.name) == {'FINISHED'}
    assert cfg.active_item_type == 'CHAIN' and cfg.chain_index == 1 and second.expanded
    assert chain.group_id == second.name and not chain.overrides and not cfg.chains[0].group_id
    assert (chain.root, chain.tip, chain.terminal_joints[0].bone) == ("Right", "RightTip", "RightEnd")
    second.damping = 13
    assert dynamics.inherited_values(chain, [0])[0][2] == 13

    # Unparenting keeps both local overrides and the effective inherited settings.
    assert bpy.ops.xbone.dynamics_chain_override(parameter='radius') == {'FINISHED'}
    chain.radius = .125
    assert edit(action='ASSIGN_GROUP', index=1, group_id="") == {'FINISHED'}
    second.damping = 21
    assert not chain.group_id and not chain.overrides
    assert dynamics.inherited_values(chain, [0])[0][2:] == (13, chain.root_angle, .125)
    print("PASS: chain tree selection, reassignment, live group parameters and detaching")


def verify_group_mirror():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    bones.active.name = "Mount"
    for side, sign in (("L", 1), ("R", -1)):
        for name, parent, x, y in (("Base", None, 1, 0), ("Stop", "Base", 2, 1),
                                   ("Beyond", "Stop", 3, 1), ("Strand", "Base", 2, -1),
                                   ("Tip", "Strand", 3, -1)):
            joint = bones.new(f"{name}.{side}")
            joint.parent = bones[f"{parent}.{side}"] if parent else bones["Mount"]
            joint.head, joint.tail = (x * sign, y, 0), (x * sign, y + .1, 0)
    extra = bones.new("Asymmetric")
    extra.parent = bones["Strand.R"]
    extra.head, extra.tail = (-3, -2, 0), (-3, -2.1, 0)
    bpy.ops.object.mode_set(mode='OBJECT')
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    group = dynamics.new_group(cfg)
    group.stiffness = 56
    base = cfg.chains.add()
    base.root, base.all_descendants, base.group_id = "Base.L", True, group.name
    base.tip = "Beyond.L"
    base.terminal_joints.add().bone = "Stop.L"
    strand = cfg.chains.add()
    strand.root, strand.all_descendants, strand.group_id = "Strand.L", True, group.name
    strand.overrides, strand.damping, strand.tuning_joint = {'damping'}, 12, "Tip.L"
    tune = rig.pose.bones["Tip.L"].xbone_dynamics_override
    tune.use_radius, tune.radius = True, .125

    # An existing destination can have different topology and settings.
    old = cfg.chains.add()
    old.root, old.tip, old.damping = "Base.R", "Stop.R", 23
    independent = cfg.chains.add()
    independent.root, independent.tip = "Stop.L", "Beyond.L"
    mirror = bpy.ops.xbone.dynamics_mirror_chain
    cfg.group_index = 0
    assert mirror.poll()
    assert mirror() == {'CANCELLED'}
    assert [c.root for c in cfg.chains] == ["Base.L", "Strand.L", "Base.R", "Stop.L"]
    old = cfg.chains[2]
    assert (old.all_descendants, old.tip, old.group_id, old.damping) == (False, "Stop.R", "", 23)
    assert not old.terminal_joints and cfg.active_item_type == 'GROUP'

    # Mirroring only the parent carries the other chain's root over as a terminal.
    # The unmatched joint below that boundary is outside the selected chain.
    cfg.chain_index = 0
    assert mirror() == {'FINISHED'} and len(cfg.chains) == 4
    assert {e.bone for e in old.terminal_joints} == {"Stop.R", "Strand.R"}
    assert set(dynamics.chain_state(rig, old).names) == {"Base.R", "Stop.R", "Strand.R"}
    cfg.group_index = 0

    bpy.ops.object.mode_set(mode='EDIT')
    bones = rig.data.edit_bones
    bones.remove(bones["Asymmetric"])
    bpy.ops.object.mode_set(mode='OBJECT')
    # Both projected nested roots must exist before comparing either side's children.
    assert mirror() == {'FINISHED'}
    by_root = {c.root: c for c in cfg.chains}
    assert len(cfg.chains) == len(by_root) == 5
    assert set(by_root) == {"Base.L", "Strand.L", "Base.R", "Strand.R", "Stop.L"}
    assert cfg.active_item_type == 'GROUP' and cfg.groups[cfg.group_index] == group
    assert {c.root for c in cfg.chains if c.group_id == group.name} == set(by_root) - {"Stop.L"}
    base, strand, old = by_root["Base.L"], by_root["Strand.L"], by_root["Base.R"]
    assert old.tip == "Beyond.R"
    assert [e.bone for e in old.terminal_joints] == ["Stop.R"]
    assert set(dynamics.chain_state(rig, old).names) == {"Base.R", "Stop.R", "Strand.R"}
    other = by_root["Strand.R"]
    assert other.overrides == {'damping'} and other.damping == 12 and other.tuning_joint == "Tip.R"
    group.stiffness = 77
    assert dynamics.inherited_values(other, [0])[0][0] == 77
    mirrored_tune = rig.pose.bones["Tip.R"].xbone_dynamics_override
    assert mirrored_tune.use_radius and mirrored_tune.radius == .125

    # Both sides are now members. Repeating must update each pair once, in the same direction.
    strand.damping = 16
    assert mirror() == {'FINISHED'} and len(cfg.chains) == 5
    assert strand.damping == other.damping == 16 and cfg.active_item_type == 'GROUP'
    # Selecting a member still mirrors just that chain, including from right back to left.
    base.stiffness = 90
    base.overrides = {'stiffness'}
    cfg.chain_index = next(i for i, c in enumerate(cfg.chains) if c == other)
    other.damping = 20
    assert mirror() == {'FINISHED'} and len(cfg.chains) == 5
    assert strand.damping == other.damping == 20 and cfg.active_item_type == 'CHAIN'
    assert base.overrides == {'stiffness'} and not old.overrides
    print("PASS: grouped and single chain mirroring, nested roots, repeat and failure rollback")


def verify_scene_and_capsule_collision():
    import numpy as np
    from _xblender_mesh_collision import MeshContact
    from _xbone_collision import capsule, mesh_contact_planes, store_capsule
    from _xbone_collision_view import bone_shapes
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    root = bones.active
    root.name = "Root"
    root.head, root.tail = (0, 0, 0), (.1, 0, 0)
    tip = bones.new("Tip")
    tip.head, tip.tail, tip.parent = (.3, 0, 0), (.4, 0, 0), root
    mount = bones.new("Mount")
    mount.head, mount.tail = (1, 0, 0), (1, .2, 0)
    end = bones.new("End")
    end.head, end.tail, end.parent = (1.2, .1, 0), (1.2, .2, 0), mount
    bpy.ops.armature.select_all(action='DESELECT')
    mount.select, bones.active = True, mount
    edit = bpy.ops.xbone.dynamics_edit
    assert edit(action='COLLIDER') == {'FINISHED'}
    cfg = rig.xbone_dynamics
    col = cfg.colliders[0]
    assert (col.shape, col.bone, col.end) == ('CAPSULE', 'Mount', 'End')
    a, b, radius = capsule(rig, col)
    assert (a - mount.head).length < 1e-6 and (b - end.head).length < 1e-6
    assert abs(col.height - (a - b).length) < 1e-6
    bpy.ops.object.mode_set(mode='OBJECT')
    cfg.enabled = True
    chain = cfg.chains.add()
    chain.root, chain.tip, chain.radius = "Root", "Tip", .02
    shapes = bone_shapes(rig, rig.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    assert len(shapes) == 1 and abs(shapes[0][2] - .02) < 1e-6
    # A small face crosses the shaft between probe locations, clear of both tips.
    vertices = np.array([(.152, -.002, 0.), (.156, -.002, 0.), (.154, .003, 0.)])
    contact = MeshContact(vertices, np.array([(0, 1, 2)], dtype=np.int32))
    contact.culling, contact.friction, contact.surface_margin = False, 0., .0001
    contact.update(vertices, vertices, .0001)
    start = Vector((0, 0, .0154))
    tip = Vector((.3, 0, -.0146))
    planes = mesh_contact_planes([contact], [start, tip], [start, tip], [-1, 0], [0, (tip-start).length],
                                 [None, (0, 0, 0, math.pi, 0)], 0, 1, dynamics.STEP)
    assert planes[1] and any(n.z > .99 for _, _, n in planes[1])
    # An authored axis and offset follow the attachment in pose space.
    rig.scale = (2, .75, 1)
    bpy.context.view_layer.update()
    a, b, radius = capsule(rig, col)
    delta = Vector((0, .04, .06))
    target = b + Vector((.2, .1, .1))
    store_capsule(rig, col, a + delta, target, radius * 1.5, col.height)
    aa, bb, rr = capsule(rig, col)
    assert max((aa - a - delta).length, (bb - target).length, abs(rr - 1.5 * radius)) < 1e-5
    assert edit(action='AUTO_HEIGHT') == {'FINISHED'}
    assert abs(col.height - (b - a).length) < 1e-5
    rig.scale = (1, 1, 1)
    # Create a finite, transformed collision mesh and raise it during playback.
    floor = mesh_object("Floor", [(-1,-1,0),(1,-1,0),(1,1,0),(-1,1,0)], [(0,1,2,3)], (.5,.5,.5))
    floor.scale = (2, .7, 1)
    floor.location.z = -.10
    mod = floor.modifiers.new("Collision", 'COLLISION')
    floor.collision.thickness_outer = .005
    # Empty group names are common on meshes separated by material. A group
    # that gains a member during preview must start deforming immediately.
    part = mesh_object("Weight edit", [(.25, 0, 0), (.25,.01,0), (.24,.01,0)], [(0,1,2)], (.5,.5,.5))
    root_group = part.vertex_groups.new(name="Root")
    part.modifiers.new("Armature", 'ARMATURE').object = rig
    bpy.context.view_layer.objects.active = rig
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        preview = dynamics._session
        def settle(n):
            for _ in range(n):
                preview.tick(1)
            return preview.chains[0].positions[-1].z
        assert abs(settle(90) - (-.10 + .025)) < .001
        assert (part.evaluated_get(preview.layer.depsgraph).data.vertices[0].co - part.data.vertices[0].co).length < 1e-6
        root_group.add([0], 1., 'REPLACE')
        floor.location.z += .025
        bpy.context.view_layer.update()
        assert abs(settle(60) - (-.075 + .025)) < .001
        bone = rig.pose.bones["Root"]
        expected_vertex = bone.matrix @ bone.bone.matrix_local.inverted() @ part.data.vertices[0].co
        actual_vertex = part.evaluated_get(preview.layer.depsgraph).data.vertices[0].co
        assert (actual_vertex - expected_vertex).length < 1e-5
        mod.show_viewport = False
        assert settle(90) < -.10 and not preview.scene_contacts.meshes
        mod.show_viewport = True
        cfg.use_scene_collision = False
        settle(1)
        assert not preview.scene_contacts.meshes
    finally:
        bpy.ops.xbone.dynamics_stop()
    col.height = .17
    expected = capsule(rig, col)
    name = rig.name
    with tempfile.TemporaryDirectory() as tmp:
        path = str(Path(tmp) / "capsule.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        loaded = bpy.data.objects[name]
        col = loaded.xbone_dynamics.colliders[0]
        aa, bb, rr = capsule(loaded, col)
        assert (aa - expected[0]).length < 1e-6 and (bb - expected[1]).length < 1e-6
        assert abs(col.height - .17) < 1e-6 and rr == expected[2]
    print("PASS: idle bone envelopes, joint-to-child capsule, authored height round trip and moving native Collision")


def verify_isolated_fk_publication():
    from unittest.mock import patch
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    mount = bones.active
    mount.name = "Mount"
    parent = mount
    for i, name in enumerate(("Skirt", "Mid", "End")):
        bone = bones.new(name)
        bone.head, bone.tail = (.03 * i, 0, -.04 * i), (.03 * i + .01, 0, -.04 * i)
        bone.parent, parent = parent, bone
    bpy.ops.object.mode_set(mode='OBJECT')
    cfg = rig.xbone_dynamics
    cfg.enabled, cfg.use_scene_collision = True, False
    chain = cfg.chains.add()
    chain.root, chain.tip = "Skirt", "End"
    part = mesh_object("Initially unweighted", [(.14,0,0),(.14,.01,0),(.15,.01,0)], [(0,1,2)], (.5,.5,.5))
    group = part.vertex_groups.new(name="Skirt")
    part.modifiers.new("Armature", 'ARMATURE').object = rig
    layer = bpy.context.view_layer
    reference = []
    for fast in (False, True):
        rig.pose.bones["Mid"].rotation_mode = 'XYZ'
        rig.pose.bones["Mid"].rotation_euler.y = 0
        rig.location.x = 0
        layer.update()
        p = dynamics.Preview(rig, bpy.context.scene, layer)
        assert p.fk_input
        p.fk_input = fast
        p.install()
        try:
            p.tick(0)
            if fast:
                with patch.object(dynamics, 'publish_sample', wraps=dynamics.publish_sample) as publish:
                    p.tick(0)
                    assert not publish.called
                    # Fallback temporarily publishes the authored input. It must
                    # restore the output even when the computed sample is unchanged.
                    p.fk_input = False
                    p.tick(0)
                    assert publish.call_count == 2
                    p.fk_input = True
                    publish.reset_mock()
                    p.tick(0)
                    assert publish.call_count == 1
            for i in range(30):
                if i < 10:
                    rig.location.x = .03 * math.sin(i * .1)
                    rig.pose.bones["Mid"].rotation_euler.y = .2 * math.sin(i * .2)
                p.tick(1, dynamics.STEP / 2)
                ev = rig.evaluated_get(layer.depsgraph)
                tip = ev.matrix_world @ ev.pose.bones["End"].head
                assert (tip - p.chains[0].positions[-1]).length < 1e-5
                if not fast:
                    reference.append(tip)
                else:
                    assert (tip - reference[i]).length < 2e-5
                    if i == 15:
                        group.add([0], 1., 'REPLACE')
                    if i > 15:
                        vertex = part.evaluated_get(layer.depsgraph).data.vertices[0].co
                        b = ev.pose.bones["Skirt"]
                        expected = ev.matrix_world @ b.matrix @ b.bone.matrix_local.inverted() @ ev.matrix_world.inverted() @ part.data.vertices[0].co
                        assert (vertex - expected).length < 1e-5
        finally:
            p.close()
    print("PASS: isolated FK publication matches two-pass pose, including newly weighted geometry")


def verify_lateral_constraints():
    from types import SimpleNamespace
    from mathutils import Matrix
    import _xbone_lateral as lateral

    # Shuffled root registration still finds an open row in automatic mode.
    positions = [(0, 0, 0), (2, 0, 0), (1, 0, 0), (3, 0, 0)]
    assert set(lateral.root_pairs(positions, 'AUTO')) == {(0, 2), (1, 2), (1, 3)}
    assert lateral.root_pairs(positions[:2], 'LOOP') == [(0, 1)]
    cfg = next(o.xbone_dynamics for o in bpy.context.scene.objects
               if dynamics.is_xbone(o) and o.xbone_dynamics.chains)
    # Use an ungrouped chain for the baseline and native/reference parameter values.
    prototype = cfg.chains[0]
    lengths = (4, 4, 3)
    names = [[f"strand_{i}_{j}" for j in range(n)] for i, n in enumerate(lengths)]
    poses = [[Vector((.08*i, 0, -.08*j)) for j in range(n)] for i, n in enumerate(lengths)]
    bones = {name: SimpleNamespace(head=point, head_local=point)
             for strand, points in zip(names, poses) for name, point in zip(strand, points)}
    states = [dynamics.ChainState(strand) for strand in names]
    links = lateral.LateralLinks(range(3), states, bones, 'OPEN')
    assert len(links.edges) == 5 and all(i > 0 and j > 0 for _, i, _, j in links.edges)
    loop = lateral.LateralLinks(range(3), states, bones, 'LOOP')
    assert len(loop.edges) == 7 and (2, 2, 0, 2) in loop.edge_list
    # Matching fork rows is one-to-one; different simulation stages/groups cannot couple.
    fork = dynamics.ChainState(names[1], [-1, 0, 0, 1])
    fork_links = lateral.LateralLinks([0, 1], [states[0], fork], bones, 'OPEN')
    assert len(fork_links.edges) == 2

    space = (Matrix.Identity(3), Matrix.Identity(3))
    def simulate(strength, packed):
        for st, pose in zip(states, poses):
            st.reset(pose)
        # Only the first strand has incoming transverse velocity.
        states[0].previous[-1].x -= .008
        inputs = [dynamics.ChainInput(st, [], pose, st.segment_values(prototype), Vector(),
                                     [], None, packed, None) for st, pose in zip(states, poses)]
        for _ in range(8):
            if strength:
                dynamics.advance_lateral(inputs, links, strength, space, (), (0., 1.), dynamics.STEP, 1)
            else:
                for s in inputs:
                    s.chain.advance(s.pose, prototype, s.gravity, [], space, s.values)
        for st, pose in zip(states, poses):
            assert (st.positions[0] - pose[0]).length < 1e-6
            for j, p in enumerate(st.parents[1:], 1):
                assert abs((st.positions[j] - st.positions[p]).length - .08) < 2e-6
        distance_error = sum(abs((a - b).length - .08) for a, b in links.lines([s.positions for s in states]))
        return distance_error, [v.copy() for st in states for v in st.positions]
    free, _ = simulate(0, None)
    error, reference = simulate(.85, None)
    assert error < free * .5, (error, free)
    assert abs(states[1].positions[-1].x - poses[1][-1].x) > .001
    if dynamics.native.lateral_kernel():
        _, actual = simulate(.85, dynamics.native.pack_capsules([]))
        assert max((a-b).length for a, b in zip(reference, actual)) < .0005
    # The reference path fits the branch rotation and scene-mesh contact after
    # lateral projection. Test an actual surface, with both strands initially clear.
    import numpy as np
    from _xblender_mesh_collision import MeshContact
    surface = np.array([(.12,-1,-1),(.12,-1,1),(.12,1,0)])
    mesh = MeshContact(surface, np.array([(0,1,2)], dtype=np.int32))
    mesh.culling, mesh.friction, mesh.surface_margin = False, 0., .002
    mesh.update(surface, surface, .012)
    peers = [states[0], fork]
    ps = [poses[0], [Vector(v) for v in ((.08,0,0), (.08,.02,-.08),(.08,-.02,-.08),(.08,.02,-.16))]]
    for st, pose in zip(peers, ps):
        st.reset(pose)
    fork_bones = {name: SimpleNamespace(head=v, head_local=v)
                  for st, pose in zip(peers, ps) for name, v in zip(st.names, pose)}
    fork_links = lateral.LateralLinks([0, 1], peers, fork_bones, 'OPEN')
    inputs = [dynamics.ChainInput(st, [], pose, [None] + [(1., .25, 5., math.pi, .01)]*(len(pose)-1),
                                  Vector((12, 0, -9.81)), [], None, None, None) for st, pose in zip(peers, ps)]
    for _ in range(30):
        dynamics.advance_lateral(inputs, fork_links, .65, space, [mesh], (0., 1.), dynamics.STEP, 1)
    assert .107 < max(v.x for st in peers for v in st.positions) <= .1081
    a, b = (fork.positions[j] - fork.positions[0] for j in (1, 2))
    assert abs(a.angle(b) - (ps[1][1]-ps[1][0]).angle(ps[1][2]-ps[1][0])) < 1e-5

    # Even one constrained member must participate in the coupled solve, including linear
    # groups that would otherwise use the native kernel. Keep the fork opening intact.
    for strands, points, network in ((states, poses, links), (peers, ps, fork_links)):
        packed = dynamics.native.pack_capsules([])
        inputs = []
        for i, (state, pose) in enumerate(zip(strands, points)):
            state.reset(pose)
            values = [None] + [(1., .25, 5., math.pi, .01)] * (len(pose) - 1)
            inputs.append(dynamics.ChainInput(state, [], pose, values, Vector((18., 0., -9.81)),
                                              [], None, packed, None,
                                              rear_limit=(Vector((1., 0., 0.)), .008) if i == 1 else None))
        for _ in range(24):
            dynamics.advance_lateral(inputs, network, .65, space, (), (0., 1.), dynamics.STEP, 1)
            assert max(p.x - ref.x for p, ref in zip(strands[1].positions, points[1])) <= .00801
        assert max(p.x - ref.x for p, ref in zip(strands[0].positions, points[0])) > .012
    a, b = (fork.positions[j] - fork.positions[0] for j in (1, 2))
    assert abs(a.angle(b) - (ps[1][1]-ps[1][0]).angle(ps[1][2]-ps[1][0])) < 1e-5
    print("PASS: horizontal connectivity, pinned roots, free hems, transmitted motion and solver agreement")


def verify_backward_drift():
    import numpy as np
    from _xblender_mesh_collision import MeshContact
    from mathutils import Quaternion

    rig, _ = make_demo()
    cfg, layer = rig.xbone_dynamics, bpy.context.view_layer
    cfg.colliders.clear()
    cfg.use_scene_collision = False
    cfg.gravity = 0.
    group = dynamics.new_group(cfg)
    chain = cfg.chains[0]
    chain.group_id = group.name
    group.backward_distance = .008
    assert not group.limit_backward_drift
    rig.scale = (1.6, .85, 1.15)
    rig.rotation_euler.z = -.37
    mount = rig.pose.bones["Head"]
    basis = mount.bone.matrix_local.to_quaternion()
    mount.rotation_quaternion = basis.inverted() @ Quaternion((0., 0., 1.), 1.1) @ basis
    layer.update()
    transform = rig.matrix_world.to_3x3() @ mount.matrix.to_3x3() @ mount.bone.matrix_local.to_3x3().inverted()
    rear_axis = transform.inverted().transposed() @ Vector((0., 1., 0.))
    space = rig.matrix_world.to_3x3().inverted()
    root_bone = rig.pose.bones[chain.root]
    assert dynamics.backward_plane(chain, root_bone, rig.matrix_world) is None
    for enabled, sign in ((False, 1.), (True, 1.), (True, -1.)):
        group.limit_backward_drift = enabled
        p = dynamics.Preview(rig, bpy.context.scene, layer)
        try:
            p.install()
            p.tick(1)
            state = p.chains[0]
            reference = [v.copy() for v in state.positions]
            for v in state.previous[1:]:
                v -= sign * .04 * rear_axis.normalized()
            drift = []
            for _ in range(6):
                p.tick(1)
                evaluated = rig.evaluated_get(layer.depsgraph)
                for i, name in enumerate(state.names[1:], 1):
                    joint = state.positions[i]
                    assert (evaluated.matrix_world @ evaluated.pose.bones[name].head - joint).length < 3e-5
                    assert abs((space @ (joint-state.positions[i-1])).length -
                               (space @ (reference[i]-reference[i-1])).length) < 3e-5
                    drift.append((joint-reference[i]).dot(rear_axis))
            if not enabled:
                assert max(drift) > .012
            elif sign > 0:
                assert .006 < max(drift) <= .00802, max(drift)
            else:
                assert min(drift) < -.012
                mount.rotation_quaternion = basis.inverted() @ Quaternion((0., 0., 1.), -.8) @ basis
                layer.update()
                p.tick(1)
                moved = rig.matrix_world @ mount.matrix @ mount.bone.matrix_local.inverted()
                normal = moved.to_3x3().inverted().transposed() @ Vector((0., 1., 0.))
                for i, name in enumerate(state.names):
                    animated = moved @ rig.data.bones[name].head_local
                    assert (state.positions[i] - animated).dot(normal) <= .00802
        finally:
            p.close()
    chain.overrides = {'backward_distance'}
    assert dynamics.backward_plane(chain, root_bone, rig.matrix_world) is None
    # Intersect the rear limit with a supporting surface while the link is free to stretch.
    surface = np.array([(-2., -2., -.1), (2., -2., -.1), (0., 2., -.1)])
    floor = MeshContact(surface, np.array([(0, 1, 2)], dtype=np.int32))
    floor.culling, floor.friction, floor.surface_margin = False, 0., .002
    floor.update(surface, surface, .012)
    pose = [Vector((0., 0., 0.)), Vector((.4, 0., 0.))]
    state = dynamics.ChainState(["Anchor", "Tip"])
    state.reset(pose)
    for _ in range(48):
        state.advance(pose, chain, Vector((0., 12., -9.81)), [],
                      values=[None, (0., 0., 5., math.pi, .01)], meshes=[floor],
                      elastic=(.95, 1.1), rear_limit=(Vector((0., 1., 0.)), .015))
        point = state.positions[1]
        assert point.y <= .01501 and point.z >= -.0881, tuple(point)
        assert .4*.95 - 1e-5 <= point.length <= .4*1.1 + 1e-5
    assert point.y > .013 and point.z < -.086
    print("PASS: backward drift follows the rotated mount, respects scale and permits forward motion")


def verify_position_follow():
    from mathutils import Quaternion

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    rig.data.edit_bones.active.name = "Torso"
    for x, chain in ((0., "Scarf"), (-.25, "Left"), (.25, "Right"), (.4, "Center")):
        parent = "Torso"
        names = ("Knot", "Scarf", "Scarf Tip") if chain == "Scarf" else (chain, chain + " Tip")
        for i, name in enumerate(names):
            bone = rig.data.edit_bones.new(name)
            bone.parent = rig.data.edit_bones[parent]
            bone.head, bone.tail = (x, .15 * (i + 1), .2), (x, .15 * (i + 2), .2)
            parent = name
    bone = rig.data.edit_bones.new("Animated Knot")
    bone.parent = rig.data.edit_bones["Torso"]
    bone.head, bone.tail = (0, .2, .5), (0, .3, .5)
    bpy.ops.object.mode_set(mode='POSE')
    layer = bpy.context.view_layer
    bones = rig.pose.bones
    follow = bpy.ops.xbone.add_position_follow
    follow_type = 'MULTI_BONE_POSITION_FOLLOW'
    bind = dict(owner="Knot", target_a="Left Tip", target_b="Right Tip")
    start = bones["Knot"].head.copy()
    assert follow(**bind) == {'FINISHED'} and follow(**bind) == {'FINISHED'}
    constraints = bones["Knot"].constraints
    assert len(constraints) == 1 and constraints[0].type == follow_type
    assert {r.subtarget for r in constraints[0].targets} == {"Left Tip", "Right Tip"}
    assert follow(owner="Knot", target_a="Scarf", target_b="Left") == {'CANCELLED'}
    layer.update()
    assert (bones["Knot"].head - start).length < 1e-6
    bones["Left"].location.x = .1
    layer.update()
    assert (bones["Knot"].head - start - Vector((.05, 0, 0))).length < 1e-5
    bones["Right"].location.x = .1
    layer.update()
    assert (bones["Knot"].head - start - Vector((.1, 0, 0))).length < 1e-5
    bones["Left"].location.x = bones["Right"].location.x = 0
    bones["Torso"].rotation_quaternion = Quaternion((0., 0., 1.), .7)
    layer.update()
    torso_delta = bones["Torso"].matrix @ bones["Torso"].bone.matrix_local.inverted()
    assert (bones["Knot"].head - torso_delta @ start).length < 1e-5

    # Upgrade a saved two-target binding after its sources have moved. New sources bind to
    # their current position in the rotated parent frame. Existing sources keep their bind pose.
    def round_trip(obj):
        name = obj.name
        with tempfile.TemporaryDirectory() as tmp:
            path = str(Path(tmp) / "follow.blend")
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
        return bpy.data.objects[name]

    # Reconstruct the two native Transform mappings used by older .blend files, including
    # their bind reference and weights. Loading this file must retain the original pose.
    constraints.remove(constraints[0])
    for name in ("Left Tip", "Right Tip"):
        con = constraints.new('TRANSFORM')
        con.name = "Position Follow · " + name
        con.target, con.subtarget = rig, name
        con.space_object, con.space_subtarget = rig, "Torso"
        con.owner_space = con.target_space = 'CUSTOM'
        con.mix_mode = 'ADD'
        con.use_motion_extrapolate = True
        con.influence = .5
        offset = bones["Torso"].matrix.inverted() @ bones[name].head
        for axis, value in zip("xyz", offset):
            setattr(con, "from_min_" + axis, value)
            setattr(con, "from_max_" + axis, value + 1.)
            setattr(con, "to_max_" + axis, 1.)
        animated = bones["Animated Knot"].constraints.copy(con)
        if name == "Left Tip":
            animated.keyframe_insert(data_path="influence", frame=1)
    rig = round_trip(rig)
    layer, bones = bpy.context.view_layer, rig.pose.bones
    anchor = bones["Knot"]
    assert [c.type for c in anchor.constraints] == [follow_type]
    assert [c.type for c in bones["Animated Knot"].constraints] == ['TRANSFORM', 'TRANSFORM']
    assert (anchor.head - torso_delta @ start).length < 1e-5
    unrelated = anchor.constraints.new('TRANSFORM')
    unrelated.name = "Authored offset"
    unrelated.target, unrelated.subtarget, unrelated.influence = rig, "Torso", 0.
    unrelated.space_object, unrelated.space_subtarget = rig, "Torso"
    unrelated.target_space = unrelated.owner_space = 'CUSTOM'
    unrelated.mix_mode = 'ADD'
    targets = ("Left Tip", "Right Tip", "Center Tip")

    def set_targets(names, weights):
        return follow(owner="Knot", targets=[{"name": n, "weight": w} for n, w in zip(names, weights, strict=True)])

    def check_head(names, weights):
        layer.update()
        displacement = sum(((bones[n].head - bind_heads[n]) * w for n, w in zip(names, weights, strict=True)),
                           Vector()) / sum(weights)
        assert (anchor.head - origin - displacement).length < 2e-5, (anchor.head, origin + displacement)

    layer.update()
    origin = anchor.head.copy()
    bind_heads = {n: bones[n].head.copy() for n in targets}
    bones["Left"].location.z = .06
    bones["Center"].location = (.03, -.08, .12)
    layer.update()
    bind_heads["Center Tip"] = bones["Center Tip"].head.copy()
    assert set_targets(targets, (1, 2, 3)) == {'FINISHED'}
    check_head(targets, (1, 2, 3))
    assert [c.type for c in anchor.constraints] == [follow_type, 'TRANSFORM']
    native = anchor.constraints[0]
    assert {t.subtarget for t in native.targets} == set(targets)
    assert all(t.target == rig and t.is_bound for t in native.targets)
    native.name = "Artist's follow label"
    assert all(rig.path_resolve(t.path_from_id("weight")) == t.weight for t in native.targets)
    for n, delta in (("Left", (.16, .02, 0)), ("Right", (-.02, .09, 0)), ("Center", (.03, .04, .08))):
        bones[n].location += Vector(delta)
    check_head(targets, (1, 2, 3))
    # Reordering rows or multiplying all weights by a constant keeps the same result.
    assert set_targets(targets[::-1], (30, 20, 10)) == {'FINISHED'}
    check_head(targets, (1, 2, 3))
    assert len(anchor.constraints) == 2 and anchor.constraints.get(unrelated.name) == unrelated
    assert set_targets(targets, (0, 1, 0)) == {'FINISHED'}
    check_head(targets, (0, 1, 0))
    assert set_targets(targets, (1, 2, 3)) == {'FINISHED'}

    def snapshot():
        return [(t.target, t.subtarget, t.weight, tuple(t.bind_position), t.is_bound) for t in native.targets]

    before = snapshot()
    for invalid, weights in (((), ()), (("Left Tip", "Right Tip", "Left Tip"), (1, 2, 3)),
                             (("Left Tip", "Right Tip", "Unknown"), (1, 2, 3)),
                             (("Left Tip", "Right Tip", "Scarf"), (1, 2, 3)),
                             (targets, (1, 2, -1)), (targets, (0, 0, 0))):
        assert set_targets(invalid, weights) == {'CANCELLED'}
        assert snapshot() == before
    check_head(targets, (1, 2, 3))

    assert set_targets(targets[1:], (3, 1)) == {'FINISHED'}
    assert len(anchor.constraints) == 2 and anchor.constraints.get(unrelated.name) == unrelated
    assert anchor.constraints["Artist's follow label"] == native
    assert {t.subtarget for t in native.targets} == set(targets[1:])
    check_head(targets[1:], (3, 1))
    # Native constraint targets follow Blender bone renames. The edited list still owns them.
    rig.data.bones["Center Tip"].name = "Center End"
    bind_heads["Center End"] = bind_heads.pop("Center Tip")
    targets = ("Left Tip", "Right Tip", "Center End")
    layer.update()
    bind_heads["Left Tip"] = bones["Left Tip"].head.copy()
    assert set_targets(targets, (2, 3, 5)) == {'FINISHED'}
    check_head(targets, (2, 3, 5))
    assert len(anchor.constraints) == 2 and anchor.constraints.get(unrelated.name) == unrelated

    rig = round_trip(rig)
    layer, bones = bpy.context.view_layer, rig.pose.bones
    anchor = bones["Knot"]
    assert anchor.constraints["Artist's follow label"].type == follow_type
    check_head(targets, (2, 3, 5))

    cfg = rig.xbone_dynamics
    cfg.enabled, cfg.gravity = True, 0.
    for root, tip in zip(("Scarf", "Left", "Right", "Center"), ("Scarf Tip", *targets), strict=True):
        chain = cfg.chains.add()
        chain.root, chain.tip = root, tip
    baseline = [bones[name].head.copy() for name in ("Knot", *targets)]
    p = dynamics.Preview(rig, bpy.context.scene, layer)
    assert p.depths == [1, 0, 0, 0]
    try:
        p.install()
        p.tick(1)
        for i, state in enumerate(p.chains[1:], 1):
            state.previous[1].z -= i * .015
        p.tick(3)
        evaluated = rig.evaluated_get(layer.depsgraph).pose.bones
        displacement = sum(((evaluated[n].head - b) * w for n, b, w in zip(targets, baseline[1:], (.2, .3, .5))),
                           Vector())
        assert displacement.length > .001
        assert (evaluated["Knot"].head - baseline[0] - displacement).length < 2e-5
        assert (evaluated["Scarf"].head - p.chains[0].positions[0]).length < 2e-5
    finally:
        p.close()
    # The same selection workflow is available on a regular armature in a non-neutral pose.
    bpy.ops.object.mode_set(mode='OBJECT')
    bpy.ops.object.armature_add(enter_editmode=True)
    rig = bpy.context.object
    edits = rig.data.edit_bones
    edits.active.name = "Torso"
    for i, name in enumerate(("Anchor", "A", "B", "C")):
        b = edits.new(name)
        b.head, b.tail = (i, .2, 0), (i, .3, 0)
        b.parent = edits["Torso"]
    child = edits.new("Anchor Child")
    child.head, child.tail, child.parent = (0, .4, 0), (0, .5, 0), edits["Anchor"]
    bpy.ops.object.mode_set(mode='POSE')
    bones = rig.pose.bones
    rig.location = (.7, -.3, .4)
    rig.rotation_euler.z = .38
    rig.scale = (1.4, .8, 1.1)
    bones["Torso"].rotation_quaternion = Quaternion((0., 0., 1.), .65)
    bones["A"].location.y = .1
    assert bpy.ops.pose.select_all(action='DESELECT') == {'FINISHED'}
    for name in ("Anchor", "A", "B", "C"):
        bones[name].select = True
    rig.data.bones.active = rig.data.bones["Anchor"]
    layer.update()
    anchor_position = bones["Anchor"].head.copy()
    anchor_axes = bones["Anchor"].matrix.to_3x3().copy()
    source_position = bones["A"].head.copy()
    # Use the same native operator and enum as the Add Bone Constraint menu.
    assert bpy.ops.pose.constraint_add(type=follow_type) == {'FINISHED'}
    layer.update()
    constraints = bones["Anchor"].constraints
    assert len(constraints) == 1 and constraints[0].type == follow_type
    rows = constraints[0].targets
    assert {t.subtarget for t in rows} == {"A", "B", "C"}
    assert all(t.target == rig and t.is_bound for t in rows)
    assert (bones["Anchor"].head - anchor_position).length < 1e-5
    # Duplicating a card owns a separate editable target list.
    duplicate = constraints.copy(constraints[0])
    duplicate.targets[0].weight = 0.
    assert len(duplicate.targets) == 3 and rows[0].weight > 0.
    constraints.remove(duplicate)
    bones["A"].location.z += .15
    layer.update()
    expected = anchor_position + (bones["A"].head - source_position) / 3
    assert (bones["Anchor"].head - expected).length < 1e-5
    # Editing weights and target rows directly in the stack must immediately update the pose.
    next(t for t in rows if t.subtarget == "A").weight = 4
    layer.update()
    assert (bones["Anchor"].head - anchor_position - (bones["A"].head - source_position) * (4 / 6)).length < 1e-5
    rows.remove(next(t for t in rows if t.subtarget == "B"))
    rows.remove(next(t for t in rows if t.subtarget == "C"))
    layer.update()
    assert len(bones["Anchor"].constraints) == 1
    assert (bones["Anchor"].head - anchor_position - (bones["A"].head - source_position)).length < 1e-5
    # A source picked later captures its current evaluated location, even with a rotated parent.
    bones["B"].location.z = .21
    layer.update()
    b_start = bones["B"].head.copy()
    b_row = rows.new()
    b_row.target = rig
    b_row.subtarget = "B"
    b_row.weight = 4
    layer.update()
    assert b_row.is_bound
    bones["B"].location.z += .12
    layer.update()
    movement = (bones["A"].head - source_position + bones["B"].head - b_start) * .5
    assert (bones["Anchor"].head - anchor_position - movement).length < 1e-5
    assert all((a - b).length < 1e-5 for a, b in zip(anchor_axes, bones["Anchor"].matrix.to_3x3()))
    with bpy.context.temp_override(constraint=constraints[0], pose_bone=bones["Anchor"], object=rig):
        assert bpy.ops.constraint.position_follow_add_selected() == {'FINISHED'}
        assert {t.subtarget for t in rows} == {"A", "B", "C"}
        assert bpy.ops.constraint.add_target() == {'FINISHED'}
        assert len(rows) == 4 and not rows[-1].is_bound
        assert bpy.ops.constraint.remove_target(index=3) == {'FINISHED'}
        assert bpy.ops.constraint.position_follow_rebind() == {'FINISHED'}
    layer.update()
    assert (bones["Anchor"].head - anchor_position).length < 1e-5
    # Indexed animation must continue to address the same bone after deleting another row.
    for row, value in zip(rows, (.75, .375, .25), strict=True):
        row.weight = value
        row.keyframe_insert(data_path="weight", frame=1)
    keyed_targets = [t.subtarget for t in rows]
    rows.remove(rows[0])
    bpy.context.scene.frame_set(1)
    assert [t.subtarget for t in rows] == keyed_targets[1:]
    ad = rig.animation_data
    curves = ad.action.layers[0].strips[0].channelbag(ad.action_slot).fcurves
    assert {fc.data_path for fc in curves} == {t.path_from_id("weight") for t in rows}
    assert [t.weight for t in rows] == [.375, .25]
    second = constraints.new(follow_type)
    with bpy.context.temp_override(constraint=second, pose_bone=bones["Anchor"], object=rig):
        assert bpy.ops.constraint.position_follow_add_selected() == {'FINISHED'}
    assert len(rows) == 2 and {t.subtarget for t in second.targets} == {"A", "B", "C"}
    constraints.remove(second)
    bones["Anchor Child"].select = True
    assert bpy.ops.pose.constraint_add(type=follow_type) == {'CANCELLED'}
    assert len(constraints) == 1
    print("PASS: native multi-bone constraint stack, saved two-bone binds, target edits, rename and simulation order")


if __name__ == "__main__":
    if "--gizmo-test" in sys.argv:
        move_gizmo_test()
    elif "--window-test" in sys.argv:
        def begin_window_test():
            win = bpy.context.window_manager.windows[0]
            area = next(a for a in win.screen.areas if a.type == 'VIEW_3D')
            region = next(r for r in area.regions if r.type == 'WINDOW')
            with bpy.context.temp_override(window=win, area=area, region=region):
                rig, _ = make_demo(reset=False)
                window_test(rig)
            return None
        bpy.app.timers.register(begin_window_test, first_interval=.25)
    else:
        rig, hair = make_demo()
        if "--demo" not in sys.argv:
            verify(rig, hair)
            verify_subtree()
            verify_nested_chains()
            verify_dynamics_groups()
            verify_chain_tree_assignment()
            verify_group_mirror()
            verify_scene_and_capsule_collision()
            verify_isolated_fk_publication()
            verify_lateral_constraints()
            verify_axial_elasticity()
            verify_backward_drift()
            verify_position_follow()
