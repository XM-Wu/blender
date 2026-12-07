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
        if frame >= 8:
            current = [(*cap, .015 + .01 * math.sin(frame * .2)) for cap in current]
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
    values = [None] + [(30., .24, 3., .35, 0.)] * (len(rest) - 1)
    for frame in range(40):
        pose = [p + Vector((0., .03 * math.sin(.2 * frame), 0.)) for p in rest]
        contacts = [(Vector((.13, .02, -.025)), Vector((.18, .02, -.03)), .018, .028)]
        packed = dynamics.native.pack_capsules(contacts)
        for state, capsules in zip(states, (None, packed)):
            state.advance(pose, cfg, Vector((0, 0, -9.81)), contacts, values=values,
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


def verify_descendants_skip_controls():
    from _xbone_collision_view import bone_shapes
    from xbone_rigging.bone_groups import CONTROL_GATE

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    arm = rig.data
    edit = arm.edit_bones
    edit.active.name = "Mount"
    fk = arm.collections.new("Additional FK")
    hidden_fk = arm.collections.new("Hidden controllers", parent=fk)
    hidden_fk[CONTROL_GATE] = True

    def joint(name, parent, head, *, deform=True, collection=None):
        b = edit.new(name)
        b.head, b.tail = head, Vector(head) + Vector((0., .1, 0.))
        b.parent, b.use_deform = edit[parent], deform
        if collection:
            collection.assign(b)

    for side, x in (('L', 1.), ('R', -1.)):
        root, mid, tip = (n + '.' + side for n in ("Root", "Mid", "Tip"))
        joint(root, "Mount", (x, 0., 0.))
        parent = root
        if side == 'L':
            joint("Renamed controller", root, (x, .1, 0.), deform=False, collection=fk)
            parent = "Renamed controller"
        joint(mid, parent, (x, .2, 0.))
        joint(tip, mid, (x, .4, 0.), deform=False)  # An unweighted end joint is still a valid particle.
    joint("Duplicate input", "Root.L", (1., .2, 0.), deform=False, collection=hidden_fk)
    joint("MCH.Output", "Mid.L", (1., .4, 0.), deform=False)
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    assert dynamics.add_selected_roots(rig, [edit["Root.R"]], ensure_group=False) == 1
    right = cfg.chains[0]
    assert right.tip == "Tip.R"
    assert dynamics.add_selected_roots(rig, [edit["Root.L"]], ensure_group=False) == 1
    left = cfg.chains[1]
    assert left.tip == "Tip.L"
    expected = ["Root.L", "Mid.L", "Tip.L"]
    assert dynamics.chain_state(rig, left, edit).names == expected
    left.terminal_joints.add().bone = "Mid.L"
    assert dynamics.chain_state(rig, left, edit).names == expected[:2]
    left.terminal_joints.clear()
    bpy.ops.object.mode_set(mode='OBJECT')
    assert len(bone_shapes(rig, rig.evaluated_get(bpy.context.evaluated_depsgraph_get()))) == 4
    cfg.chain_index = 0
    assert bpy.ops.xbone.dynamics_mirror_chain() == {'FINISHED'}
    left = cfg.chains[1]
    assert dynamics.chain_state(rig, left).names == expected
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        p = dynamics._session
        p.tick(2)
        evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
        state = p.chains[1]
        assert state.names == expected and list(state.parents) == [-1, 0, 1]
        for i, name in enumerate(expected):
            assert (evaluated.pose.bones[name].head - state.positions[i]).length < 3e-5
        assert all(not rig.pose.bones[n].constraints for n in ("Renamed controller", "Duplicate input", "MCH.Output"))
    finally:
        bpy.ops.xbone.dynamics_stop()
    left.all_descendants = False
    assert dynamics.chain_state(rig, left).names == ["Root.L", "Renamed controller", "Mid.L", "Tip.L"]
    print("PASS: descendant chains skip controls in edit, mirror, overlay and simulation, keeping real branches and tips")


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

    # This collider follows a simulated joint through a constraint. It must
    # be sampled from the authored graph, even when the previous pose is live.
    con.influence = 1.
    collider = cfg.colliders.add()
    collider.shape, collider.bone, collider.radius = 'CAPSULE', display.name, .012
    traces = []
    for staged in (True, False):
        rig.location, ctrl.rotation_euler.z = base, 0
        p = dynamics.Preview(rig, bpy.context.scene, bpy.context.view_layer)
        if staged:
            p.direct_links = False
        p.install()
        trace = []
        try:
            for steps in (0, 1, 3, 2, 4, 1):
                rig.location.x += .002
                ctrl.rotation_euler.z += .02
                p.tick(steps)
                start, end, _ = next(iter(p.collider_sample.values()))
                trace.extend((start.copy(), end.copy()))
                trace.extend(point.copy() for chain in p.chains for point in chain.positions)
                evaluated = rig.evaluated_get(p.layer.depsgraph)
                trace.extend(evaluated.pose.bones[n].head.copy() for c in p.chains for n in c.names)
            assert bool(p.state["_xbone_fk_rig_uid"]) == (not staged)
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


def verify_collider_editing():
    from _xbone_collision import capsule
    from _xbone_collision_view import CapsuleEdit
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    spine = bones.active
    spine.name, spine.head, spine.tail = "Spine", (0, 0, 0), (0, 0, 1)
    for x in (-1, 1):
        child = bones.new(f"Branch {x}")
        child.head, child.tail, child.parent = (x, 0, 1), (x, 1, 1), spine
    control = bones.new("FK.Spine")
    control.head, control.tail, control.parent = spine.tail, (0, 1, 1), spine
    control.use_connect, control.use_deform = True, False
    bpy.ops.armature.select_all(action='DESELECT')
    bones.active, spine.select = spine, True
    edit = bpy.ops.xbone.dynamics_edit
    assert edit(action='COLLIDER') == {'FINISHED'}
    cfg = rig.xbone_dynamics
    col = cfg.colliders[0]
    assert col.bone == spine.name and not col.end
    assert (capsule(rig, col)[1] - spine.tail).length < 1e-6
    bones["Branch 1"].select = True
    assert edit(action='COLLIDER') == {'FINISHED'}
    assert cfg.colliders[1].end == "Branch 1"
    bones["Branch 1"].select = False
    bones["Branch -1"].use_connect = True
    assert edit(action='COLLIDER') == {'FINISHED'}
    assert cfg.colliders[2].end == "Branch -1"
    bpy.ops.object.mode_set(mode='OBJECT')
    cfg.collider_index = 1
    col = cfg.colliders[1]
    col.height, col.offset, col.axis_rotation = .7, (.2, 0, 0), (0, 1, 0, 0)
    col.radius = .33
    assert edit(action='ALIGN_CAPSULE') == {'FINISHED'}
    a, b, radius = capsule(rig, col)
    assert not col.end and "cylinder_height" not in col
    assert (a - rig.pose.bones["Spine"].head).length < 1e-6
    assert (b - rig.pose.bones["Spine"].tail).length < 1e-6 and abs(radius - .33) < 1e-6
    for shape in ('CAPSULE', 'SPHERE'):
        col.shape = shape
        draft = CapsuleEdit(bpy.context, rig, col)
        delta = Vector((.3, -.1, .5))
        radial = Vector((1, 0, 0))
        start, end, _ = capsule(rig, col)
        draft.move('MOVE', delta, radial)
        assert max((draft.a - start - delta).length, (draft.b - end - delta).length) < 1e-6
        if shape == 'CAPSULE':
            draft.move('START', -delta, radial)
            assert (draft.a - start).length < 1e-6 and (draft.b - end - delta).length < 1e-6
            draft.move('END', -delta, radial)
            assert (draft.a - start).length < 1e-6 and (draft.b - end).length < 1e-6
        draft.move('RADIUS', .2 * radial, radial)
        assert abs(draft.radius - radius - .2) < 1e-6 and abs(col.radius - radius) < 1e-6
    # Removing the active item keeps the same index when the next item takes
    # its place. The collection edit must explicitly invalidate the viewport.
    from unittest.mock import patch
    from _xbone_collision_view import draw_overlay

    cfg.enabled = True
    area = next(area for area in bpy.context.screen.areas if area.type == 'VIEW_3D')

    def drawn_shapes(*, filled=False):
        with bpy.context.temp_override(area=area), patch("gpu.state"), patch("_xbone_collision_view._draw_capsules") as draw:
            draw_overlay()
            return sum(len(call.args[0]) for call in draw.call_args_list if call.kwargs.get("filled", False) == filled)

    assert drawn_shapes() == 3
    assert drawn_shapes(filled=True) == 2  # Sphere stays a wire. Both capsules have a fill.
    cfg.colliders[0].fill_color = (.2, .3, .4, 0.)
    assert drawn_shapes(filled=True) == 1 and drawn_shapes() == 3
    with patch.object(dynamics, "redraw_preview_controls") as redraw:
        assert edit(action='REMOVE_COLLIDER', index=1) == {'FINISHED'}
        redraw.assert_called()
        assert cfg.collider_index == 1 and [c.end for c in cfg.colliders] == ["", "Branch -1"]
        assert drawn_shapes() == 2
        assert edit(action='REMOVE_COLLIDER', index=1) == {'FINISHED'}
        redraw.reset_mock()
        assert edit(action='REMOVE_COLLIDER', index=0) == {'FINISHED'}
        redraw.assert_called()
        assert not cfg.colliders and cfg.collider_index == 0
        assert drawn_shapes() == 0
    print("PASS: branched capsule attachment, fit to bone, independent endpoint, move and radius handles")


def verify_collider_gizmo_history():
    import _xbone_collision_view as view
    from _xbone_collision import capsule, tapered_contact
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add()
    rig = bpy.context.object
    rig.xbone_dynamics.enabled = True
    bone = rig.data.bones[0]
    rig.data.bones.active = bone
    rig.rotation_euler.z = .7
    bpy.context.view_layer.update()
    assert bpy.ops.xbone.dynamics_edit(action='COLLIDER') == {'FINISHED'}
    bpy.ops.ed.undo_push(message="Created collider")
    col = rig.xbone_dynamics.colliders[0]
    ed = view._editor = view.CapsuleEdit(bpy.context, rig, col)
    initial = ed.snapshot()
    assert (ed.world_rotation() @ Vector((0, 1, 0)) - ed.axis).length < 1e-6
    # Drive Blender's transform engine in the viewport context, with the rig still selected.
    area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    wm = bpy.context.window_manager
    wm["_xbone_collider_edit"] = True
    with bpy.context.temp_override(area=area, region=region):
        transform = bpy.ops.transform.xbone_collider
        assert transform.poll()
        shift = Vector((.13, -.29, .42))
        rig_matrix = rig.matrix_world.copy()
        assert transform(mode='TRANSLATION', value=(*shift, 0.)) == {'FINISHED'}
        assert ed.feedback[0] == 'WHOLE' and (Vector(ed.feedback[1]) - shift).length < 1e-5
        assert max((ed.a - initial[0] - shift).length, (ed.b - initial[1] - shift).length) < 1e-5
        mid = (ed.a + ed.b) * .5
        before_rot = ed.b - ed.a
        # Rotate about an axis perpendicular to this particular test bone.
        axis_index = min(range(3), key=lambda i: abs(before_rot[i]))
        mask = tuple(i == axis_index for i in range(3))
        assert transform(mode='ROTATION', value=(math.pi/2, 0., 0., 0.), constraint_axis=mask) == {'FINISHED'}
        assert ed.feedback[0] == 'ROTATE' and abs(ed.feedback[1][0] - math.pi/2) < 1e-6
        from mathutils import Matrix
        expected = Matrix.Rotation(math.pi/2, 3, "XYZ"[axis_index]) @ before_rot
        assert (ed.b - ed.a - expected).length < 1e-5 and abs(ed.radius - initial[3]) < 1e-6
        assert ((ed.a + ed.b)*.5 - mid).length < 1e-5
        ed.set_field('separate', True)
        ed.set_field('end_radius', .44)
        assert transform(mode='RESIZE', value=(2., 2., 2., 0.)) == {'FINISHED'}
        assert ed.feedback == ('SCALE', (2., 2., 2.))
        assert (ed.b-ed.a-expected*2).length < 1e-5
        assert abs(ed.radius-2*initial[3]) < 1e-5 and abs(ed.end_radius-.88) < 1e-5
        assert ((ed.a + ed.b)*.5 - mid).length < 1e-5 and rig.matrix_world == rig_matrix
        assert len(ed.history) == 5
        while ed.history:
            ed.undo()
        assert ed.snapshot() == initial
        rig, col = ed.rig, ed.collider
        bpy.ops.object.mode_set(mode='EDIT')
        rest = [(b.head.copy(), b.tail.copy()) for b in rig.data.edit_bones]
        slot = bpy.context.scene.transform_orientation_slots[0]
        slot.type = 'LOCAL'
        assert transform(mode='RESIZE', value=(1., 2., 1., 0.)) == {'FINISHED'}
        assert ((ed.b - ed.a) - 2 * (initial[1] - initial[0])).length < 1e-5
        assert abs(ed.radius - initial[3]) < 1e-5
        assert [(b.head, b.tail) for b in rig.data.edit_bones] == rest
        ed.undo()
        bpy.ops.object.mode_set(mode='OBJECT')
        rig, col = ed.rig, ed.collider
        bpy.context.scene.transform_orientation_slots[0].type = 'GLOBAL'
        col.shape = 'SPHERE'
        sphere = view._editor = view.CapsuleEdit(bpy.context, rig, col)
        center = sphere.a.copy()
        assert transform(mode='RESIZE', value=(1., 8., 1., 0.)) == {'FINISHED'}
        assert (sphere.a-center).length < 1e-5 and sphere.b == sphere.a
        assert abs(sphere.radius - initial[3]*2) < 1e-5
        sphere.undo()
        rig, col = sphere.rig, sphere.collider
        col.shape = 'CAPSULE'
        view._editor = ed
        ed.rig, ed.collider = rig, col
        draft = wm.xbone_capsule_draft
        for target, index in (('START', 0), ('END', 1)):
            assert bpy.ops.xbone.dynamics_collider_move_target(target=target) == {'FINISHED'}
            assert (draft.move_position - initial[index]).length < 1e-6
            assert transform(mode='TRANSLATION', value=(*shift, 0.)) == {'FINISHED'}
            assert ed.feedback[0] == target
            assert (ed.position(target) - initial[index] - shift).length < 1e-6
            assert ed.snapshot()[1-index] == initial[1-index] and ed.radius == initial[3]
            # Exact coordinate input uses the same target and has its own undo step.
            draft.move_position = initial[index] - shift
            assert (ed.position(target) - initial[index] + shift).length < 1e-6
            assert ed.snapshot()[1-index] == initial[1-index]
            ed.undo()
            ed.undo()
            assert ed.snapshot() == initial
        assert bpy.ops.xbone.dynamics_collider_move_target(target='WHOLE') == {'FINISHED'}
        assert (draft.move_position - (ed.a + ed.b)*.5).length < 1e-6
        assert (draft.world_rotation.to_quaternion() @ Vector((0, 1, 0)) - ed.axis).length < 1e-5
    del wm["_xbone_collider_edit"]
    # Exercise the drag modal directly, without injecting events into a window.
    from types import SimpleNamespace
    from unittest.mock import patch
    from mathutils import Quaternion
    drag = SimpleNamespace(session=ed, part='END', radial=ed.axis, previous_feedback=None,
                           depth=ed.b.copy(), saved=ed.snapshot(), offset=Vector(), mouse=Vector((0, 0)),
                           segments=[])
    ctx = SimpleNamespace(region=None, region_data=SimpleNamespace(view_rotation=Quaternion()),
                          preferences=bpy.context.preferences)
    event = SimpleNamespace(type='MOUSEMOVE', value='NOTHING', mouse_region_x=1, mouse_region_y=2,
                            ctrl=False, oskey=False, shift=False)
    with patch.object(view, 'region_2d_to_location_3d', side_effect=lambda r, v, xy, p: Vector((*xy, 0))):
        view.XBD_OT_drag_collider.modal(drag, ctx, event)
        assert (ed.b - initial[1] - Vector((1, 2, 0))).length < 1e-6 and ed.a == initial[0]
        snap = Vector((.4, .6, .8))
        drag.segments = [((snap, Vector((1, 2)), 1.), (snap, Vector((1, 2)), 1.))]
        event.ctrl = True
        view.XBD_OT_drag_collider.modal(drag, ctx, event)
        assert (ed.b - snap).length < 1e-6
    view.XBD_OT_drag_collider.cancel(drag, ctx)
    assert ed.snapshot() == initial and not ed.history
    delta = Vector((.2, .4, -.1))
    ed.move('MOVE', delta, ed.axis)
    ed.record(initial)
    translated = ed.snapshot()
    ed.set_field('separate', True)
    ed.set_field('end_radius', .44)
    ed.undo()
    assert ed.separate and ed.end_radius == ed.radius
    ed.undo()
    assert ed.snapshot() == translated
    ed.undo()
    ed.undo()
    assert ed.snapshot() == initial and len(ed.rig.xbone_dynamics.colliders) == 1
    for _ in range(3):
        ed.undo(redo=True)
    assert abs(ed.end_radius - .44) < 1e-6 and ed.snapshot()[0] == translated[0]
    assert bpy.ops.xbone.dynamics_finish_collider() == {'FINISHED'}
    rig = bpy.context.object
    col = rig.xbone_dynamics.colliders[0]
    assert capsule(rig, col)[-1] == col.end_radius and abs(col.end_radius - .44) < 1e-6
    # Exiting creates no extra step. Scene undo restores the preceding edit.
    bpy.ops.ed.undo()
    rig = bpy.context.object
    col = rig.xbone_dynamics.colliders[0]
    assert col.separate_radii and abs(col.end_radius - col.radius) < 1e-6
    bpy.ops.ed.redo()
    rig = bpy.context.object
    col = rig.xbone_dynamics.colliders[0]
    assert abs(col.end_radius - .44) < 1e-6
    with tempfile.TemporaryDirectory() as tmp:
        path = str(Path(tmp) / "taper.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        rig = bpy.context.object
        col = rig.xbone_dynamics.colliders[0]
        assert col.separate_radii and abs(capsule(rig, col)[3] - .44) < 1e-6

    # At the midpoint on screen, a perspective-projected segment is not halfway in world space.
    a, b = Vector((0, 0, 0)), Vector((3, 0, 0))
    segments = [((a, Vector((0, 0)), 1.), (b, Vector((60, 0)), 2.))]
    assert view.snap_to_bone(segments, Vector((30, 2)), 8) == Vector((1, 0, 0))
    assert view.snap_to_bone(segments, Vector((55, 1)), 8) == b
    assert view.snap_to_bone(segments, Vector((30, 12)), 8) is None
    edge, axis = Vector((0, 1, 0)), Vector((1, 0, 0))
    for x, touches in ((0., False), (1., True)):
        _, _, depth = tapered_contact(edge, Vector((x, -.5, .15)), axis, .05, .20)
        assert (depth > 0.) == touches
    print("PASS: collider gesture and scene undo/redo, local axes, perspective bone snapping and tapered contacts")


def verify_collider_numeric_rotation_and_color():
    import _xbone_collision_view as view
    from _xbone_collision import capsule
    from mathutils import Euler, Quaternion
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    root = bones.active
    root.name = "Mount"
    child = bones.new("Offset end")
    child.head, child.tail, child.parent = (.3, .7, .1), (.3, 1., .1), root
    bpy.ops.object.mode_set(mode='OBJECT')
    rig.rotation_euler = (.3, .2, -.4)
    rig.scale = (1.4, .8, 1.)
    bpy.context.view_layer.update()
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    col = cfg.colliders.add()
    col.shape, col.bone, col.end = 'CAPSULE', 'Mount', 'Offset end'
    col.axis_rotation = Quaternion((0, 0, 1), .33)
    ed = view._editor = view.CapsuleEdit(bpy.context, rig, col)
    initial = ed.snapshot()
    draft = bpy.context.window_manager.xbone_capsule_draft
    center, length = (ed.a + ed.b) * .5, (ed.b - ed.a).length
    angles = Euler(tuple(math.radians(d) for d in (20., 35., -70.)))
    draft.world_rotation = angles
    assert max(abs(x-y) for x, y in zip(draft.world_rotation, angles)) < 1.e-5
    assert ((ed.a + ed.b)*.5 - center).length < 1.e-5 and abs((ed.b-ed.a).length - length) < 1.e-5
    assert (ed.axis - angles.to_quaternion() @ Vector((0, 1, 0))).length < 1.e-5
    # A pure twist changes the numeric rotation and the local gizmo axes with fixed cap centers.
    twist = angles.to_quaternion() @ Quaternion((0, 1, 0), .81)
    a, b = ed.a.copy(), ed.b.copy()
    draft.world_rotation = twist.to_euler()
    assert (ed.a-a).length < 1.e-5 and (ed.b-b).length < 1.e-5
    # Native rotation around the capsule's own Y also retains twist for a later numeric edit.
    area = next(area for area in bpy.context.screen.areas if area.type == 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    bpy.context.window_manager["_xbone_collider_edit"] = True
    with bpy.context.temp_override(area=area, region=region):
        bpy.context.scene.transform_orientation_slots[0].type = 'LOCAL'
        assert bpy.ops.transform.xbone_collider(mode='ROTATION', value=(.4, 0, 0, 0),
                                                constraint_axis=(False, True, False)) == {'FINISHED'}
        assert (ed.a-a).length < 1.e-5 and (ed.b-b).length < 1.e-5
        assert abs(ed.world_rotation().dot(twist @ Quaternion((0, 1, 0), .4))) > .999999
        ed.undo()
    del bpy.context.window_manager["_xbone_collider_edit"]
    edited = ed.snapshot()
    draft.fill_color = (.85, .12, .36, .64)
    color = ed.color
    assert color == tuple(ed.collider.fill_color)
    ed.undo()
    assert ed.snapshot() == edited
    ed.undo()
    ed.undo()
    assert ed.snapshot() == initial
    for _ in range(3):
        ed.undo(redo=True)
    assert bpy.ops.xbone.dynamics_finish_collider() == {'FINISHED'}
    with tempfile.TemporaryDirectory() as temp:
        path = str(Path(temp) / "oriented.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        rig = bpy.context.object
        col = rig.xbone_dynamics.colliders[0]
        assert tuple(col.fill_color) == color
        aa, bb, radius = capsule(rig, col)
        assert (aa-a).length < 1.e-5 and (bb-b).length < 1.e-5 and radius == initial.radius
        ed = view._editor = view.CapsuleEdit(bpy.context, rig, col)
        assert abs(ed.world_rotation().dot(twist)) > .999999
        draft = bpy.context.window_manager.xbone_capsule_draft
        draft.fill_color = (0, 0, 0, 0)
        draft.world_rotation = (0, 0, 0)
        edited_end = ed.b.copy()
        view.finish_editor()  # Losing the selection doesn't discard either completed edit.
        assert tuple(col.fill_color) == (0., 0., 0., 0.)
        assert (capsule(rig, col)[1] - edited_end).length < 1.e-5
    print("PASS: editable world rotation, axial twist, per-capsule fill, undo, auto-save and reload")


def verify_centered_collider_autosave():
    import _xbone_collision_view as view
    from _xbone_collision import capsule
    from mathutils import Quaternion
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add()
    rig = bpy.context.object
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    col = cfg.colliders.add()
    col.bone, col.shape = rig.data.bones[0].name, 'CAPSULE'
    rig.scale, rig.rotation_euler = (2., .5, 1.), (.3, -.4, .7)
    col.offset, col.axis_rotation = (.1, -.2, .3), Quaternion((1, 0, 0), .65)
    col.radius, col.separate_radii, col.end_radius = .03, True, .09
    bpy.context.view_layer.update()
    a, b, *_ = capsule(rig, col)
    center, axis = (a+b)*.5, (b-a).normalized()
    for height in (.8, 0., .15):
        col.height = height
        a, b, *radii = capsule(rig, col)
        assert ((a+b)*.5-center).length < 1e-5 and ((b-a)-axis*height).length < 1e-5
        assert tuple(radii) == (col.radius, col.end_radius)
    assert bpy.ops.xbone.dynamics_edit(action='AUTO_HEIGHT') == {'FINISHED'}
    a, b, *_ = capsule(rig, col)
    assert "cylinder_height" not in col and ((a+b)*.5-center).length < 1e-5

    ed = view._editor = view.CapsuleEdit(bpy.context, rig, col)
    ed.field_drag = True
    for height in (.35, .78):
        ed.set_field('height', height)
        a, b, *_ = capsule(rig, col)
        assert ((a+b)*.5-center).length < 1e-5 and abs((b-a).length-height) < 1e-5
    ed.finish_field()
    assert len(ed.history) == 1
    area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    bpy.context.window_manager["_xbone_collider_edit"] = True
    with bpy.context.temp_override(area=area, region=region):
        delta = Vector((.35, -.14, .18))
        assert bpy.ops.transform.xbone_collider(mode='TRANSLATION', value=(*delta, 0.)) == {'FINISHED'}
        aa, bb, *_ = capsule(rig, col)
        assert max((aa-a-delta).length, (bb-b-delta).length, ((aa+bb)*.5-center-delta).length) < 1e-5
        ed.native_gesture(1)
        ed.move('MOVE', delta, None)
        ed.native_gesture(0)
        assert (ed.a-aa).length < 1e-5 and (capsule(rig, col)[1]-bb).length < 1e-5
    # Save directly from Adjust. No confirm operator runs before saving, even for a numeric drag.
    ed.field_drag = True
    ed.set_field('height', .46)
    center += delta
    with tempfile.TemporaryDirectory() as temp:
        path = str(Path(temp) / "live.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        rig = bpy.context.object
        a, b, ra, rb = capsule(rig, rig.xbone_dynamics.colliders[0])
        assert ((a+b)*.5-center).length < 1e-5 and abs((b-a).length-.46) < 1e-5
        assert abs(ra-.03) < 1e-6 and abs(rb-.09) < 1e-6
    print("PASS: centered height and whole translation, single-gesture cancel and saving directly from Adjust")


def verify_collider_height_handle():
    import _xbone_collision_view as view
    from _xbone_collision import capsule
    from itertools import combinations
    from types import SimpleNamespace
    from unittest.mock import patch
    from mathutils import Matrix
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add()
    rig = bpy.context.object
    col = rig.xbone_dynamics.colliders.add()
    col.shape, col.bone = 'CAPSULE', rig.data.bones[0].name
    col.separate_radii, col.radius, col.end_radius = True, .07, .13
    ed = view._editor = view.CapsuleEdit(bpy.context, rig, col)
    initial = ed.snapshot()
    center = ed.position('WHOLE')
    original_height = (ed.b - ed.a).length
    ctx = SimpleNamespace(region=SimpleNamespace(width=800, height=800), preferences=bpy.context.preferences,
                          window_manager=SimpleNamespace(modal_handler_add=lambda op: None))
    op = view.XBD_OT_drag_collider
    for end_on in (False, True):
        rot = ed.axis.to_track_quat('Z' if end_on else 'Y', 'X')
        ctx.region_data = SimpleNamespace(view_rotation=rot, perspective_matrix=(
            rot.to_matrix().transposed().to_4x4() @ Matrix.Translation(-center)))
        for height in (0., original_height):
            ed.set_height(height)
            _, positions, _ = view.handle_layout(ctx, ed)
            spacing = 2 * view._HANDLE_RADIUS * ctx.preferences.system.ui_scale
            assert min((a-b).length for a,b in combinations(positions.values(), 2)) >= spacing
            assert 'HEIGHT' in positions
        event = SimpleNamespace(type='LEFTMOUSE', value='PRESS', mouse_region_x=0, mouse_region_y=0,
                                ctrl=False, oskey=False, shift=False)
        drag = SimpleNamespace(part='HEIGHT')
        with patch.object(view, 'editor_in_view', return_value=True):
            assert op.invoke(drag, ctx, event) == {'RUNNING_MODAL'}
        event.type, event.value, event.mouse_region_y = 'MOUSEMOVE', 'NOTHING', 40
        op.modal(drag, ctx, event)
        event.shift, event.mouse_region_y = True, 80
        op.modal(drag, ctx, event)
        expected = original_height + 2 * (40 + 4) / 400
        assert abs((ed.b-ed.a).length - expected) < 1e-5 and ed.feedback[0] == 'HEIGHT'
        assert (ed.position('WHOLE') - center).length < 1e-6 and (ed.axis - initial.axis).length < 1e-6
        assert (ed.radius, ed.end_radius) == (initial.radius, initial.end_radius)
        if end_on:
            event.shift, event.mouse_region_y = False, -800
            op.modal(drag, ctx, event)
            assert ed.a == ed.b and (ed.a-center).length < 1e-6
            event.mouse_region_y += 40
            op.modal(drag, ctx, event)
            expected = 2 * 40 / 400
            assert abs((ed.b-ed.a).length - expected) < 1e-5 and (ed.axis-initial.axis).length < 1e-6
            event.type, event.value = 'LEFTMOUSE', 'RELEASE'
            assert op.modal(drag, ctx, event) == {'FINISHED'}
            a, b, *_ = capsule(rig, col)
            assert abs((b-a).length - expected) < 1e-5 and len(ed.history) == 1
            ed.undo()
            assert abs(ed.collider.height - original_height) < 1e-5
        else:
            op.cancel(drag, ctx)
            assert not ed.history and abs(col.height - original_height) < 1e-5
    ed.sphere, ed.separate = True, False
    assert 'HEIGHT' not in view.handle_layout(ctx, ed)[1]
    view.finish_editor()
    print("PASS: capsule height handle, end-on and collapsed layout, precision, cancel, writeback and undo")


def verify_collider_rebind_and_duplicate():
    from _xbone_collision import capsule
    from _xbone_collision_view import CapsuleEdit
    from mathutils import Quaternion
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    bones.active.name = "Original"
    mount = bones.new("New mount")
    mount.head, mount.tail, mount.roll = (1, 0, 0), (1, 0, 2), .7
    bpy.ops.object.mode_set(mode='POSE')
    rig.location, rig.scale, rig.rotation_euler = (.5, 2., -.3), (1.4, .8, 2.), (.2, .3, -.4)
    rig.pose.bones["New mount"].rotation_quaternion = Quaternion((1, 0, 0), .3)
    bpy.context.view_layer.update()
    cfg = rig.xbone_dynamics
    cfg.enabled = True
    col = cfg.colliders.add()
    col.shape, col.bone, col.offset = 'CAPSULE', "Original", (.1, -.15, .25)
    col.axis_rotation = Quaternion((.3, .5, -.2), 1.3)
    col.radius, col.separate_radii, col.end_radius = .09, True, .14
    col.fill_color, col.use_globally = (.5, .1, .3, .4), False
    col.collider_id = "original"
    group = dynamics.new_group(cfg)
    chain = cfg.chains.add()
    for owner in (group, chain):
        owner.collider_links.add().name = col.collider_id

    def assert_pose(col, pose, rotation):
        a, b, *radii = capsule(rig, col)
        assert max((a-pose[0]).length, (b-pose[1]).length) < 2e-5
        assert tuple(radii) == tuple(pose[2:])
        if col.shape == 'CAPSULE':
            assert abs(CapsuleEdit(bpy.context, rig, col).world_rotation().dot(rotation)) > .999999

    pose = capsule(rig, col)
    rotation = CapsuleEdit(bpy.context, rig, col).world_rotation()
    assert bpy.ops.xbone.dynamics_edit(action='DUPLICATE_COLLIDER') == {'FINISHED'}
    col, duplicate = cfg.colliders
    assert cfg.collider_index == 1 and duplicate.collider_id != col.collider_id
    assert not duplicate.use_globally and tuple(duplicate.fill_color) == tuple(col.fill_color)
    assert 'cylinder_height' not in duplicate
    assert all(duplicate.collider_id in owner.collider_links for owner in (group, chain))
    assert_pose(duplicate, pose, rotation)
    duplicate.bone = "New mount"
    assert_pose(duplicate, pose, rotation)
    assert "cylinder_height" in duplicate and col.bone == "Original" and "cylinder_height" not in col
    rig.pose.bones["New mount"].location.y += .2
    bpy.context.view_layer.update()
    assert (capsule(rig, duplicate)[0] - pose[0]).length > .01
    assert_pose(col, pose, rotation)

    bpy.ops.object.mode_set(mode='EDIT')
    duplicate.end = "Original"
    duplicate.height = 0.
    assert bpy.ops.xbone.dynamics_edit(action='DUPLICATE_COLLIDER') == {'FINISHED'}
    copy = cfg.colliders[cfg.collider_index]
    assert copy.end == "Original" and copy.height == 0. and "cylinder_height" in copy
    assert bpy.ops.xbone.dynamics_edit(action='REMOVE_COLLIDER', index=cfg.collider_index) == {'FINISHED'}
    duplicate = cfg.colliders[1]
    pose = capsule(rig, duplicate)
    rotation = CapsuleEdit(bpy.context, rig, duplicate).world_rotation()
    duplicate.bone = ""
    duplicate.bone = "Original"
    assert_pose(duplicate, pose, rotation)
    assert duplicate.height == 0.
    duplicate.shape = 'SPHERE'
    pose = capsule(rig, duplicate)
    duplicate.bone = "New mount"
    assert_pose(duplicate, pose, None)
    bpy.ops.object.mode_set(mode='OBJECT')
    bpy.context.view_layer.update()
    pose = capsule(rig, duplicate)
    rig.data.bones["New mount"].name = "Renamed mount"
    assert duplicate.bone == "Renamed mount"
    assert_pose(duplicate, pose, None)
    print("PASS: duplicate collider membership, independent editing and world-space rebinding in pose/edit modes")


def verify_scoped_colliders():
    import numpy as np
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    mount = bones.active
    mount.name, mount.head, mount.tail = "Mount", (0, 0, 0), (0, 1, 0)
    for side in ("L", "R", "Spare"):
        parent = mount
        for i in range(3):
            joint = bones.new(f"Link{i}.{side}")
            joint.head, joint.tail, joint.parent = (i*.4, 0, 0), (i*.4+.1, 0, 0), parent
            parent = joint
    bpy.ops.object.mode_set(mode='OBJECT')
    rig.data.bones.active = rig.data.bones["Mount"]
    cfg = rig.xbone_dynamics
    cfg.enabled, cfg.use_scene_collision, cfg.gravity = True, False, 0
    for side in ("L", "R", "Spare"):
        c = cfg.chains.add()
        c.root, c.tip = f"Link0.{side}", f"Link2.{side}"
    legacy = cfg.colliders.add()
    legacy.bone, legacy.radius, legacy.offset = "Mount", .07, (0, 0, 5)
    assert dynamics.collider_routes(cfg) == [(0,), (0,), (0,)]
    group = dynamics.new_group(cfg)
    for i in (0, 1):
        dynamics.assign_chain_group(cfg.chains[i], group)
    edit = bpy.ops.xbone.dynamics_edit
    assert cfg.filter_colliders_by_selection
    assert edit(action='COLLIDER') == {'FINISHED'}
    sphere = cfg.colliders[1]
    sphere.shape, sphere.radius, sphere.offset = 'SPHERE', .17, (.32, .04, 0)
    assert not sphere.use_globally and dynamics.collider_routes(cfg) == [(0, 1), (0, 1), (0,)]
    cfg.chain_index = 1
    assert edit(action='COLLIDER') == {'FINISHED'}
    capsule = cfg.colliders[2]
    capsule.bone, capsule.end, capsule.radius, capsule.offset = "Mount", "", .09, (0, 0, 3)
    assert dynamics.collider_routes(cfg) == [(0, 1), (0, 1, 2), (0,)]
    # The filter preserves catalog indices even when the visible rows are non-contiguous.
    from types import SimpleNamespace
    ui = SimpleNamespace(filter_name="", bitflag_filter_item=1, bitflag_item_never_show=2,
                         use_filter_invert=False, use_filter_sort_alpha=False)
    def listed():
        flags, _ = dynamics.XBD_UL_colliders.filter_items(ui, bpy.context, cfg, 'colliders')
        return tuple(i for i in range(len(cfg.colliders)) if not flags or flags[i] == 1)

    from unittest.mock import patch
    from _xbone_collision_view import draw_overlay
    area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
    cfg.show_bone_colliders = False

    def check_overlay():
        by_kind = {'wire': [], 'fill': [], 'active': []}
        with bpy.context.temp_override(area=area), patch("gpu.state"), patch("_xbone_collision_view._draw_capsules") as draw:
            draw_overlay()
        for call in draw.call_args_list:
            shapes, color = call.args
            radii = [shape[2] for shape in shapes]
            by_kind['fill' if call.kwargs.get('filled') else 'wire'].extend(radii)
            if not call.kwargs.get('filled') and color == (1., .8, .17, .95):
                by_kind['active'].extend(radii)
        indices = listed()
        np.testing.assert_allclose(sorted(by_kind['wire']), sorted(cfg.colliders[i].radius for i in indices))
        np.testing.assert_allclose(sorted(by_kind['fill']), sorted(cfg.colliders[i].radius for i in indices
                                   if cfg.colliders[i].shape == 'CAPSULE' and cfg.colliders[i].fill_color[3] > 0))
        np.testing.assert_allclose(by_kind['active'], [cfg.colliders[cfg.collider_index].radius]
                                   if cfg.collider_index in indices else [])

    assert listed() == (0, 1, 2)
    check_overlay()
    cfg.chain_index = 0
    assert listed() == (0, 1) and cfg.collider_index == 0
    assert edit(action='REMOVE_COLLIDER', index=2) == {'CANCELLED'}
    cfg.chain_index = 1
    cfg.collider_index = 2
    assert edit(action='DUPLICATE_COLLIDER') == {'FINISHED'}
    assert listed() == (0, 1, 2, 3) and cfg.collider_index == 3
    assert edit(action='REMOVE_COLLIDER', index=3) == {'FINISHED'}
    assert listed() == (0, 1, 2) and cfg.collider_index == 2
    cfg.chain_index = 2
    assert listed() == (0,) and cfg.collider_index == 0  # Ungrouped chain inherits the global set.
    cfg.group_index = 0
    assert listed() == (0, 1) and cfg.collider_index == 0
    check_overlay()
    cfg.colliders.move(2, 0)
    assert listed() == (1, 2)
    check_overlay()
    cfg.colliders.move(0, 2)
    cfg.chains[1].collider_links.add().name = "stale-id"
    assert listed() == (0, 1)
    cfg.chains[1].collider_links.remove(len(cfg.chains[1].collider_links) - 1)
    cfg.colliders[2].use_globally = True
    assert listed() == (0, 1, 2)
    assert edit(action='TOGGLE_COLLIDER', index=2) == {'FINISHED'}
    assert dynamics.collider_routes(cfg) == [(0, 1), (0, 1), (0, 2)]
    cfg.chain_index = 1
    assert edit(action='TOGGLE_COLLIDER', index=2) == {'FINISHED'}  # Independent local exclusion.
    cfg.group_index = 0
    assert edit(action='TOGGLE_COLLIDER', index=2) == {'FINISHED'}
    assert dynamics.collider_routes(cfg) == [(0, 1, 2), (0, 1), (0, 2)]
    cfg.chain_index = 1
    assert edit(action='TOGGLE_COLLIDER', index=2) == {'FINISHED'}
    cfg.group_index = 0
    cfg.colliders[2].use_globally = False
    assert listed() == (0, 1)
    assert edit(action='TOGGLE_COLLIDER', index=0) == {'FINISHED'}
    assert listed() == (0, 1)  # Excluded rows remain editable in the same list.
    cfg.chain_index = 1
    assert edit(action='TOGGLE_COLLIDER', index=1) == {'FINISHED'}
    cfg.chain_index = 2
    cfg.filter_colliders_by_selection = False
    assert listed() == (0, 1, 2) and dynamics.collider_routes(cfg) == [(1,), (2,), (0,)]
    check_overlay()
    cfg.filter_colliders_by_selection = True
    assert listed() == (0,)
    cfg.chain_index = 1
    # Catalog add/remove above may have relocated the original RNA wrappers.
    sphere, capsule = cfg.colliders[1], cfg.colliders[2]
    assert edit(action='TOGGLE_COLLIDER', index=2) == {'FINISHED'}
    assert dynamics.collider_routes(cfg)[1] == ()
    assert edit(action='TOGGLE_COLLIDER', index=2) == {'FINISHED'}
    # Inspect the actual solver input in a batch, including moving-contact history and native packs.
    preview = dynamics.Preview(rig, bpy.context.scene, bpy.context.view_layer)
    solve = preview._solve_stage
    seen = []
    def capture(inputs, *args):
        for i, sample in inputs.items():
            assert len(sample.colliders) == 1
            assert abs(sample.colliders[0][2] - (.17, .09, .07)[i]) < 1e-6
            if sample.packed is not None:
                np.testing.assert_allclose(sample.packed, dynamics.native.pack_capsules(sample.colliders))
            if sample.prior is not None:
                assert len(sample.prior) == 1 and abs(sample.prior[0][2] - (.17, .09, .07)[i]) < 1e-6
                if sample.packed is not None:
                    np.testing.assert_allclose(sample.prior_packed, dynamics.native.pack_capsules(sample.prior))
                seen.append(i)
        return solve(inputs, *args)
    preview._solve_stage = capture
    preview.install()
    try:
        preview.tick(1)
        sphere.offset.y += .01
        preview.tick(2)
        assert seen == [0]
        assert (preview.chains[0].positions[1] - preview.chains[1].positions[1]).length > .01
    finally:
        preview.close()
    # Mirroring copies local choices. Detaching releases the former group's exclusions.
    cfg.chain_index = 1
    assert bpy.ops.xbone.dynamics_mirror_chain() == {'FINISHED'}
    assert dynamics.collider_routes(cfg) == [(2,), (2,), (0,)]
    dynamics.detach_chain(cfg.chains[0])
    assert dynamics.collider_routes(cfg)[0] == (0, 2)
    with tempfile.TemporaryDirectory() as temp:
        path = str(Path(temp) / "collider-sets.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        cfg = bpy.context.object.xbone_dynamics
        assert dynamics.collider_routes(cfg) == [(0, 2), (2,), (0,)]
        cfg.group_index = 0
        assert edit(action='REMOVE_COLLIDER', index=1) == {'FINISHED'}
        assert not cfg.chains[0].excluded_colliders and not cfg.groups[0].collider_links
        assert dynamics.collider_routes(cfg) == [(0, 1), (1,), (0,)]
    print("PASS: group and chain collider isolation, motion samples, inheritance, mirror, deletion and reload")


def verify_legacy_collider_sets():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add()
    cfg = bpy.context.object.xbone_dynamics
    group = dynamics.new_group(cfg)
    group.use_custom_colliders = True
    cfg.colliders.add()  # Early files have global colliders without IDs.
    for key in ("group-only", "chain-only"):
        col = cfg.colliders.add()
        col.collider_id, col.use_globally = key, False
    group.collider_links.add().name = "group-only"
    for _ in range(3):
        cfg.chains.add().group_id = group.name
    cfg.chains[1].use_custom_colliders = True  # Explicitly empty.
    cfg.colliders.add().collider_id = "shared"
    cfg.chains[2].use_custom_colliders = True
    for key in ("shared", "chain-only"):
        cfg.chains[2].collider_links.add().name = key
    with tempfile.TemporaryDirectory() as temp:
        path = str(Path(temp) / "legacy-colliders.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        cfg = bpy.context.object.xbone_dynamics
        expected = [(1,), (), (2, 3)]
        assert dynamics.collider_routes(cfg) == expected
        assert cfg.colliders[0].collider_id
        assert all(not owner.is_property_set("use_custom_colliders") for owner in (*cfg.groups, *cfg.chains))
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        cfg = bpy.context.object.xbone_dynamics
        assert dynamics.collider_routes(cfg) == expected
        cfg.group_index = 0
        assert bpy.ops.xbone.dynamics_edit(action='TOGGLE_COLLIDER', index=0) == {'FINISHED'}
        assert dynamics.collider_routes(cfg) == [(0, 1), (0,), (0, 2, 3)]
    print("PASS: legacy collider sets preserve empty, inherited and explicit chain memberships across reloads")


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


def verify_private_solver_inputs():
    import numpy as np
    from _xbone_interactive_solver import InteractiveDynamics

    rig, hair = make_demo()
    scene, layer = bpy.context.scene, bpy.context.view_layer
    rig.xbone_dynamics.use_scene_collision = True
    anchor = bpy.data.objects.new("Animated attachment", None)
    scene.collection.objects.link(anchor)
    channel = anchor.driver_add('location', 0).driver
    channel.type = 'SCRIPTED'
    var = channel.variables.new()
    var.name = "scene_frame"
    target = var.targets[0]
    target.id_type, target.id, target.data_path = 'SCENE', scene, 'frame_current'
    channel.expression = "scene_frame * 0.01"
    rig.constraints.new('COPY_LOCATION').target = anchor
    floor = mesh_object("Moving collision surface", [(-2, -2, 0), (2, -2, 0), (2, 2, 0), (-2, 2, 0)],
                        [(0, 1, 2, 3)], (.3, .3, .3))
    floor.modifiers.new("Collision", 'COLLISION')
    for frame, z in ((1, .5), (8, .7)):
        floor.location.z = z
        floor.keyframe_insert(data_path="location", frame=frame)
    scene.frame_set(1)

    def sample(graph, resolve=lambda obj: obj):
        evaluated = resolve(rig).evaluated_get(graph)
        return np.concatenate((np.asarray(evaluated.pose.bones["Hair.02"].matrix).ravel(),
                               np.asarray(evaluated.matrix_world).ravel(),
                               np.asarray(resolve(floor).evaluated_get(graph).matrix_world.translation),
                               np.asarray(resolve(hair).evaluated_get(graph).matrix_world.translation)))

    reference = dynamics.TimelinePreview(rig, scene, layer)
    expected = []
    reference.install()
    try:
        for frame in range(1, 9):
            reference.seek(frame)
            expected.append(sample(layer.depsgraph))
    finally:
        reference.close()
    before = set(bpy.data.objects), set(bpy.data.scenes)
    solver = InteractiveDynamics(rig, scene, layer, transform_objects=(hair,))
    try:
        assert solver.layer.objects.get(hair.name) is None
        assert solver.layer.objects.get(solver.object_for(floor).name) == solver.object_for(floor)
        for frame in range(1, 9):
            solver.sample(frame, elapsed=1 / solver.fps, live_pose=False)
            np.testing.assert_allclose(sample(solver.graph, solver.object_for), expected[frame - 1], atol=2e-5)
        assert solver.object_for(floor).session_uid in solver.preview.scene_contacts.meshes
        solver.sample(1, live_pose=False)
        solver.sample(1.5, elapsed=.5 / solver.fps, live_pose=False)
        assert solver.scene.frame_current == 1 and solver.scene.frame_subframe == .5
        solver.sample(7, live_pose=False)
        assert solver.frame == 7 and np.isfinite(sample(solver.graph, solver.object_for)).all()
    finally:
        solver.close()
    assert (set(bpy.data.objects), set(bpy.data.scenes)) == before and scene.frame_current == 8
    print("PASS: isolated rig solving preserves animated driver inputs, moving mesh collision and target transforms")


def verify_direct_pose_palette():
    import numpy as np
    from _xbone_interactive_solver import InteractiveDynamics
    from _xbone_preview_skin import RealtimePoseReader

    rig, hair = make_demo()
    scene, layer = bpy.context.scene, bpy.context.view_layer
    mount = rig.pose.bones["Head"]
    saved = mount.matrix_basis.copy()
    joints = [group.name for group in hair.vertex_groups if group.name in rig.pose.bones]

    def collect(direct):
        solver = InteractiveDynamics(rig, scene, layer, transform_objects=(hair,))
        try:
            reader = RealtimePoseReader(solver.rig, scene, joints, [hair.name])
            reader.objects = [solver.object_for(hair)]
            if direct:
                solver.prepare_pose_reader(reader)
            rows = []
            for i in range(18):
                if i in (3, 9):
                    mount.location.y += .02
                    layer.update()
                solver.sample(scene.frame_current, 1 / 120, live_pose=True)
                rows.append(solver.read_pose(reader).copy())
            if direct:
                assert solver.direct_active
            return np.asarray(rows)
        finally:
            solver.close()
            mount.matrix_basis = saved
            layer.update()

    reference = collect(False)
    np.testing.assert_allclose(collect(True), reference, atol=8e-5)
    assert np.max(np.abs(reference[-1] - reference[-2])) > 1e-6
    print("PASS: high-rate FK publication matches the evaluated skin palette during manual edits and settling")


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


def verify_directional_root_swing():
    import _xbone_presets as presets
    from mathutils import Matrix

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.object.xbone_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    root = bones.active
    root.name, root.head, root.tail, root.roll = "Root", (0, 0, 0), (0, .2, 0), math.pi / 2
    rig.data.xbone_primary_axis = 'Y'  # The fixture explicitly uses Blender-style head-to-tail alignment.
    tip = bones.new("Tip")
    tip.head, tip.tail, tip.parent = root.tail, (0, .3, 0), root
    bpy.ops.object.mode_set(mode='OBJECT')
    cfg = rig.xbone_dynamics
    cfg.enabled, cfg.use_scene_collision = True, False
    group = dynamics.new_group(cfg)
    chain = cfg.chains.add()
    chain.root, chain.tip, chain.group_id = "Root", "Tip", group.name
    group.root_angle, group.stiffness = .3, 0.
    group.tip_angle = .6
    legacy = presets.capture(group)
    group.root_swing_mode = 'DIRECTIONAL'
    assert tuple(group.root_swing_angles) == (group.root_angle,) * 4
    angles = tuple(map(math.radians, (40, 0, 8, 15)))
    group.root_swing_angles = angles
    stored = tuple(group.root_swing_angles)
    for depth in (0., .5, 1.):
        expected = tuple(a + (group.tip_angle - a) * depth for a in stored)
        result = dynamics.inherited_values(chain, [depth])[depth][3]
        assert all(abs(a-b) < 1e-6 for a, b in zip((result,)*4 if isinstance(result, float) else result, expected))
    saved = presets.capture(chain)
    presets.apply(group, legacy)
    assert group.root_swing_mode == 'UNIFORM' and not group.is_property_set("root_swing_angles")
    presets.apply(group, saved)
    group.root_swing_mode = 'UNIFORM'
    assert group.root_angle == legacy['values']['root_angle']
    group.root_swing_mode = 'DIRECTIONAL'
    assert tuple(group.root_swing_angles) == stored
    cfg.chain_index = 0
    toggle = bpy.ops.xbone.dynamics_chain_override
    assert toggle(parameter='root_angle') == {'FINISHED'}
    assert tuple(chain.root_swing_angles) == stored and chain.root_swing_mode == 'DIRECTIONAL'
    chain.root_swing_mode = 'UNIFORM'
    assert dynamics.inherited_values(chain, [0.])[0.][3] == chain.root_angle
    assert toggle(parameter='root_angle') == {'FINISHED'}
    with tempfile.TemporaryDirectory() as temp:
        path = str(Path(temp) / "directional-swing.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        rig = bpy.context.object
        chain = rig.xbone_dynamics.chains[0]
        assert dynamics.inherited_values(chain, [0.])[0.][3] == stored

    axis = Vector((0, 1, 0))
    basis = Matrix.Identity(3)
    for primary, lateral in (('X', (1, 2)), ('Y', (0, 2)), ('Z', (0, 1))):
        a, b = (basis.col[i] for i in lateral)
        aim = basis.col["XYZ".index(primary)]
        for outgoing in (aim, -aim):
            cone = dynamics.DirectionalSwing.from_bone(outgoing, basis, angles, primary)
            for direction, limit in zip((a, -a, b, -b), angles):
                projected = cone.project(direction, outgoing)
                assert (projected - (outgoing * math.cos(limit) + direction * math.sin(limit))).length < 1e-5
    cone = dynamics.DirectionalSwing.from_bone(axis, basis, angles, 'Y')
    projected = cone.project((-cone.u + cone.v).normalized(), axis)
    assert abs(projected.x) < 1e-6 and abs(axis.angle(projected) - angles[2]) < 1e-5

    # Roll maps local +X to world down. Reverse the roll to hit the locked -X instead.
    scene, layer = bpy.context.scene, bpy.context.view_layer
    scene.frame_start, scene.frame_end = 1, 20
    for roll, limit in ((math.pi / 2, angles[0]), (-math.pi / 2, angles[1])):
        bpy.ops.object.mode_set(mode='EDIT')
        rig.data.edit_bones["Root"].roll = roll
        bpy.ops.object.mode_set(mode='OBJECT')
        scene.frame_set(1)
        assert bpy.ops.xbone.dynamics_timeline_preview() == {'FINISHED'}
        scene.frame_set(20)
        end = rig.evaluated_get(layer.depsgraph).pose.bones["Tip"].head.copy()
        assert abs(math.atan2(-end.z, end.y) - limit) < 1e-4, (end[:], limit)
        assert bpy.ops.xbone.dynamics_timeline_bake() == {'FINISHED'}
        baked = rig.evaluated_get(layer.depsgraph).pose.bones["Tip"].head
        assert (baked - end).length < 1e-5
        assert bpy.ops.xbone.dynamics_clear_bake() == {'FINISHED'}
    print("PASS: independent signed root swing, bone roll, group taper, mode switching, presets and bake")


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


def verify_parameter_presets():
    import json
    from types import SimpleNamespace
    from unittest.mock import patch
    import _xbone_presets as presets

    rig, _ = make_demo()
    cfg = rig.xbone_dynamics
    chain = cfg.chains[0]
    radius = chain.radius
    chain.use_custom_gravity = False
    assert bpy.ops.xbone.dynamics_chain_preset(preset='RUN_CHEST') == {'FINISHED'}
    assert chain.stiffness == 165 and chain.damping == 20 and abs(chain.tip_angle-math.radians(13)) < 1e-6
    assert chain.radius == radius and not chain.use_custom_gravity
    group = dynamics.new_group(cfg)
    dynamics.assign_chain_group(chain, group)
    cfg.group_index = 0
    assert bpy.ops.xbone.dynamics_chain_preset(preset='RUN_CLOTHING', for_group=True) == {'FINISHED'}
    assert group.stiffness == 150 and group.damping == 16
    assert bpy.ops.xbone.dynamics_depth_curve(action='ENABLE', for_group=True) == {'FINISHED'}
    mapping = group.depth_curves.nodes[group.curve_parameter].mapping
    mapping.curves[0].points.new(.4, .65)
    mapping.update()
    group.lateral_mode = 'LOOP'
    cfg.chain_index = 0
    snapshot = presets.capture(chain)
    assert snapshot['values']['stiffness'] == 150
    # Exercise the clipboard operators without disturbing the user's system clipboard.
    context = SimpleNamespace(object=rig, window_manager=SimpleNamespace(clipboard=""))
    operator = SimpleNamespace(operation='COPY', report=lambda *_: None)
    assert dynamics.XBD_OT_parameters.execute(operator, context) == {'FINISHED'}
    assert json.loads(context.window_manager.clipboard) == snapshot
    group.stiffness = 40
    operator.operation = 'PASTE'
    assert dynamics.XBD_OT_parameters.execute(operator, context) == {'FINISHED'}
    assert chain.stiffness == 150 and group.stiffness == 40
    with tempfile.TemporaryDirectory() as tmp, patch.object(presets, "directory", return_value=Path(tmp)):
        assert bpy.ops.xbone.dynamics_parameters(operation='SAVE', name="跑步备用") == {'FINISHED'}
        [(label, identifier)] = presets.library()
        assert label == "跑步备用" and presets.load(identifier)["values"] == snapshot["values"]
        group.stiffness = 50
        assert bpy.ops.xbone.dynamics_parameters(operation='LOAD', preset_id=identifier) == {'FINISHED'}
        assert chain.stiffness == 150 and group.stiffness == 50
        assert chain.depth_curves != group.depth_curves and presets.capture(chain) == snapshot
        damaged = json.loads(json.dumps(snapshot))
        damaged['values']['damping'] = -1
        try:
            presets.apply(chain, damaged)
            raise AssertionError("Invalid preset was accepted")
        except ValueError:
            pass
        assert presets.capture(chain) == snapshot
    print("PASS: running presets, inherited parameters, curve snapshot and reusable custom preset")


def verify_chain_toggles_and_focus():
    rig, _ = make_demo()
    cfg = rig.xbone_dynamics
    cfg.chains[0].tip = "Hair.04"
    child = cfg.chains.add()
    child.root, child.tip = "Hair.04", "Hair.05"
    group = dynamics.new_group(cfg)
    for chain in cfg.chains:
        dynamics.assign_chain_group(chain, group)
    group.expanded = False
    bone = rig.data.bones["Hair.04"]
    rig.data.bones.active = bone
    rig.pose.bones[bone.name].select = True
    assert bpy.ops.xbone.find_bone_chain() == {'FINISHED'}
    assert cfg.chain_index == 1 and group.expanded and cfg.active_item_type == 'CHAIN'
    for i, name in ((0, "Hair.02"), (1, "Hair.05")):
        rig.data.bones.active = rig.data.bones[name]
        rig.pose.bones[name].select = True
        assert bpy.ops.xbone.find_bone_chain() == {'FINISHED'} and cfg.chain_index == i
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    try:
        cfg.chains[0].enabled = False
        assert set(dynamics._session.moving) == {"Hair.04"}
        assert not rig.pose.bones["Hair.00"].constraints
        group.enabled = False
        assert child.enabled and not dynamics._session.moving
        dynamics._session.tick(1)
        group.enabled = True
        assert not cfg.chains[0].enabled and set(dynamics._session.moving) == {"Hair.04"}
    finally:
        bpy.ops.xbone.dynamics_stop()
    scene = bpy.context.scene
    scene.frame_end = 4
    assert bpy.ops.xbone.dynamics_timeline_bake() == {'FINISHED'}
    con, = rig.pose.bones["Hair.04"].constraints
    group.enabled = False
    assert con.mute and not bpy.ops.xbone.dynamics_timeline_bake.poll()
    group.enabled = True
    assert not con.mute and not rig.pose.bones["Hair.00"].constraints
    assert bpy.ops.xbone.dynamics_timeline_preview() == {'FINISHED'}
    try:
        group.enabled = False
        scene.frame_set(3)
        assert not dynamics._session.moving
        group.enabled = True
        assert dynamics._session.last_frame == 3 and set(dynamics._session.moving) == {"Hair.04"}
    finally:
        bpy.ops.xbone.dynamics_stop()
    print("PASS: per-row simulation toggles, live and baked bindings, nested root and tip focus")


def verify_mesh_proxies():
    """Live meshes borrow their pose-independent modifier prefix without changing the result."""
    import numpy as np
    import _xbone_mesh_proxy as mesh_proxy
    rig, hair = make_demo()
    layer = bpy.context.view_layer
    # A referenced object acts in the mesh's space: the rig moves below, so unparent.
    world = hair.matrix_world.copy()
    hair.parent = None
    hair.matrix_world = world
    subsurf = hair.modifiers.new("Subdivision", 'SUBSURF')
    subsurf.levels = 2
    hair.modifiers.move(len(hair.modifiers) - 1, 0)
    normal_target = bpy.data.objects.new("Normal Target", None)
    bpy.context.collection.objects.link(normal_target)
    normal_target.keyframe_insert("location", frame=1)
    normal_target.location.z = 1
    normal_target.keyframe_insert("location", frame=10)
    normals = hair.modifiers.new("Normals", 'NORMAL_EDIT')
    normals.target = normal_target
    hair.modifiers.move(len(hair.modifiers) - 1, 1)
    head = bpy.data.objects[data_("Head")]
    mirror = head.modifiers.new("Mirror", 'MIRROR')
    mirror.mirror_object = rig  # Follows the pose: must stay live.
    head.modifiers.move(len(head.modifiers) - 1, 0)
    body = bpy.data.objects[data_("Upper Body")]
    body.modifiers.new("Subdivision", 'SUBSURF')
    body.modifiers.move(len(body.modifiers) - 1, 0)
    hair_mesh, head_mesh = hair.data, head.data
    names = rig.name, hair.name, hair_mesh.name

    def run(enabled):
        rig.xbone_dynamics.use_mesh_proxies = enabled
        layer.objects.active = rig
        assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
        for i in range(12):
            rig.location.x = .02 * i
            dynamics._session.tick(1)
            layer.update()
        mesh = hair.evaluated_get(layer.depsgraph).data
        co = np.empty(3 * len(mesh.vertices), np.float32)
        mesh.vertices.foreach_get("co", co)
        nr = np.empty(3 * len(mesh.loops), np.float32)
        mesh.corner_normals.foreach_get("vector", nr)
        return co, nr

    reference = run(False)
    assert bpy.ops.xbone.dynamics_stop() == {'FINISHED'}
    rig.location.x = 0
    proxied = run(True)
    preview = dynamics._session
    assert set(preview.mesh_proxies.objects) == {hair, body} and preview.mesh_proxies.time_dependent
    assert hair.data != hair_mesh and hair.data[mesh_proxy.SOURCE_TAG] == hair_mesh
    assert not subsurf.show_viewport and not normals.show_viewport and head.data == head_mesh
    assert np.abs(reference[0] - proxied[0]).max() == 0 and np.abs(reference[1] - proxied[1]).max() < 1e-6
    # A keyframed modifier input refreshes the proxy with the frame.
    bpy.context.scene.frame_set(10)
    assert hair.data[mesh_proxy.SOURCE_TAG] == hair_mesh
    assert sum(m.get(mesh_proxy.SOURCE_TAG) is not None for m in bpy.data.meshes) == 2
    bpy.context.scene.frame_set(1)
    # Undo snapshots taken while live are cleaned, and the restarted preview proxies again.
    bpy.ops.ed.undo_push(message="Live proxy step")
    rig.location.x = 0
    bpy.ops.ed.undo_push(message="Move rig")
    assert bpy.ops.ed.undo() == {'FINISHED'}
    rig, hair = bpy.data.objects[names[0]], bpy.data.objects[names[1]]
    layer = bpy.context.view_layer
    assert dynamics._session and hair in dynamics._session.mesh_proxies.objects
    assert sum(m.get(mesh_proxy.SOURCE_TAG) is not None for m in bpy.data.meshes) == 2
    # Selected meshes stay proxied while the rig is active.
    hair.select_set(True)
    dynamics.advance_timer()
    assert hair in dynamics._session.mesh_proxies.objects
    # Picking the mesh hands back its authored data before it can be edited.
    layer.objects.active = hair
    dynamics.advance_timer()
    assert hair.data.name == names[2] and hair.modifiers["Subdivision"].show_viewport
    assert dynamics._session.mesh_proxies.objects == [bpy.data.objects[data_("Upper Body")]]
    layer.objects.active = rig
    assert bpy.ops.xbone.dynamics_stop() == {'FINISHED'}
    assert all(m.show_viewport for m in hair.modifiers)
    assert not any(m.get(mesh_proxy.SOURCE_TAG) is not None for m in bpy.data.meshes)
    print("PASS: live mesh proxies match the full stack, keep pose-dependent stacks, refresh, undo and release")


def verify_timeline_bake():
    import numpy as np
    rig, _ = make_demo()
    scene, layer = bpy.context.scene, bpy.context.view_layer
    scene.render.fps, scene.render.fps_base = 30, 1.001
    scene.use_preview_range = True
    scene.frame_preview_start, scene.frame_preview_end = 3, 11
    rig.location.x = 0.
    rig.keyframe_insert(data_path="location", frame=3)
    rig.location.x = .15
    rig.keyframe_insert(data_path="location", frame=11)
    original = rig.animation_data.action
    rig.xbone_dynamics.chains[0].use_axial_elasticity = True
    rig.scale = (1.2, .9, 1.)
    name = "Hair.01"

    def pose():
        return np.array(rig.evaluated_get(layer.depsgraph).pose.bones[name].matrix)

    scene.frame_set(2)
    outside = pose()
    scene.frame_set(3)
    assert bpy.ops.xbone.dynamics_timeline_preview() == {'FINISHED'}
    samples = {}
    for f in range(3, 12):
        scene.frame_set(f)
        samples[f] = pose()
    for f in (7, 4, 10, 3, 11):
        scene.frame_set(f)
        np.testing.assert_allclose(pose(), samples[f], atol=2e-5)
    assert not bpy.app.timers.is_registered(dynamics.advance_timer)
    assert bpy.ops.xbone.dynamics_timeline_bake() == {'FINISHED'}
    assert dynamics._session is None and rig.animation_data.action == original and scene.frame_current == 11
    target = rig.xbone_dynamics.baked_target
    action = target.animation_data.action
    assert tuple(action.frame_range) == (3., 11.) and action.use_fake_user
    assert not any(o.get(dynamics.TARGET_TAG) for o in bpy.data.objects)
    for f, expected in samples.items():
        scene.frame_set(f)
        np.testing.assert_allclose(pose(), expected, atol=2e-5)
    scene.frame_set(2)
    np.testing.assert_allclose(pose(), outside, atol=2e-5)
    assert bpy.ops.xbone.dynamics_timeline_bake() == {'FINISHED'}
    assert rig.xbone_dynamics.baked_target.animation_data.action != action
    assert bpy.ops.xbone.dynamics_clear_bake() == {'FINISHED'}
    assert rig.xbone_dynamics.baked_target is None and rig.animation_data.action == original
    assert not rig.animation_data.drivers and not any(b.constraints for b in rig.pose.bones)
    print("PASS: timeline preview, seeks, fractional FPS, constrained bake playback, range and unbind")


def make_pose_preview_demo(*, reset=True):
    rig, hair = make_demo(reset=reset)
    bpy.ops.object.mode_set(mode='EDIT')
    head = rig.data.edit_bones["Head"]
    ctrl = rig.data.edit_bones.new("Head.Control")
    ctrl.head, ctrl.tail = head.head, head.tail
    ctrl.use_deform = False
    bpy.ops.object.mode_set(mode='POSE')
    controller = rig.pose.bones["Head.Control"]
    mesh = bpy.data.meshes.new("Control shape")
    mesh.from_pydata([(0, 0, 0), (.3, 0, 0), (0, .3, 0)], [(0, 1), (1, 2), (2, 0)], [])
    controller.custom_shape = bpy.data.objects.new("Head handle", mesh)
    con = rig.pose.bones["Head"].constraints.new('COPY_LOCATION')
    con.target, con.subtarget = rig, controller.name
    con.owner_space = con.target_space = 'POSE'
    # Model an animated controller being posed between two keys, without auto-keying.
    controller.keyframe_insert(data_path="location", index=0, frame=1)
    controller.location.x = .2
    controller.keyframe_insert(data_path="location", index=0, frame=11)
    scene = bpy.context.scene
    scene.frame_end = 11
    scene.frame_set(4)
    bpy.ops.pose.select_all(action='DESELECT')
    rig.data.bones.active = controller.bone
    controller.select = True
    return rig, hair, controller


def verify_copy_posing():
    """Realtime previews pose the solver's copy and hand finished gestures to the editor rig."""
    import numpy as np
    import _xbone_interactive_preview as preview
    from unittest.mock import patch

    rig, hair, control = make_pose_preview_demo()
    scene, layer = bpy.context.scene, bpy.context.view_layer
    wm = bpy.context.window_manager
    wm.xbone_preview_quality = 'REALTIME'
    control["switch"] = 0.0

    def head(obj, graph):
        return obj.evaluated_get(graph).pose.bones["Head"].head.copy()

    with patch("subprocess.Popen", side_effect=AssertionError("Preview launched a process")):
        assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
    session = preview._session
    try:
        solver = session.solver
        copy, posing = solver.rig, solver.copy_posing
        assert posing and session.view.copy_rig == copy and copy.mode == 'POSE'
        assert session.view.window.scene == solver.scene
        session.tick(elapsed=1 / 24)
        np.testing.assert_allclose(head(copy, solver.graph), head(rig, layer.depsgraph), atol=2e-5)
        # A gesture on the copy reaches the editor rig only when it ends.
        mine = copy.pose.bones[control.name]
        held = [True]
        posing.gesture = lambda: held[0]
        before = control.location.copy()
        mine.location.x += .3
        session.tick(elapsed=1 / 24)
        assert (control.location - before).length < 1e-7
        moved = head(copy, solver.graph)
        assert (moved - head(rig, layer.depsgraph)).length > .25
        held[0] = False
        session.tick(elapsed=1 / 24)
        layer.update()
        np.testing.assert_allclose(control.location, mine.location, atol=1e-7)
        np.testing.assert_allclose(head(rig, layer.depsgraph), head(copy, solver.graph), atol=2e-5)
        # Editor edits and custom properties reach the copy.
        control.location.z -= .2
        control["switch"] = 1.0
        layer.update()
        session.tick(elapsed=1 / 24)
        np.testing.assert_allclose(mine.location, control.location, atol=1e-7)
        assert mine["switch"] == 1.0
        np.testing.assert_allclose(head(copy, solver.graph), head(rig, layer.depsgraph), atol=2e-5)
        mine["switch"] = 0.5
        session.tick(elapsed=1 / 24)
        assert control["switch"] == 0.5
        # A frame change replaces the keyed channel with its animation in both rigs.
        scene.frame_set(1)
        session.tick(elapsed=1 / 24)
        np.testing.assert_allclose(mine.location, control.location, atol=1e-7)
        np.testing.assert_allclose(head(copy, solver.graph), head(rig, layer.depsgraph), atol=2e-5)
        scene.frame_set(4)
        session.tick(elapsed=1 / 24)
        # An edit still held when undo runs is discarded with the window.
        posing.gesture = lambda: True
        pending = control.location.copy()
        mine.location.y += .1
        session.tick(elapsed=1 / 24)
        preview.discard()
        assert preview._session is None and (control.location - pending).length < 1e-7
    finally:
        preview.shutdown()
    with patch("subprocess.Popen", side_effect=AssertionError("Preview launched a process")):
        assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
    session = preview._session
    try:
        session.solver.copy_posing.gesture = lambda: True
        session.solver.rig.pose.bones[control.name].location.y += .1
        expected = session.solver.rig.pose.bones[control.name].location.copy()
        # Closing the window hands over the pending edit.
        assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
        assert preview._session is None
        np.testing.assert_allclose(control.location, expected, atol=1e-7)
    finally:
        preview.shutdown()
    print("PASS: realtime preview poses its copy, follows editor edits and frames, and hands over finished gestures")


def verify_mesh_preview_window():
    from _xbone_interactive_solver import InteractiveDynamics
    from unittest.mock import patch
    import numpy as np

    rig, hair, control = make_pose_preview_demo()
    scene, layer = bpy.context.scene, bpy.context.view_layer
    action = rig.animation_data.action
    shape = control.custom_shape
    source_objects, source_scenes = set(bpy.data.objects), set(bpy.data.scenes)
    def head(obj, graph):
        return obj.evaluated_get(graph).pose.bones["Head"].head.copy()

    scene.frame_set(5)
    authored_next = head(rig, layer.depsgraph)
    scene.frame_set(4)
    with patch("subprocess.Popen", side_effect=AssertionError("Preview launched a process")):
        solver = InteractiveDynamics(rig, scene, layer, simulate=True, transform_objects=(hair,))
        try:
            for _ in range(5):
                solver.sample(4, elapsed=1 / 24, live_pose=True)
            before = head(rig, layer.depsgraph)
            np.testing.assert_allclose(head(solver.rig, solver.graph), before, atol=2e-5)
            control.location.x += .35
            layer.update()
            edited = control.matrix_basis.copy()
            after = head(rig, layer.depsgraph)
            assert (after - before).length > .3
            solver.sample(4, elapsed=1 / 24, live_pose=True)
            np.testing.assert_allclose(head(solver.rig, solver.graph), after, atol=2e-5)
            assert not any(c.target and c.target.get(dynamics.TARGET_TAG)
                           for b in rig.pose.bones for c in b.constraints if hasattr(c, "target"))
            solver.sample(5, elapsed=1 / 24, live_pose=False)
            assert scene.frame_current == 4 and rig.animation_data.action == action
            np.testing.assert_allclose(head(solver.rig, solver.graph), authored_next + after - before, atol=2e-5)
            np.testing.assert_allclose(control.matrix_basis, edited, atol=1e-6)
            assert rig.data.bones.active == control.bone and control.custom_shape == shape
        finally:
            solver.close()
    assert set(bpy.data.objects) == source_objects and set(bpy.data.scenes) == source_scenes
    print("PASS: same-process dynamics follows a manually posed, keyed controller without changing its action or source frame")

    # A 120 Hz viewport must produce new motion samples between authored frames.
    # In particular, changing the display rate must not speed up a 24 fps action.
    import _xbone_interactive_preview as preview
    scene.render.fps, scene.render.fps_base = 24, 1.
    bpy.context.window_manager.xbone_preview_quality = 'REALTIME'
    assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
    player = preview._session
    try:
        player.set_playing(True)
        assert abs(player.refresh_period - 1 / 120) < 1e-12
        displayed = player.view.skin.objects[hair.name].data
        last = np.array([v.co[:] for v in displayed.vertices])
        for i in range(1, 6):
            player.tick(elapsed=1 / 120)
            assert abs(player.frame - (scene.frame_start + i / 5)) < 1e-6
            nxt = np.array([v.co[:] for v in displayed.vertices])
            assert np.max(np.abs(nxt - last)) > 1e-6
            last = nxt
        assert scene.frame_current == 4 and scene.render.fps == 24
    finally:
        preview.shutdown()
    print("PASS: 120 Hz animation uses distinct subframe poses while preserving the scene clock")

    # Run both public preview paths while the editor already owns a live solver.
    scene.frame_set(1)
    assert bpy.ops.xbone.dynamics_timeline_preview() == {'FINISHED'}
    editor_session = dynamics._session
    try:
        samples = []
        for frame in range(1, scene.frame_end + 1):
            scene.frame_set(frame)
            evaluated = hair.evaluated_get(layer.depsgraph)
            samples.append(np.array([v.co[:] for v in evaluated.data.vertices]))
        assert np.max(np.abs(samples[-1] - samples[0])) > .01
        source_objects = set(bpy.data.objects)
        with patch("subprocess.Popen", side_effect=AssertionError("Preview launched a process")):
            for quality in ('REALTIME', 'FINAL'):
                bpy.context.window_manager.xbone_preview_quality = quality
                assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
                session = preview._session
                session.set_playing(True)
                for i, sample in enumerate(samples):
                    if i:
                        session.tick(elapsed=session.period)
                    display = next(o for o in session.view.window.scene.objects if o.name.startswith(hair.name))
                    np.testing.assert_allclose([v.co[:] for v in display.data.vertices], sample, atol=2e-5)
                assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
                assert dynamics._session == editor_session and scene.frame_current == scene.frame_end
                assert set(bpy.data.objects) == source_objects
    finally:
        preview.shutdown()
        dynamics.stop_preview()
    print("PASS: realtime and final meshes match the original solver and preserve the editor's active session")

    # A cached final-mesh loop must also respond when the artist changes a
    # controller *during* playback, even when revisiting a previously seen frame.
    scene.frame_set(4)
    body = next(obj for obj in scene.objects if obj.type == 'MESH' and obj.parent == rig and
                obj.vertex_groups.get("Head"))
    def surface_point(obj):
        return obj.matrix_world @ obj.data.vertices[0].co
    with patch("subprocess.Popen", side_effect=AssertionError("Preview launched a process")):
        bpy.context.window_manager.xbone_preview_quality = 'FINAL'
        import_events = []
        def on_import(*_):
            import_events.append(True)
        hooks = bpy.app.handlers.blend_import_pre, bpy.app.handlers.blend_import_post
        for callbacks in hooks:
            callbacks.append(on_import)
        try:
            assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
            assert not import_events and all(on_import in callbacks for callbacks in hooks)
        finally:
            for callbacks in hooks:
                callbacks.remove(on_import)
        session = preview._session
        try:
            def displayed():
                return surface_point(next(obj for obj in session.view.window.scene.objects if obj.name.startswith(body.name)))
            control.location.x += .35
            layer.update()
            session.tick(elapsed=session.period)
            np.testing.assert_allclose(displayed(), surface_point(body.evaluated_get(layer.depsgraph)), atol=2e-5)
            session.set_playing(True)
            session.tick(elapsed=session.period)
            first_frame, first = session.frame, displayed()
            source_point = surface_point(body.evaluated_get(layer.depsgraph))
            control.location.x += .27
            layer.update()
            expected_delta = surface_point(body.evaluated_get(layer.depsgraph)) - source_point
            for _ in range(scene.frame_end - scene.frame_start + 1):
                session.tick(elapsed=session.period)
            assert scene.frame_current == 4 and session.frame == first_frame
            np.testing.assert_allclose(displayed() - first, expected_delta, atol=2e-5)
        finally:
            preview.shutdown()
    print("PASS: final render-mesh pose and cached playback both follow live manual controller changes")


def test_interactive_window():
    """Use native window and transform APIs in a disposable GUI instance."""
    import _xbone_interactive_preview as preview
    from unittest.mock import patch
    import numpy as np

    main = bpy.context.window
    area = next(a for a in main.screen.areas if a.type == 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    wm = bpy.context.window_manager
    count = len(wm.windows)
    with bpy.context.temp_override(window=main, area=area, region=region):
        rig, hair, control = make_pose_preview_demo(reset=False)
        wm.xbone_preview_quality = 'FINAL' if "--final" in sys.argv else 'REALTIME'
        scene, layer = main.scene, main.view_layer
        action, shape = rig.animation_data.action, control.custom_shape
        ids = set(bpy.data.objects), set(bpy.data.meshes), set(bpy.data.scenes)
        def source_pose():
            assert main.scene == scene and main.view_layer == layer
            assert layer.objects.active == rig and rig.mode == 'POSE'
            assert rig.data.bones.active == control.bone and control.select
            assert control.custom_shape == shape and rig.animation_data.action == action
            assert scene.frame_current == 4

        with patch("subprocess.Popen", side_effect=AssertionError("Preview launched a process")):
            assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
            session = preview._session
            try:
                window = session.view.window
                assert len(wm.windows) == count + 1 and window != main
                # Realtime previews pose the solver's copy; the editor rig stays out of its graph.
                copy = session.solver.rig if session.solver else None
                if copy:
                    assert window.scene == session.solver.scene and copy.mode == 'POSE'
                    assert window.view_layer.objects.active == copy and rig.name not in window.view_layer.objects
                else:
                    assert window.view_layer.objects.get(rig.name) == rig
                posed = copy or rig
                source_pose()
                def display_point():
                    obj = next(o for o in window.scene.objects if o.name.startswith(hair.name))
                    return obj.matrix_world @ obj.data.vertices[0].co
                session.tick(elapsed=1 / 24)
                first = display_point()
                control.location.x += .4
                layer.update()
                session.tick(elapsed=1 / 24)
                second = display_point()
                assert (second - first).length > .25, (first, second)
                # Pose the same control through the preview's native 3D View context.
                preview_area = next(a for a in window.screen.areas if a.type == 'VIEW_3D')
                preview_region = next(r for r in preview_area.regions if r.type == 'WINDOW')
                posing = session.solver.copy_posing if copy else None
                before = control.matrix_basis.translation.copy()
                with bpy.context.temp_override(window=window, area=preview_area, region=preview_region):
                    assert bpy.context.active_object == posed and bpy.context.mode == 'POSE'
                    space = preview_area.spaces.active
                    assert space.show_object_viewport_armature and space.overlay.show_bones and space.overlay.show_overlays
                    if posing:
                        gesture, posing.gesture = posing.gesture, lambda: True
                    try:
                        assert bpy.ops.transform.translate(value=(.13, 0., 0.)) == {'FINISHED'}
                        if posing:
                            session.tick(elapsed=1 / 24)
                            # While the gesture runs only the copy moves.
                            assert (control.matrix_basis.translation - before).length < 1e-6
                            assert (display_point() - second).length > .07
                    finally:
                        if posing:
                            posing.gesture = gesture
                layer.update()
                session.tick(elapsed=1 / 24)
                assert (control.matrix_basis.translation - before).length > .1
                assert (display_point() - second).length > .07
                if copy:
                    edited = control.matrix_basis.copy()
                    session.tick(elapsed=1 / 24)
                    # The edit the editor received is not applied to the copy a second time.
                    np.testing.assert_allclose(copy.pose.bones[control.name].matrix_basis, edited, atol=1e-6)
                    np.testing.assert_allclose(control.matrix_basis, edited, atol=1e-6)
                source_pose()
                if copy:
                    # A pending copy edit reaches the editor before independent playback.
                    copy.pose.bones[control.name].location.x += .05
                    pending = copy.pose.bones[control.name].location.x
                session.set_playing(True)
                if copy:
                    assert abs(control.location.x - pending) < 1e-6
                for _ in range(5):
                    session.tick(elapsed=1 / 24)
                session.set_playing(False)
                if copy:
                    assert session.solver.copy_posing and copy.mode == 'POSE'
                    assert window.view_layer.objects.active == copy
                source_pose()
            finally:
                if preview._session:
                    assert bpy.ops.xbone.dynamics_preview_window() == {'FINISHED'}
    return main, count, ids, source_pose


def begin_interactive_window_test():
    # Window teardown finishes when the native event loop processes the close.
    bpy.context.preferences.view.use_save_prompt = False
    try:
        _, count, ids, verify_source = test_interactive_window()
    except Exception:
        traceback.print_exc()
        bpy.ops.wm.quit_blender()
        return None
    deadline = time.monotonic() + 8
    def finished():
        if len(bpy.context.window_manager.windows) != count and time.monotonic() < deadline:
            return .05
        try:
            assert len(bpy.context.window_manager.windows) == count
            verify_source()
            assert (set(bpy.data.objects), set(bpy.data.meshes), set(bpy.data.scenes)) == ids
            print("PASS: same-process window, editable original controls, live skinned output and clean teardown", flush=True)
        finally:
            bpy.ops.wm.quit_blender()
        return None
    bpy.app.timers.register(finished, first_interval=.1)
    return None


if __name__ == "__main__":
    if "--interactive-preview-test" in sys.argv:
        bpy.app.timers.register(begin_interactive_window_test, first_interval=.2)
    elif "--gizmo-test" in sys.argv:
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
            verify_descendants_skip_controls()
            verify_nested_chains()
            verify_dynamics_groups()
            verify_chain_tree_assignment()
            verify_group_mirror()
            verify_collider_editing()
            verify_collider_gizmo_history()
            verify_collider_numeric_rotation_and_color()
            verify_centered_collider_autosave()
            verify_collider_height_handle()
            verify_scene_and_capsule_collision()
            verify_private_solver_inputs()
            verify_direct_pose_palette()
            verify_scoped_colliders()
            verify_legacy_collider_sets()
            verify_collider_rebind_and_duplicate()
            verify_isolated_fk_publication()
            verify_lateral_constraints()
            verify_axial_elasticity()
            verify_backward_drift()
            verify_directional_root_swing()
            verify_position_follow()
            verify_timeline_bake()
            verify_mesh_proxies()
            verify_mesh_preview_window()
            verify_copy_posing()
            verify_chain_toggles_and_focus()
            verify_parameter_presets()
