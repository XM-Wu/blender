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
        assert op() == {'FINISHED'}
        preview = dynamics._session
        assert preview and preview.rig.session_uid == uid
        assert preview.rig.xbone_dynamics.gravity == gravity
        assert preview.rig.xbone_dynamics.chains[0].damping == damping
        assert (preview.chains[0].positions[-1] - tip).length < 1e-5
        assert bpy.app.timers.is_registered(dynamics.advance_timer)
        moving = preview.chains[0].names[:-1]
        assert len(preview.rig.animation_data.drivers) == len(moving)
        assert sum(bool(o.get(dynamics.TARGET_TAG)) for o in bpy.data.objects) == len(moving) + 1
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
