# SPDX-License-Identifier: GPL-2.0-or-later
"""Volumetric gel constitutive law, collisions and embedded bake lifetime."""

import math
from pathlib import Path
import tempfile

import bpy
import numpy as np

from _xblender_gel import Gel, contact
import xblender_gel as gel_ui


def material_test():
    points = np.array(((0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (0., 0., 1.)))
    tets = np.array(((0, 1, 2, 3),))
    shear_forces = []
    volume_forces = []
    for bulk in (3000., 30000.):
        state = Gel(points, tets, [False] * 4, 1000., 500., bulk, 1., .5)
        np.testing.assert_allclose(state.elastic_forces(), 0, atol=1e-12)
        angle = .62
        rotation = np.array([[math.cos(angle), -math.sin(angle), 0.],
                             [math.sin(angle), math.cos(angle), 0.], [0., 0., 1.]])
        state.x[:] = points @ rotation + np.array((2., -7., 3.))
        np.testing.assert_allclose(state.elastic_forces(), 0, atol=1e-10)
        state.x[:] = points
        state.x[:, 0] += .2 * points[:, 1]
        shear_forces.append(state.elastic_forces())
        state.x[:] = .9 * points
        force = state.elastic_forces()
        np.testing.assert_allclose(force.sum(axis=0), 0, atol=1e-10)
        assert (force * (state.x - state.x.mean(axis=0))).sum() > 0
        volume_forces.append(np.linalg.norm(force))
    np.testing.assert_allclose(*shear_forces)
    assert np.linalg.norm(shear_forces[0]) > 0 and volume_forces[1] > 5 * volume_forces[0]
    # Both point-on-axis and sphere (coincident endpoints) contacts need finite normals.
    for end in (np.zeros(3), np.ones(3)):
        _, normals, _ = contact(np.zeros((1, 3)), np.zeros(3), end)
        np.testing.assert_allclose(np.linalg.norm(normals, axis=1), 1.)


def press_and_bulge_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.5, location=(0, 0, .5))
    ball = bpy.context.object
    bpy.ops.object.volumetric_gel_edit(action='ADD')
    cfg = ball.volumetric_gel
    cfg.ground_mode, cfg.floor, cfg.friction, cfg.resolution = 'ON', 0., .3, '2'
    bpy.ops.mesh.primitive_plane_add(size=3, location=(0, 0, 1.02))
    lid = bpy.context.object
    lid.modifiers.new("Press", 'COLLISION')
    lid.rotation_euler.x = math.pi
    lid.collision.thickness_outer, lid.collision.use_culling = .002, False

    def press(target):
        lid.location.z = 1.02
        bpy.context.view_layer.update()
        cfg.volume_retention = target
        sim = gel_ui.Simulation(bpy.context, ball, cfg)
        for tick in range(1, 101):
            lid.location.z = (1.02 - .72 * min(tick / 55, 1.) if tick <= 80 else
                              .30 + .72 * (tick - 80) / 20)
            bpy.context.view_layer.update()
            surface = sim.source + sim.step(bpy.context, 1 / 60, interactive=True)
            if tick == 80:
                dimensions = np.ptp(surface, axis=0)
                retained = np.average(sim.gel._volume_ratios(), weights=sim.gel.volume)
                assert .28 < dimensions[2] < .31
        assert np.isfinite(surface).all() and sim.gel._volume_ratios().min() > 0
        return dimensions[:2], retained

    off_width, off_volume = press(0.)
    width, volume = press(98.)
    assert (width > 1.42).all() and (width > off_width + .04).all(), (off_width, width)
    assert volume > .95 and volume > off_volume + .06, (off_volume, volume)


def triangle_contact_test():
    from _xblender_gel import triangle_contacts

    tri = np.array([[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]])
    for start, end, expected in (
            ((.2, .3, -1), (.2, .3, 1), 0.),
            ((.3, .3, .2), (.3, .3, .2), .2),
            ((-1, .5, .1), (1, .5, .1), .1),
            ((1.2, 0, 0), (2, 0, 0), .2)):
        start, end = np.array(start), np.array(end)
        weights, along, delta, normal = triangle_contacts(tri, start, end)
        np.testing.assert_allclose(np.linalg.norm(delta[0]), expected, atol=1e-9)
        np.testing.assert_allclose(weights.sum(axis=1), 1.)
        assert weights.min() >= 0 and 0 <= along[0] <= 1
        np.testing.assert_allclose(normal[0], [0, 0, 1])


def native_kernel_test():
    from _xblender_gel_native import live_kernels

    rest = np.array(((0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (0., 0., 1.), (0., 0., -1.)))
    tets = np.array(((0, 1, 2, 3), (0, 1, 2, 4)))
    faces = np.array(((0, 1, 3), (1, 2, 3), (2, 0, 3), (0, 1, 4), (1, 2, 4), (2, 0, 4)))

    def state():
        return Gel(rest, tets, [True, False, False, False, False], 1000., 1500., 28000., 1., .4, faces)

    reference, fast = state(), state()
    fast.kernels = live_kernels(fast)
    if fast.kernels is None:
        return  # The pure Python fallback is supported in script-only installations.
    # Include opposite rest windings, a pinned node, an inverted element,
    # interior face hits, the sphere limit, plane friction and changed mass.
    rng = np.random.default_rng(14)
    for z in (.08, -.03, .94):
        for ends in (None, np.array(((.23, .21, -.15), (.28, .35, .27))),
                     np.array(((.38, .19, .04), (.38, .19, .04)))):
            reference.x[:] = rest + rng.normal(0., .014, rest.shape)
            reference.x[3, 2] = z
            reference.v[:] = rng.normal(0., .3, rest.shape)
            fast.x[:], fast.v[:] = reference.x, reference.v
            velocities = None if ends is None else rng.normal(0., .25, (2, 3))
            incline = (np.array((-.6, 0., .8)), -.3)
            for gel in (reference, fast):
                gel.set_material(940., 2500., 36000., 1.5, .48)
            np.testing.assert_allclose(reference.elastic_forces(), fast.elastic_forces(), atol=1e-9)
            np.testing.assert_allclose(reference._volume_ratios(), fast._volume_ratios(), atol=1e-12)
            if ends is not None:
                np.testing.assert_allclose(reference._contact_depth(ends, .19), fast._contact_depth(ends, .19))
            for gel in (reference, fast):
                gel._limit_compression(.15, -.08, incline, ends, .19)
            np.testing.assert_allclose(reference.x, fast.x, atol=1e-10)
            np.testing.assert_allclose(reference.v, fast.v, atol=1e-10)
            for gel in (reference, fast):
                gel._project_contacts(-.08, incline, ends, velocities, .19)
            np.testing.assert_allclose(reference.x, fast.x, atol=1e-9)
            np.testing.assert_allclose(reference.v, fast.v, atol=1e-9)


def coordinates(obj):
    bpy.context.view_layer.update()
    me = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    result = np.empty(len(me.vertices) * 3, np.float32)
    me.vertices.foreach_get("co", result)
    return result.reshape(-1, 3)


def bake_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_start, scene.frame_end = 4, 23
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.5, location=(0, 0, .51))
    obj = bpy.context.object
    name = obj.name
    obj.scale = (1.1, .9, 1.)
    rest = coordinates(obj)
    op = bpy.ops.object.volumetric_gel_edit
    assert op(action='ADD') == {'FINISHED'}
    cfg = obj.volumetric_gel
    cfg.settle_frames = 3
    cfg.timeline_samples = 1  # This fixture checks interpolation between integer-only samples.
    cfg.resolution = '2'
    col = bpy.data.objects.new("Press", None)
    scene.collection.objects.link(col)
    for f, z in ((1, 1.5), (12, .66), (16, .66), (23, 1.5)):
        col.location.z = z
        col.keyframe_insert(data_path="location", frame=f)
    cfg.collider, cfg.radius = col, .19
    cfg.start, cfg.end = (-.6, 0, 0), (.6, 0, 0)
    scene.frame_set(9, subframe=.25)
    assert op(action='BAKE') == {'FINISHED'}
    assert scene.frame_current == 9 and scene.frame_subframe == .25
    scene.frame_set(1)
    np.testing.assert_allclose(rest, coordinates(obj), atol=1e-6)
    scene.frame_set(12)
    hit = coordinates(obj)
    world = gel_ui.transform(hit, obj.matrix_world)
    _, _, distance = contact(world, np.array((-.6, 0, .66)), np.array((.6, 0, .66)))
    assert distance.min() >= cfg.radius - 1e-5 and world[:, 2].min() >= -1e-6
    assert np.max(np.abs(hit - rest)) > .05
    scene.frame_set(13)
    following = coordinates(obj)
    scene.frame_set(12, subframe=.5)
    np.testing.assert_allclose(coordinates(obj), (hit + following) / 2, atol=2e-6)
    old = gel_ui.cache_modifier(obj).node_group
    cfg.pin_group = "Missing"
    try:
        op(action='BAKE')
    except RuntimeError:
        pass  # Blender raises for operator ERROR reports.
    assert gel_ui.cache_modifier(obj).node_group == old
    assert scene.frame_current == 12 and scene.frame_subframe == .5
    cfg.pin_group = ""
    assert op(action='BAKE') == {'FINISHED'}
    assert sum(bool(o.get(gel_ui.CACHE_TAG)) for o in bpy.data.objects) == 1
    with tempfile.TemporaryDirectory() as folder:
        scene.frame_set(23)
        file = str(Path(folder) / 'gel.blend')
        bpy.ops.wm.save_as_mainfile(filepath=file)
        bpy.ops.wm.open_mainfile(filepath=file)
        obj = bpy.data.objects[name]
        bpy.context.scene.frame_set(12)
        np.testing.assert_allclose(coordinates(obj), hit, atol=2e-6)
        assert op(action='CLEAR') == {'FINISHED'}
        np.testing.assert_allclose(coordinates(obj), rest, atol=1e-6)
        assert not any(o.get(gel_ui.CACHE_TAG) for o in bpy.data.objects)
        assert op(action='REMOVE') == {'FINISHED'} and not obj.volumetric_gel.enabled


def animated_pin_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_end = 20
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.4, location=(.1, -.2, .42))
    obj = bpy.context.object
    rest = coordinates(obj)
    grip = obj.vertex_groups.new(name="Grip")
    selected = np.flatnonzero(rest[:, 2] > .25)
    grip.add(selected.tolist(), 1., 'REPLACE')
    target = bpy.data.objects.new("Handle", None)
    scene.collection.objects.link(target)
    target.location = (.2, -.15, .8)
    target.rotation_euler.y = -.3
    target.keyframe_insert(data_path="location", frame=1)
    target.keyframe_insert(data_path="rotation_euler", frame=1)
    scene.frame_set(1)
    local = gel_ui.transform(gel_ui.transform(rest[selected], obj.matrix_world), target.matrix_world.inverted())
    target.location.x += .3
    target.location.z += .6
    target.rotation_euler.y += .45
    target.keyframe_insert(data_path="location", frame=18)
    target.keyframe_insert(data_path="rotation_euler", frame=18)

    op = bpy.ops.object.volumetric_gel_edit
    assert op(action='ADD') == {'FINISHED'}
    cfg = obj.volumetric_gel
    cfg.pin_group, cfg.pin_target = grip.name, target
    scene.frame_set(10, subframe=.25)
    assert op(action='BAKE') == {'FINISHED'}
    assert scene.frame_current == 10 and scene.frame_subframe == .25
    for frame in (1, 9, 18, 20):
        scene.frame_set(frame)
        world = gel_ui.transform(coordinates(obj), obj.matrix_world)
        expected = gel_ui.transform(local, target.matrix_world)
        np.testing.assert_allclose(world[selected], expected, atol=2e-6)
    # The free underside lifted off the ground and lagged behind the driven patch.
    base = gel_ui.transform(rest, obj.matrix_world)
    delta = world - base
    assert world[:, 2].min() > .15
    assert abs(delta[rest[:, 2] < -.2, 0].mean() - delta[selected, 0].mean()) > .02
    cache = gel_ui.cache_modifier(obj).node_group
    cfg.pin_group = obj.vertex_groups.new(name="Empty grip").name
    try:
        op(action='BAKE')
    except RuntimeError:
        pass
    assert gel_ui.cache_modifier(obj).node_group == cache


def inclined_plane_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_end = 28
    ramp = bpy.data.objects.new("Ramp", None)
    scene.collection.objects.link(ramp)
    ramp.location.z = .3
    ramp.rotation_euler = (0., -math.pi / 4, .3)
    ramp.scale = (1.4, .9, .7)
    bpy.context.view_layer.update()
    normal = np.array(ramp.matrix_world.to_3x3().inverted().transposed().col[2].normalized())
    origin = np.array(ramp.location)
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.4, location=origin + normal * .55)
    body = bpy.context.object
    op = bpy.ops.object.volumetric_gel_edit
    assert op(action='ADD') == {'FINISHED'}
    cfg = body.volumetric_gel
    cfg.floor, cfg.incline, cfg.friction = -3., ramp, .20
    assert op(action='BAKE') == {'FINISHED'}
    centroids = []
    contact_frames = 0
    for frame in range(1, scene.frame_end + 1):
        scene.frame_set(frame)
        world = gel_ui.transform(coordinates(body), body.matrix_world)
        distance = (world - origin) @ normal
        assert distance.min() >= -1e-6
        if np.count_nonzero(distance < .001) >= 3:
            contact_frames += 1
        centroids.append(world.mean(axis=0))
    down = np.array((0., 0., -1.))
    downhill = down - normal * (down @ normal)
    assert contact_frames >= 5 and (centroids[-1] - centroids[0]) @ downhill > .10


def balloon_skin_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.65, location=(0, 0, .68))
    obj = bpy.context.object
    bpy.ops.object.volumetric_gel_edit(action='ADD')
    bpy.ops.object.volumetric_gel_preset(material='BALLOON')
    cfg = obj.volumetric_gel
    sim = gel_ui.Simulation(bpy.context, obj, cfg)
    # Preserve even a nonuniform affine deformation in world coordinates.
    affine = sim.world @ np.array(((1.1, .2, 0.), (0., .8, .1), (0., 0., 1.2))) + (1., 2., 3.)
    np.testing.assert_allclose(sim.relax_skin(affine, cfg.surface_smoothing), affine, atol=1e-10)
    folded = affine.copy()
    folded[::3, 2] += .04
    filtered = sim.relax_skin(folded, cfg.surface_smoothing)
    assert np.linalg.norm(filtered - affine) < np.linalg.norm(folded - affine)
    from _xblender_gel_native import live_kernels
    sim.gel.kernels = live_kernels(sim.gel)
    np.testing.assert_allclose(sim.relax_skin(folded, cfg.surface_smoothing), filtered, atol=1e-10)
    bpy.ops.object.volumetric_gel_preset(material='SOFT')
    assert cfg.surface_smoothing == 0.


def live_test():
    import time

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_end = 15
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.5, location=(0., 0., .58))
    obj = bpy.context.object
    assert bpy.ops.object.volumetric_gel_edit(action='ADD') == {'FINISHED'}
    cfg = obj.volumetric_gel
    cfg.resolution = '2'
    cfg.grab_radius = .27
    for key, (_, parameters) in gel_ui.MATERIALS.items():
        assert bpy.ops.object.volumetric_gel_preset(material=key) == {'FINISHED'}
        np.testing.assert_allclose([getattr(cfg, field) for field in gel_ui.MATERIAL_FIELDS], parameters)
    # Keep the bake/grab fixture independent of the preset menu order.
    assert bpy.ops.object.volumetric_gel_preset(material='GRIP') == {'FINISHED'}
    assert bpy.ops.object.volumetric_gel_edit(action='BAKE') == {'FINISHED'}
    scene.frame_set(3, subframe=.25)
    baked = coordinates(obj)
    assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
    session = gel_ui._live
    for _ in range(25):
        session.step(bpy.context, 1 / 60)
    live = coordinates(obj)
    assert np.max(np.abs(live - baked)) > .01
    assert scene.frame_current == 3 and scene.frame_subframe == .25
    # An existing baked modifier cannot override live geometry when scrubbing.
    scene.frame_set(13)
    np.testing.assert_allclose(coordinates(obj), live, atol=1e-6)
    assert bpy.ops.object.volumetric_gel_preset(material='FIRM') == {'FINISHED'}
    session.clock.last_time = time.monotonic() - .1
    assert gel_ui.live_tick() > 0 and session.sim.gel.shear == 18000
    surface = session.sim.gel.surface
    hit = session.sim.gel.x[surface[np.argmax(session.sim.gel.x[surface, 2])]].copy()
    assert session.grab_at(hit / session.sim.meters)
    ids = session.grip[0]
    before = session.sim.gel.x[ids].copy()
    session.pointer += np.array((.16, 0., .25))
    for _ in range(16):
        session.step(bpy.context, 1 / 60)
    assert (session.sim.gel.x[ids] - before)[:, 2].mean() > .035
    held = session.sim.gel.x[ids].copy()
    cfg.use_grab = False
    for _ in range(16):
        session.step(bpy.context, 1 / 60)
    assert session.grip is None and np.max(np.abs(session.sim.gel.x[ids] - held)) > .01
    assert bpy.ops.object.volumetric_gel_live(running=False) == {'FINISHED'}
    scene.frame_set(3, subframe=.25)
    np.testing.assert_allclose(coordinates(obj), baked, atol=1e-6)
    assert not bpy.app.timers.is_registered(gel_ui.live_tick)

    bpy.ops.object.volumetric_gel_live(running=True)
    bpy.ops.ed.undo_push(message="Before gel material change")
    bpy.ops.object.volumetric_gel_preset(material='SOFT')
    bpy.ops.ed.undo_push(message="After gel material change")
    assert bpy.ops.ed.undo() == {'FINISHED'}
    assert gel_ui._live and gel_ui._live.obj.volumetric_gel.shear == 18000
    assert bpy.ops.ed.redo() == {'FINISHED'}
    assert gel_ui._live and gel_ui._live.obj.volumetric_gel.shear == 4400
    obj = gel_ui._live.obj
    assert sum(1 for o in bpy.data.objects if o.get(gel_ui.LIVE_TAG)) == 1
    bpy.ops.object.volumetric_gel_live(running=False)

    # Preview data is transient even if saving while the timer is active.
    with tempfile.TemporaryDirectory() as folder:
        name = obj.name
        assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
        path = str(Path(folder) / "live-save.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        assert gel_ui._live is None and not any(g.get(gel_ui.LIVE_TAG) for g in bpy.data.node_groups)
        assert not any(o.get(gel_ui.LIVE_TAG) for o in bpy.data.objects)
        np.testing.assert_allclose(coordinates(bpy.data.objects[name]), baked, atol=1e-6)


def hard_rubber_lift_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.25, location=(0., 0., .26))
    obj = bpy.context.object
    bpy.ops.object.volumetric_gel_edit(action='ADD')
    bpy.ops.object.volumetric_gel_preset(material='HARD_RUBBER')
    obj.volumetric_gel.grab_radius = .07
    assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
    try:
        session = gel_ui._live
        gel = session.sim.gel
        for _ in range(70):
            session.step(bpy.context, 1 / 60)
        hit = gel.x[gel.surface[np.argmax(gel.x[gel.surface, 2])]].copy()
        assert session.grab_at(hit / session.sim.meters)
        for i in range(150):
            session.pointer[2] = hit[2] + .5 * min((i + 1) / 60., 1.)
            session.step(bpy.context, 1 / 60)
        assert gel.x[:, 2].min() > .4
        ids, offsets, weights = session.grip
        anchor = np.average(gel.x[ids] - offsets, axis=0, weights=weights)
        assert np.linalg.norm(session.pointer - anchor) < .03
        session.grip = None
        for _ in range(60):
            session.step(bpy.context, 1 / 60)
        assert gel.x[:, 2].min() < .15 and gel._volume_ratios().min() > 0.
    finally:
        gel_ui.stop_live()


def aggressive_grab_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=4, radius=.89, location=(0., 0., .935))
    obj = bpy.context.object
    bpy.ops.object.volumetric_gel_edit(action='ADD')
    bpy.ops.object.volumetric_gel_preset(material='EXTRA_SOFT')
    cfg = obj.volumetric_gel
    cfg.floor = .038
    cfg.grab_radius = .22
    assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
    try:
        session = gel_ui._live
        gel = session.sim.gel
        for _ in range(48):
            session.step(bpy.context, 1 / 60)
        rest = gel.x.copy()
        surface = gel.surface
        picked = surface[np.argmax(gel.x[surface] @ np.array((.4, -.22, 1.)))]
        hit = gel.x[picked].copy()
        assert session.grab_at(hit / session.sim.meters)
        largest_move = 0.
        for target in ((3., 0., .4), (-3.5, 0., 1.1), (0., .3, -3.), (1., -.2, 3.)):
            session.pointer = hit + target
            for _ in range(18):
                session.step(bpy.context, 3 / 60)  # A busy viewport combines up to three ticks.
                assert gel._volume_ratios().min() > 0.
                assert gel.x[:, 2].min() >= cfg.floor - 1e-6
                largest_move = max(largest_move, np.linalg.norm(gel.x - rest, axis=1).max())
        assert largest_move > .25 and scene.frame_current == 1
        held = gel.x.copy()
        session.grip = None
        for _ in range(30):
            session.step(bpy.context, 1 / 60)
        assert np.linalg.norm(gel.x - held, axis=1).max() > .03
        assert gel_ui._live is session and gel._volume_ratios().min() > 0.
    finally:
        gel_ui.stop_live()


def fast_collider_test():
    """Drive the collider itself, including a reversal while the gel is loaded."""
    for preset, tick in (('SOFT', 1 / 60), ('EXTRA_SOFT', 3 / 60)):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.89, location=(0., 0., .935))
        obj = bpy.context.object
        rod = bpy.data.objects.new("Fast striker", None)
        scene.collection.objects.link(rod)
        rod.location = (-1.65, -.04, .75)
        rod.rotation_euler.y = .15
        bpy.context.view_layer.update()
        bpy.ops.object.volumetric_gel_edit(action='ADD')
        bpy.ops.object.volumetric_gel_preset(material=preset)
        cfg = obj.volumetric_gel
        cfg.floor, cfg.collider, cfg.radius = .038, rod, .14
        cfg.start, cfg.end = (0, 0, -.52), (0, 0, .52)
        assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
        try:
            session = gel_ui._live
            gel = session.sim.gel
            for _ in range(35):
                session.step(bpy.context, tick)
            settled = gel.x.copy()
            max_motion = 0.
            for x, tilt in ((1.6, .15), (-1.6, -.9), (1.6, .9), (-.15, .15), (0., .15), (6., .15)):
                rod.location.x = x
                rod.rotation_euler.y = tilt
                bpy.context.view_layer.update()
                for _ in range(90 if x == 6. else 9):
                    session.step(bpy.context, tick)
                    assert gel._volume_ratios().min() > 0 and gel.x[:, 2].min() >= cfg.floor - 1e-6
                    max_motion = max(max_motion, np.linalg.norm(gel.x - settled, axis=1).max())
            requested = gel_ui.input_samples(bpy.context, obj, cfg)[1]
            np.testing.assert_allclose(session.sim.previous.mean(axis=0), requested.mean(axis=0), atol=1e-6)
            assert max_motion > .15 and gel_ui._live is session and scene.frame_current == 1
        finally:
            gel_ui.stop_live()


def thin_shell_sweep_test():
    from _xblender_mesh_collision import MeshContact

    tri = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]])
    verts = np.concatenate((tri, tri - [0., 0., .008]))
    mesh = MeshContact(verts, np.array([[0, 1, 2], [5, 4, 3]], dtype=np.int32))
    mesh.culling, mesh.friction = True, .5
    mask = np.ones(3, dtype=bool)
    # Resting within the inner face's margin, oblique face crossing (shell
    # entry is outside its edge), and a clean miss of the whole finite shell.
    before = np.array([[.2, .2, .003], [-.04, .3, .04], [-.3, .2, .03]])
    predicted = np.array([[.2, .2, .001], [.06, .3, -.06], [-.3, .2, -.06]])
    for dz in (0., .035):
        mesh.update(verts, verts if dz == 0. else verts + [0., 0., dz], .02)
        for method in (mesh.project_numpy, mesh.project):
            points = predicted + [0., 0., dz]
            velocity = points - before
            method(before, points, velocity, mask, 0., 1., 1., .5)
            np.testing.assert_allclose(points[:2, 2], .02 + dz, atol=1e-8)
            np.testing.assert_allclose(velocity[:2, 2], dz, atol=1e-8)
            np.testing.assert_allclose(points[2], predicted[2] + [0., 0., dz])


def subframe_collider_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_end = 3
    scene.use_gravity = False
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.3, location=(0., 0., .33))
    ball = bpy.context.object
    bpy.ops.object.volumetric_gel_edit(action='ADD')
    cfg = ball.volumetric_gel
    cfg.timeline_samples = 4
    bpy.ops.mesh.primitive_plane_add(size=3)
    plane = bpy.context.object
    plane.modifiers.new("Collision", 'COLLISION')
    plane.collision.thickness_outer = .01
    # Integer samples of this animation are identical. Only the true
    # intermediate pose can lift the ball.
    for f, z in ((1., 0.), (1.5, .12), (2., 0.)):
        plane.location.z = z
        plane.keyframe_insert(data_path="location", frame=f)
    bpy.context.view_layer.objects.active = ball
    scene.frame_set(1)
    cfg.simulation_mode = 'TIMELINE'
    session = gel_ui._live
    expected = {}
    for sub in (.5, .625, .75, .25, .5):
        scene.frame_set(1, subframe=sub)
        for _ in range(100):
            session.tick()
            if session.displayed == (1, sub):
                break
        assert session.displayed == (1, sub)
        expected[sub] = coordinates(ball)
    assert expected[.5][:, 2].min() + ball.location.z >= .129
    np.testing.assert_allclose(expected[.625], (expected[.5] + expected[.75]) / 2., atol=2e-6)
    assert bpy.ops.object.volumetric_gel_edit(action='BAKE') == {'FINISHED'}
    for sub, sample in expected.items():
        scene.frame_set(1, subframe=sub)
        np.testing.assert_allclose(coordinates(ball), sample, atol=2e-6)
    print("PASS finite thin-shell CCD, subframe-only collider motion and baked interpolation")


def native_scene_timeline_test():
    from _xblender_mesh_collision import MeshContact

    # Sweep through the interior, miss the finite edge, and skip pinned points.
    vertices = np.array([[-1., -1., 0.], [1., -1., 0.], [0., 1., 0.]])
    collider = MeshContact(vertices, np.array([[0, 1, 2]], dtype=np.int32))
    collider.update(vertices, vertices + [0., 0., .12], .015)
    collider.culling, collider.friction = True, .5
    previous = np.array([[0., 0., .2], [3., 0., .2], [0., 0., .2]])
    proposed = previous - [0., 0., .4]
    mobile = np.array([True, True, False])
    results = []
    for project in (collider.project_numpy, collider.project):
        p, v = proposed.copy(), np.tile([.2, 0., -.4], (3, 1))
        project(previous, p, v, mobile, 0., 1., 1., .5)
        np.testing.assert_allclose(p[:, 2], [.135, -.2, -.2])
        np.testing.assert_allclose(v[:, 2], [.12, -.4, -.4])
        results.append((p, v))
    np.testing.assert_allclose(*results, atol=1e-10)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_end = 50
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.5, location=(0., 0., .57))
    obj = bpy.context.object
    bpy.ops.object.volumetric_gel_edit(action='ADD')
    cfg = obj.volumetric_gel
    cfg.resolution = '2'
    bpy.ops.mesh.primitive_plane_add(size=4, location=(0., 0., -.45))
    platform = bpy.context.object
    platform.modifiers.new("Collision", 'COLLISION')
    platform.collision.thickness_outer = .015
    # Animated geometry in local space also exercises BVH refitting.
    platform.shape_key_add(name="Basis")
    lift = platform.shape_key_add(name="Lift")
    for point in lift.data:
        point.co.z += .3
    for frame, value in ((1, 0.), (25, 0.), (40, 1.)):
        lift.value = value
        lift.keyframe_insert(data_path="value", frame=frame)
    bpy.context.view_layer.objects.active = obj
    scene.frame_set(1)
    cfg.simulation_mode = 'TIMELINE'
    session = gel_ui._live
    assert isinstance(session, gel_ui.TimelineGel)
    snapshots = {}
    for frame, sub in ((1, 0.), (24, 0.), (40, 0.), (12, .5), (24, 0.)):
        scene.frame_set(frame, subframe=sub)
        for _ in range(200):
            session.tick()
            if session.displayed == (frame, sub):
                break
        assert session.displayed == (scene.frame_current, scene.frame_subframe) == (frame, sub)
        points = coordinates(obj)
        if (frame, sub) in snapshots:
            np.testing.assert_allclose(points, snapshots[frame, sub], atol=1e-6)
        snapshots[frame, sub] = points.copy()
    for frame, height in ((24, -.45), (40, -.15)):
        np.testing.assert_allclose(snapshots[frame, 0.][:, 2].min() + obj.location.z, height + .015, atol=.009)
    assert bpy.ops.object.volumetric_gel_edit(action='BAKE') == {'FINISHED'}
    assert gel_ui._live is None
    name = obj.name
    with tempfile.TemporaryDirectory() as folder:
        path = str(Path(folder) / "collision.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj, scene = bpy.data.objects[name], bpy.context.scene
        assert obj.volumetric_gel.simulation_mode == 'TIMELINE'
        for (frame, sub), positions in snapshots.items():
            scene.frame_set(frame, subframe=sub)
            np.testing.assert_allclose(coordinates(obj), positions, atol=2e-6)
        assert bpy.ops.object.volumetric_gel_edit(action='CLEAR') == {'FINISHED'}
        assert gel_ui.cache_modifier(obj) is None


def regional_contact_stability_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    ctx = bpy.context
    ctx.scene.use_gravity = False
    # Downward-facing tissue. The rising plane eventually passes the attached
    # apexes, even though the underlying material remains well conditioned.
    vertices = [(.020 * i, .018 * j, .003 * i + .0008 * j + .001 * ((i + j) % 2))
                for i in range(5) for j in range(5)]
    faces = []
    for i in range(4):
        for j in range(4):
            a = 5 * i + j
            faces.extend(((a, a + 1, a + 6), (a, a + 6, a + 5)))
    mesh = bpy.data.meshes.new("Open tissue")
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    obj = bpy.data.objects.new("Open tissue", mesh)
    ctx.collection.objects.link(obj)
    group = obj.vertex_groups.new(name="Tissue")
    group.add(list(range(len(vertices))), 1., 'REPLACE')
    cfg = obj.volumetric_gel
    cfg.region_group, cfg.region_proxy, cfg.region_depth = group.name, 'ORIGINAL', .018
    cfg.ground_mode, cfg.floor = 'ON', -.002
    cfg.use_volume_retention, cfg.volume_retention = True, 98.
    sim = gel_ui.Simulation(ctx, obj, cfg)
    previous = sim.source
    for tick in range(130):
        cfg.floor = -.002 + .0005 * min(tick, 90)
        positions = sim.source + sim.step(ctx, 1 / 60, interactive=True)
        assert positions[:, 2].min() >= cfg.floor - 1e-7
        # A 0.5 mm vertical input used to cause >30 mm lateral jumps here.
        sideways = np.linalg.norm((positions - previous)[:, :2], axis=1).max()
        assert sideways < .002, (tick, sideways)
        assert sim.gel._volume_ratios().min() > 0.
        previous = positions
    # Away from the support, an actual material compression can still recover.
    cfg.floor = -.02
    def released_ratio(retain):
        cfg.use_volume_retention = retain
        state = gel_ui.Simulation(ctx, obj, cfg)
        n = len(state.region.ids)
        state.gel.x[:n, 2] += .004
        skin = state.source + state.step(ctx, .0001, interactive=True)
        basis = skin[state.region.ids][state.region.faces] - state.gel.x[n:, None]
        return (np.linalg.det(basis) * state.gel.orientation / (6 * state.gel.volume)).min()
    assert released_ratio(True) > released_ratio(False) + .1
    print("PASS continuous open tissue contact during deep compression and hold")


def regional_soft_body_test():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.frame_end = 12
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=7, y_subdivisions=7, size=1.)
    obj = bpy.context.object
    rest = coordinates(obj)
    region = obj.vertex_groups.new(name="Soft patch")
    ids = np.flatnonzero(np.max(np.abs(rest[:, :2]), axis=1) < .36)
    region.add(ids.tolist(), 1., 'REPLACE')
    outside = np.ones(len(rest), dtype=bool)
    outside[ids] = False

    # Sample animation before the regional solver; preserve downstream subdivision.
    deform = obj.modifiers.new("Animated surface", 'DISPLACE')
    deform.direction, deform.mid_level = 'Z', 0.
    for frame, amount in ((1, 0.), (8, .12)):
        deform.strength = amount
        deform.keyframe_insert(data_path="strength", frame=frame)
    sub = obj.modifiers.new("Display subdivisions", 'SUBSURF')
    sub.subdivision_type = 'SIMPLE'
    sub.levels = sub.render_levels = 1
    sub.show_viewport = False
    scene.frame_set(1)
    edit = bpy.ops.object.volumetric_gel_edit
    edit(action='ADD')
    cfg = obj.volumetric_gel
    cfg.region_group, cfg.region_depth = region.name, .065
    cfg.shear, cfg.bulk, cfg.ground_mode = 350., 3000., 'OFF'
    cfg.simulation_mode = 'TIMELINE'
    session = gel_ui._live
    assert isinstance(session, gel_ui.TimelineGel)
    assert session.sim.region is not None and session.mod.name == "Live Volumetric Soft Body"
    # A dent on an open patch must recover locally even when another area bulges.
    sim = session.sim
    patch, material = sim.region, sim.gel
    pressed = sim.world.copy()
    free = ~material.pinned[:len(pressed)]
    pressed[free, 2] += np.where(pressed[free, 0] < 0, -.02, .02)
    def worst_ratio(points):
        tri = points[patch.faces] - material.x[len(points):, None]
        six = np.einsum('ij,ij->i', tri[:, 0], np.cross(tri[:, 1], tri[:, 2]))
        return np.min(material.orientation * six / (6 * material.volume))
    original = worst_ratio(pressed)
    assert patch.retain_surface(pressed, material, .98)
    assert worst_ratio(pressed) > original + .05
    np.testing.assert_array_equal(pressed[~free], sim.world[~free])
    expected = {}
    for frame in (4, 10, 4):
        scene.frame_set(frame)
        for _ in range(100):
            session.tick()
            if session.displayed == (frame, 0.):
                break
        assert session.displayed == (frame, 0.)
        base = rest + [0., 0., deform.strength]
        data = coordinates(obj)
        np.testing.assert_allclose(data[outside], base[outside], atol=1e-6)
        assert np.max(np.abs(data[ids] - base[ids])) > .0003
        if frame in expected:
            np.testing.assert_allclose(data, expected[frame], atol=1e-6)
        expected[frame] = data

    assert edit(action='BAKE') == {'FINISHED'}
    cache = gel_ui.cache_modifier(obj)
    assert obj.modifiers[:] == [deform, cache, sub]
    for frame, data in expected.items():
        scene.frame_set(frame)
        np.testing.assert_allclose(coordinates(obj), data, atol=2e-6)

    region.add(ids.tolist(), .5, 'REPLACE')
    assert edit(action='BAKE') == {'FINISHED'}
    scene.frame_set(10)
    base = rest + [0., 0., deform.strength]
    half = coordinates(obj)
    np.testing.assert_allclose(half, .5 * (base + expected[10]), atol=2e-6)
    cfg.simulation_mode = 'LIVE'
    assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
    assert not cache.show_viewport and not gel_ui._live.grab_at((30., 30., 30.))
    gel_ui._live.step(bpy.context, 1 / 60)
    np.testing.assert_allclose(coordinates(obj)[outside], base[outside], atol=1e-6)
    gel_ui.stop_live()
    assert cache.show_viewport and not any(o.get(gel_ui.LIVE_TAG) for o in bpy.data.objects)

    old_group = cache.node_group
    cfg.region_group = "Missing region"
    try:
        edit(action='BAKE')
    except RuntimeError:
        pass
    assert cache.node_group == old_group and not any(o.get(gel_ui.LIVE_TAG) for o in bpy.data.objects)
    cfg.region_group = region.name
    name = obj.name
    with tempfile.TemporaryDirectory() as folder:
        path = str(Path(folder) / "region.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.data.objects[name]
        assert obj.volumetric_gel.region_group == "Soft patch"
        np.testing.assert_allclose(coordinates(obj), half, atol=2e-6)
    print("PASS weighted open mesh region, upstream animation, modifier order, rewind and bake")


def attached_damping_test():
    # Coherent motion on one disconnected island must not bleed into another.
    tet = np.array(((0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (0., 0., 1.)))
    rest = np.concatenate((tet, tet + [2., 0., 0.]))
    gel = Gel(rest, np.arange(8).reshape(2, 4), [True, False, False, False] * 2,
              80., 3200., 22000., 7.5, .38)
    rigid = np.column_stack((-tet[:, 1], tet[:, 0], np.ones(4)))
    gel.v[:4] = rigid
    gel.v[4:] = (0., -.7, .3)
    original = gel.v.copy()
    gel.damp_strain_rate(1 / 30)
    np.testing.assert_allclose(gel.v, original, atol=1e-12)
    gel.v[3, 2] += 2.
    energy = np.sum(gel.mass[:4, None] * (gel.v[:4] - rigid) ** 2)
    gel.damp_strain_rate(1 / 30)
    assert np.sum(gel.mass[:4, None] * (gel.v[:4] - rigid) ** 2) < energy
    np.testing.assert_array_equal(gel.v[gel.pinned], original[gel.pinned])
    np.testing.assert_array_equal(gel.v[4:], original[4:])

    # A real pinned balloon should swing through its new equilibrium after a
    # short stroke, rather than spending the entire hold creeping up to it.
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.use_gravity = False
    bpy.ops.mesh.primitive_uv_sphere_add(segments=32, ring_count=16)
    obj = bpy.context.object
    rest = coordinates(obj)
    pin = obj.vertex_groups.new(name="Anchor")
    pinned, tip = rest[:, 0] < -.70, rest[:, 0] > .65
    pin.add(np.flatnonzero(pinned).tolist(), 1., 'REPLACE')
    target = bpy.data.objects.new("Stroke", None)
    bpy.context.scene.collection.objects.link(target)
    bpy.ops.object.volumetric_gel_edit(action='ADD')
    bpy.ops.object.volumetric_gel_preset(material='BALLOON')
    cfg = obj.volumetric_gel
    cfg.ground_mode, cfg.pin_group, cfg.pin_target = 'OFF', pin.name, target
    assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
    try:
        response = []
        for tick in range(90):
            target.location.y = min(1.15, 1.15 * (tick + 1) / 10)
            bpy.context.view_layer.update()
            gel_ui._live.step(bpy.context, 1 / 60)
            displacement = coordinates(obj)[:, 1] - rest[:, 1]
            np.testing.assert_allclose(displacement[pinned], target.location.y, atol=1e-5)
            response.append(displacement[tip].mean() - target.location.y)
        assert response[9] < -.1 and max(response[10:]) > .08
        assert abs(response[-1]) < max(response[10:]) * .85
    finally:
        gel_ui.stop_live()
    print("PASS attachment swing, tip overshoot, local damping and fixed vertices")


def live_motion_continuity_test():
    from mathutils import Matrix
    from _xblender_mesh_collision import MeshContact

    points = np.array([(0., 0., 0.), (.3, 0., 0.), (0., .3, 0.), (0., 0., .3)])
    rest = np.concatenate((points, points + [0., .6, 0.]))
    tets = np.array([[0, 1, 2, 3], [4, 5, 6, 7]])
    gel = Gel(rest, tets, [True, True, True, False] * 2, 1000., 10000., 60000., 2., .5)
    gel.x[[3, 7], 2] -= [.055, .028]
    gel.v[:] = np.random.default_rng(260).normal(0., .24, gel.x.shape)
    before, vel = gel.x.copy(), gel.v.copy()
    ratios = gel._volume_ratios()
    turn = np.array(Matrix.Rotation(2.1, 3, 'Z'))
    target = gel.x[gel.pinned] @ turn.T + [2., .6, 0.]
    sweep = gel_ui.LivePinSweep(gel, target, 1 / 60)
    rotation, _ = sweep.carry(gel, -1., None, {}, None, None)
    np.testing.assert_allclose(gel._volume_ratios(), ratios, atol=2e-6)
    np.testing.assert_allclose(gel.x - gel.x[0], (before - before[0]) @ rotation.T, atol=1e-8)
    mean = np.average(vel, axis=0, weights=gel.mass)
    np.testing.assert_allclose(gel.v, mean + (vel - mean) @ rotation.T, atol=1e-8)
    assert gel_ui.LivePinSweep(gel, target, 1 / 60).limit == 1.

    # The contact-free portion can close distance to a thin wall, never skip it.
    gel.x[:], gel.v[:] = before, vel
    wall = np.array([[1., -3., -3.], [1., 3., -3.], [1., 0., 3.]])
    mesh = MeshContact(wall, np.array([[0, 1, 2]], dtype=np.int32))
    mesh.update(wall, wall, .012)
    sweep = gel_ui.LivePinSweep(gel, gel.x[gel.pinned] + [4., 0., 0.], 1 / 60)
    assert sweep.carry(gel, -1., None, {1: mesh}, None, None) is not None
    assert .80 < gel.x[:, 0].max() <= .988 + 1e-8

    # A folded element must not reset an independent moving piece of tissue.
    gel.x[:], gel.v[:] = before, vel
    gel.x[3, 2] = -.12
    gel.relax_region(gel.strained_nodes())
    assert gel._volume_ratios().min() > .1
    np.testing.assert_array_equal(gel.x[4:], before[4:])
    np.testing.assert_array_equal(gel.v[4:], vel[4:])
    print("PASS moving-frame strain, momentum, thin wall and isolated region recovery")


def pose_mode_skin_test():
    from mathutils import Matrix

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    bpy.ops.object.armature_add()
    rig = bpy.context.object
    bone = rig.pose.bones[0]
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=.4)
    obj = bpy.context.object
    rest = coordinates(obj)
    arm = obj.modifiers.new("Armature", 'ARMATURE')
    arm.object = rig
    joint = obj.vertex_groups.new(name=bone.name)
    joint.add(list(range(len(rest))), 1., 'REPLACE')
    pin = obj.vertex_groups.new(name="Anchor")
    pinned = rest[:, 2] > .17
    pin.add(np.flatnonzero(pinned).tolist(), 1., 'REPLACE')
    edit = bpy.ops.object.volumetric_gel_edit
    edit(action='ADD')
    cfg = obj.volumetric_gel
    cfg.ground_mode = 'OFF'
    initial_frame = scene.frame_current

    def activate(ob):
        bpy.ops.object.select_all(action='DESELECT')
        ob.select_set(True)
        bpy.context.view_layer.objects.active = ob

    for region, anchor in (("", pin.name), ("", ""), (pin.name, "")):
        activate(obj)
        cfg.region_group, cfg.pin_group = region, anchor
        assert bpy.ops.object.volumetric_gel_live(running=True) == {'FINISHED'}
        live = gel_ui._live
        try:
            assert obj.modifiers[:] == [arm, live.mod]
            activate(rig)
            bpy.ops.object.mode_set(mode='POSE')
            # A manual translation and rotation without ever advancing scene time.
            bone.matrix = Matrix.Translation((.035, 0., 0.)) @ Matrix.Rotation(.065, 4, 'Z') @ bone.matrix
            skin = coordinates(live.source_obj)
            assert np.max(np.abs(skin - rest)) > .03
            live.step(bpy.context, 1 / 60)
            sample = coordinates(obj)
            if anchor:
                np.testing.assert_allclose(sample[pinned], skin[pinned], atol=1e-6)
            if region:
                np.testing.assert_allclose(sample[~pinned], skin[~pinned], atol=1e-6)
            assert np.linalg.norm(sample - skin, axis=1).max() > .001
            for _ in range(5):
                live.step(bpy.context, 1 / 60)
            assert np.max(np.abs(coordinates(obj) - sample)) > .0001
            assert scene.frame_current == initial_frame and rig.mode == 'POSE'

            if anchor:
                # Large clear-space moves must track the very first tick, with
                # continuing free motion instead of a queue of old attachment poses.
                for dx, angle in ((1.5, 0.), (-1.5, 0.), (.9, 2.8)):
                    bone.matrix = Matrix.Translation((dx, 0., 0.)) @ Matrix.Rotation(angle, 4, 'Z') @ bone.bone.matrix_local
                    bpy.context.view_layer.update()
                    live.step(bpy.context, 1 / 60)
                    skin = coordinates(live.source_obj)
                    deformed = coordinates(obj)
                    np.testing.assert_allclose(deformed[pinned], skin[pinned], atol=2e-6)
                    assert np.max(np.abs(deformed[~pinned] - skin[~pinned])) > .001
            # Reverse, rotate and push the anchor through the support plane.
            # Also check catch-up: a running timer on a frozen mesh is a failure.
            cfg.ground_mode, cfg.floor = 'ON', -.45
            for x, z, angle, ticks in ((1.1, 0., 1.6, 2), (-1.4, .25, -2.95, 2),
                                       (0., -1.1, .35, 45), (0., 0., 0., 100)):
                bone.matrix = Matrix.Translation((x, 0., z)) @ Matrix.Rotation(angle, 4, 'Z') @ bone.bone.matrix_local
                bpy.context.view_layer.update()
                for _ in range(ticks):
                    live.step(bpy.context, 1 / 60)
                    gel = live.sim.gel
                    assert gel._volume_ratios().min() > 0 and np.isfinite(gel.v).all()
            np.testing.assert_allclose(gel.x[gel.pinned], gel.rest[gel.pinned], atol=2e-5)
            if anchor:
                # Cross a free vertex through its opposite face. The next tick
                # must publish positive volumes and still accept another pose.
                tet = next(t for t in gel.tets if not gel.pinned[t].all())
                k = next(i for i in tet if not gel.pinned[i])
                a, b, c = gel.x[tet[tet != k]]
                normal = np.cross(b - a, c - a)
                normal /= np.linalg.norm(normal)
                gel.x[k] -= 1.8 * ((gel.x[k] - a) @ normal) * normal
                assert gel._volume_ratios().min() < 0.
                live.step(bpy.context, 1 / 60)
                assert gel._volume_ratios().min() > 0.
            recovered = gel.x[gel.pinned].copy()
            cfg.ground_mode = 'OFF'
            bone.matrix = Matrix.Translation((.015, 0., 0.)) @ bone.bone.matrix_local
            bpy.context.view_layer.update()
            live.step(bpy.context, 1 / 60)
            assert np.max(np.abs(live.sim.gel.x[gel.pinned] - recovered)) > .009
            assert gel_ui._live is live and scene.frame_current == initial_frame
        finally:
            gel_ui.stop_live()
            bone.matrix_basis = Matrix.Identity(4)
            bpy.ops.object.mode_set(mode='OBJECT')
            bpy.context.view_layer.update()

    activate(obj)
    cfg.region_group, cfg.pin_group = "", pin.name
    scene.frame_end = 10
    for frame, x in ((1, 0.), (5, .06)):
        bone.location.x = x
        bone.keyframe_insert(data_path='location', frame=frame)
    scene.frame_set(1)
    cfg.simulation_mode = 'TIMELINE'
    live = gel_ui._live
    scene.frame_set(7)
    for _ in range(100):
        live.tick()
        if live.displayed == (7, 0.):
            break
    assert live.displayed == (7, 0.)
    expected = coordinates(obj)
    skin = coordinates(live.source_obj)
    np.testing.assert_allclose(expected[pinned], skin[pinned], atol=1e-6)
    assert np.linalg.norm(expected - skin, axis=1).max() > .001
    assert edit(action='BAKE') == {'FINISHED'}
    assert obj.modifiers[:] == [arm, gel_ui.cache_modifier(obj)]
    np.testing.assert_allclose(coordinates(obj), expected, atol=2e-6)
    print("PASS paused Pose Mode, skinned volume pins, moving core, region and timeline bake")


def proxy_skin_binding_test():
    from mathutils import Matrix

    bpy.ops.wm.read_factory_settings(use_empty=True)
    ctx = bpy.context
    ctx.scene.use_gravity = False
    bpy.ops.object.armature_add()
    rig = ctx.object
    bone = rig.pose.bones[0]
    verts = [(-1, 0, 0), (0, 0, 0), (0, 1, 0), (-1, 1, 0),
             (0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)]
    mesh = bpy.data.meshes.new("Split seam")
    mesh.from_pydata(verts, [], [(0, 1, 2), (0, 2, 3), (4, 5, 6), (4, 6, 7)])
    obj = bpy.data.objects.new("Split seam", mesh)
    ctx.collection.objects.link(obj)
    collision = obj.modifiers.new("Collision", 'COLLISION')
    skin = obj.modifiers.new("Skin", 'ARMATURE')
    skin.object = rig
    influence = obj.vertex_groups.new(name=bone.name)
    influence.add(list(range(4, 8)), 1., 'REPLACE')
    assert gel_ui.follows_skin(obj)
    src = gel_ui.simulation_input(ctx, obj)
    try:
        assert [m.type for m in src.modifiers] == ['ARMATURE']
        bone.matrix = Matrix.Translation((.03, 0., 0.)) @ bone.matrix
        np.testing.assert_allclose(coordinates(src), coordinates(obj), atol=1e-7)
        np.testing.assert_allclose(coordinates(src)[4:, 0], np.array(verts)[4:, 0] + .03, atol=1e-6)
    finally:
        bpy.data.objects.remove(src, do_unlink=True)
    bone.matrix_basis = Matrix.Identity(4)
    region = obj.vertex_groups.new(name="Region")
    region.add(list(range(8)), 1., 'REPLACE')
    cfg = obj.volumetric_gel
    cfg.enabled, cfg.region_group, cfg.ground_mode = True, region.name, 'OFF'
    for proxy in ('BALANCED', 'FAST'):
        cfg.region_proxy = proxy
        ctx.view_layer.update()
        live = gel_ui.LiveGel(ctx, obj)
        try:
            assert list(obj.modifiers) == [collision, skin, live.mod]
            assert len(live.sim.region.ids) == 8
            bone.matrix = Matrix.Translation((-1., 0., 0.)) @ bone.matrix
            ctx.view_layer.update()
            live.step(ctx, 1 / 60)
            after_skin = coordinates(live.source_obj)
            np.testing.assert_allclose(live.sim.world, after_skin[live.sim.region.ids], atol=1e-6)
        finally:
            gel_ui.clean_live_data()
            bone.matrix_basis = Matrix.Identity(4)
            ctx.view_layer.update()
    # Identical skinning may be welded unless a shape key can open the seam.
    influence.add(list(range(4)), 1., 'REPLACE')
    weights = np.ones(len(verts))
    rest = np.asarray(verts, dtype=float)
    assert len(gel_ui.SurfaceRegion(obj, weights, None, rest).ids) == 6
    obj.shape_key_add(name="Basis")
    shape = obj.shape_key_add(name="Split")
    for i in range(4, 8):
        shape.data[i].co.x += .1
    assert len(gel_ui.SurfaceRegion(obj, weights, None, rest).ids) == 8
    print("PASS regional proxy seams, armature after Collision, and shape-key influences")


def proxy_pin_test():
    from mathutils import Matrix

    bpy.ops.wm.read_factory_settings(use_empty=True)
    ctx = bpy.context
    ctx.scene.use_gravity = False
    bpy.ops.object.armature_add()
    rig = ctx.object
    bone = rig.pose.bones[0]
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=.4)
    obj = ctx.object
    obj.parent, obj.parent_type, obj.parent_bone = rig, 'BONE', bone.name
    group = obj.vertex_groups.new(name="All")
    group.add(list(range(len(obj.data.vertices))), 1., 'REPLACE')
    cfg = obj.volumetric_gel
    cfg.region_group, cfg.ground_mode = group.name, 'OFF'
    for proxy in ('BALANCED', 'FAST'):
        cfg.region_proxy = proxy
        ctx.view_layer.update()
        sim = gel_ui.Simulation(ctx, obj, cfg)
        before = sim.world.mean(0)
        bone.matrix = Matrix.Translation((.1, 0., 0.)) @ bone.matrix
        ctx.view_layer.update()
        for _ in range(9):
            delta = sim.step(ctx, 1 / 60, interactive=True)
        visible = gel_ui.transform(sim.source + delta, obj.matrix_world)
        assert (visible.mean(0) - before)[0] > .05
    obj.parent = None
    ctx.view_layer.update()
    free = gel_ui.Simulation(ctx, obj, cfg)
    assert free.region is None and not free.gel.pinned.any()

    # The short edges straddle thin triangles, so a mixed pinned/free strip
    # exercises both proxy simplification and display-space interpolation.
    xs = [0., .02, .4, .42, .8, .82, 1.2, 1.22]
    verts = [(x, y * .45, .003 * math.sin(x * 7 + y)) for y in range(4) for x in xs]
    faces = []
    cols = len(xs)
    for y in range(3):
        for x in range(cols - 1):
            i = cols * y + x
            faces.extend(((i, i + 1, i + cols + 1), (i, i + cols + 1, i + cols)))
    mesh = bpy.data.meshes.new("Pinned strip")
    mesh.from_pydata(verts, [], faces)
    strip = bpy.data.objects.new("Pinned strip", mesh)
    ctx.collection.objects.link(strip)
    pins = np.repeat(np.arange(4) == 1, cols)
    rest = np.asarray(verts)
    patch = gel_ui.SurfaceRegion(strip, np.ones(len(verts)), pins, rest, 'FAST')
    assert len(patch.ids) < len(verts)
    offsets = np.ones((len(patch.ids), 3))
    # Each pinned vertex has its own prescribed target, as on a rotating rig.
    fixed = patch.ids[pins[patch.ids]]
    offsets[pins[patch.ids]] = rest[fixed] * .25
    delta = patch.display_offsets(offsets)
    output_pins = pins[patch.output_ids]
    np.testing.assert_allclose(delta[output_pins], rest[patch.output_ids[output_pins]] * .25)
    print("PASS bone-parented solid core and exact nodal targets on simplified pin boundaries")

    def proxy():
        return gel_ui.SurfaceRegion(strip, np.ones(len(verts)), None, rest, 'FAST')

    def added_edges(patch):
        authored = {tuple(sorted(e.vertices[:])) for e in mesh.edges}
        return {tuple(sorted(pair)) for pair in patch.ids[patch.edges]} - authored

    unskinned = proxy()
    a, b = min(added_edges(unskinned))
    strip.modifiers.new("Skin", 'ARMATURE').object = rig
    moving = strip.vertex_groups.new(name=bone.name)
    moving.add([int(a)], 1., 'REPLACE')
    # Moving a to b collapses the proposed edge while leaving every source
    # triangle nondegenerate. Never create this cross-joint edge.
    assert (a, b) not in added_edges(proxy())
    for i in range(len(verts)):
        moving.add([i], .25 + .5 * i / len(verts), 'REPLACE')
    assert len(proxy().ids) == len(unskinned.ids)

    strip.shape_key_add(name="Basis")
    shape = strip.shape_key_add(name="Fold")
    shape.data[int(a)].co = shape.data[int(b)].co
    posed = np.array([v.co[:] for v in shape.data])
    tri = posed[np.array(faces)]
    assert np.min(np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)) > 1e-6
    assert (a, b) not in added_edges(proxy())
    print("PASS proxy edge compatibility across bone motion, gradual weights and shape keys")


def proxy_boundary_ear_test():
    # The two patches have identical geometry, but only the weakly painted
    # cap is small enough to simplify at its local tolerance.
    bpy.ops.wm.read_factory_settings(use_empty=True)
    panel = np.array([(0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (-.30, 0., 0.)])
    rest = np.concatenate((panel, panel + (3., 0., 0.)))
    mesh = bpy.data.meshes.new("Boundary caps")
    mesh.from_pydata(rest.tolist(), [], [(0, 1, 2), (0, 2, 3), (4, 5, 6), (4, 6, 7)])
    obj = bpy.data.objects.new("Boundary caps", mesh)
    bpy.context.collection.objects.link(obj)
    weights = np.repeat((.05, 1.), 4)
    patch = gel_ui.SurfaceRegion(obj, weights, None, rest)
    np.testing.assert_array_equal(patch.ids, [0, 1, 2, 4, 5, 6, 7])
    # Reversing a collapse must still bind the ear to its own connected patch.
    offsets = np.broadcast_to([0., 1., 0.], (len(patch.ids), 3)).copy()
    offsets[patch.ids >= 4] *= -1
    np.testing.assert_allclose(patch.display_offsets(offsets)[:, 1], np.r_[[.05] * 4, [-1.] * 4])
    half = gel_ui.SurfaceRegion(obj, weights * .5, None, rest)
    np.testing.assert_array_equal(half.ids, patch.ids)
    np.testing.assert_array_equal(half.faces, patch.faces)
    np.testing.assert_allclose(half.display_offsets(offsets), .5 * patch.display_offsets(offsets))
    obj.shape_key_add(name="Basis")
    key = obj.shape_key_add(name="Extend cap")
    key.data[3].co.x = -2.
    assert 3 in gel_ui.SurfaceRegion(obj, weights, None, rest).ids
    print("PASS weighted proxy detail and shape-compatible open boundary collapse")


if __name__ == "__main__":
    regional_contact_stability_test()
    proxy_boundary_ear_test()
    proxy_skin_binding_test()
    proxy_pin_test()
    material_test()
    regional_soft_body_test()
    live_motion_continuity_test()
    attached_damping_test()
    pose_mode_skin_test()
    triangle_contact_test()
    native_kernel_test()
    thin_shell_sweep_test()
    subframe_collider_test()
    native_scene_timeline_test()
    bake_test()
    inclined_plane_test()
    animated_pin_test()
    balloon_skin_test()
    live_test()
    hard_rubber_lift_test()
    aggressive_grab_test()
    fast_collider_test()
    press_and_bulge_test()
    print("PASS volumetric gel material, contact, bake, live clock, grab, presets and reload")
