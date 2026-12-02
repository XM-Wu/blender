# SPDX-License-Identifier: GPL-2.0-or-later
"""Compare native regional stepping and displayed volume recovery with the NumPy solver."""

import numpy as np

from _xblender_gel import Gel
from _xblender_gel_native import live_kernels
from _xblender_soft_body_region import SurfaceRegion


def patch(pinned_surface=False, damping=2.0, mixed_orientation=False):
    faces = np.array([[0, 1, 2], [1, 3, 2]])
    if mixed_orientation:
        faces[1] = faces[1, ::-1]
    surface = np.array([[0, 0, 0], [.03, 0, 0], [0, .03, 0], [.03, .03, 0]])
    apex = surface[faces].mean(axis=1) - [0, 0, .009]
    rest = np.concatenate((surface, apex))
    tets = np.column_stack((np.arange(4, 6), faces))
    pins = [True, pinned_surface, pinned_surface, pinned_surface, True, True]
    return Gel(rest, tets, pins, 1000., 1800., 22000., damping, .5, faces)


def compare_steps(*, pinned_surface=False, damping=2.0, mixed_orientation=False):
    ref, fast = (patch(pinned_surface, damping, mixed_orientation) for _ in range(2))
    fast.kernels = live_kernels(fast)
    rng = np.random.default_rng(42)
    ref.v[:] = rng.normal(0, .005, ref.v.shape)
    fast.v[:] = ref.v
    acceleration = rng.normal(0, 1., ref.v.shape)
    for k in range(7):
        target = ref.rest[ref.pinned] + [.0008 * np.sin(k), 0, .0001 * k]
        if pinned_surface and k == 6:
            # The prescribed apexes cross the surface. The insoluble trial must
            # resume from its last accepted state, then use the usual retry.
            target[-2:, 2] = .02
        accepted = [gel.advance_live_region(1 / 60, acceleration, target, None) for gel in (ref, fast)]
        assert accepted[0] == accepted[1]
        np.testing.assert_allclose(fast.x, ref.x, rtol=1e-10, atol=1e-11)
        np.testing.assert_allclose(fast.v, ref.v, rtol=1e-9, atol=1e-10)
    if pinned_surface:
        assert accepted[0] < 1


def compare_retention():
    ref, fast = patch(), patch()
    fast.kernels = live_kernels(fast)
    region = SurfaceRegion.__new__(SurfaceRegion)
    region.faces, region.ids = ref.contact_faces, np.arange(4)
    for mask in ([True, True], [False, True], [False, False]):
        region.open_faces = np.array(mask)
        positions = ref.rest[:4].copy()
        positions[1:, 2] -= [.004, .002, .006]
        actual = positions.copy()
        assert region.retain_surface(positions, ref, .98) == region.retain_surface(actual, fast, .98)
        np.testing.assert_allclose(actual, positions, rtol=1e-10, atol=1e-12)
        np.testing.assert_array_equal(actual[0], ref.rest[0])


def check_rejected_trial():
    # All-prescribed nodes cannot escape a collapsing target. Arrange the first
    # rejected step on either side of the native double-buffer swap, and inspect
    # the state handed back to the reference solver for that step.
    steps, dt = 8, .0001
    for accepted in (1, 2):
        gel = patch(pinned_surface=True, damping=0.)
        gel.kernels = live_kernels(gel)
        start = gel.x.copy()
        motion = np.zeros_like(start)
        motion[-2:, 2] = .009 * .95 * steps / (accepted + 1)
        velocity = motion / (steps * dt)
        pending = gel.kernels.region_steps(gel, np.zeros_like(start), np.arange(len(start)),
                                           start, motion, velocity, steps, dt, 1., 0, True)
        assert next(pending) == accepted
        np.testing.assert_allclose(gel.x, start + motion * (accepted / steps), atol=1e-14)
        np.testing.assert_array_equal(gel.v, velocity)


def compare_grab_and_release():
    ref, fast = patch(), patch()
    fast.kernels = live_kernels(fast)
    ids = np.array([0, 1, 3], dtype=np.int32)
    weight = np.array([.4, 1., .15])
    gravity = np.broadcast_to([.2, 0., -9.81], ref.x.shape)
    for frame in range(12):
        targets = ref.rest[ref.pinned] + [.0002 * frame, 0., 0.]
        goal = ref.rest[ids] + [.001, .0001 * frame, .003]
        grab = (ids, goal, weight) if frame < 7 else None
        dt = (1 + frame % 3) / 60
        accepted = [gel.advance_live_region(dt, gravity, targets, grab) for gel in (ref, fast)]
        assert accepted == [1., 1.]
        np.testing.assert_allclose(fast.x, ref.x, rtol=1e-9, atol=1e-11)
        np.testing.assert_allclose(fast.v, ref.v, rtol=1e-8, atol=1e-10)
        np.testing.assert_allclose(fast.x[fast.pinned], targets, atol=1e-12)


def compare_rest_update():
    reused = patch()
    reused.kernels = live_kernels(reused)
    buffers = tuple(array.ctypes.data for array in reused.kernels.storage)
    rest = reused.rest.copy()
    rest[2] += [-.001, .002, .004]
    rest[4:] += [.001, -.0005, .0015]
    material = (970., 2400., 30000., .8, .4)
    reused.set_rest_geometry(rest, *material)
    assert tuple(array.ctypes.data for array in reused.kernels.storage) == buffers
    fresh = Gel(rest, reused.tets, reused.pinned, *material, reused.contact_faces)
    for field in ('inverse', 'orientation', 'volume', 'mass', 'inverse_mass', 'stable_dt'):
        np.testing.assert_allclose(getattr(reused, field), getattr(fresh, field))
    for gel in (reused, fresh):
        gel.x[:] = rest
        gel.x[1] += [.0006, -.002, .0004]
        gel.v[3] = [.02, .01, -.03]
    acceleration = np.broadcast_to([0., 0., -9.81], rest.shape)
    for i in range(5):
        target = rest[fresh.pinned] + [0, -.0002 * i, .0004 * i]
        for gel in (reused, fresh):
            gel.advance(1 / 60, acceleration, -np.inf, None, None, 0., target)
        np.testing.assert_allclose(reused.x, fresh.x, rtol=1e-10, atol=1e-11)
        np.testing.assert_allclose(reused.v, fresh.v, rtol=1e-9, atol=1e-10)


if __name__ == "__main__":
    kernels = live_kernels(patch())
    if kernels is not None:
        assert hasattr(kernels.lib, 'gel_region_steps_v1')
        assert hasattr(kernels.lib, 'gel_region_steps_v2')
        assert hasattr(kernels.lib, 'gel_retain_surface_v1')
        compare_steps()
        compare_steps(damping=0., mixed_orientation=True)
        compare_steps(pinned_surface=True)
        compare_grab_and_release()
        check_rejected_trial()
        compare_retention()
        compare_rest_update()
        print("PASS regional native integration, pin motion, retry, volume recovery and rest update")
