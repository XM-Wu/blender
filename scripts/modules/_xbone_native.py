# SPDX-License-Identifier: GPL-2.0-or-later
"""Optional packed kernels for XBone preview constraints."""

import ctypes as ct
from functools import lru_cache
from pathlib import Path
import sys

import numpy as np
from mathutils import Vector


@lru_cache(maxsize=1)
def _library():
    suffix = '.dll' if sys.platform == 'win32' else '.dylib' if sys.platform == 'darwin' else '.so'
    try:
        return ct.CDLL(str(Path(__file__).with_name('xblender_xbone_kernels' + suffix)))
    except OSError:
        return None


@lru_cache(maxsize=1)
def chain_kernel():
    fn = getattr(_library(), 'xbone_chain_step_v4', None)
    if fn is None:
        return None
    array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags=('C_CONTIGUOUS', 'ALIGNED'))
    fn.argtypes = [ct.c_int, array, array, array, array, array, array, ct.c_int, ct.c_double,
                   ct.c_int, ct.c_int, ct.c_double, ct.c_double, ct.c_int, ct.c_double, ct.c_double]
    fn.restype = None
    return fn


def pack_capsules(colliders):
    return np.array([(*c[0], *c[1], c[2], c[-1]) for c in colliders], dtype=np.float64).reshape(-1, 8)


@lru_cache(maxsize=1)
def fork_kernel():
    fn = getattr(_library(), 'xbone_fork_step_v2', None)
    if fn:
        array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags=('C_CONTIGUOUS', 'ALIGNED'))
        indices = np.ctypeslib.ndpointer(dtype=np.int32, ndim=1, flags='C_CONTIGUOUS')
        fn.argtypes = [ct.c_int, indices, array, array, array, array, array, array, ct.c_int, ct.c_double, ct.c_int, ct.c_int,
                       ct.c_double, ct.c_double, ct.c_int]
        fn.restype = ct.c_int
    return fn


@lru_cache(maxsize=1)
def lateral_kernel():
    fn = getattr(_library(), 'xbone_lateral_step_v3', None)
    if fn:
        array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags=('C_CONTIGUOUS', 'ALIGNED'))
        offsets = np.ctypeslib.ndpointer(dtype=np.int32, ndim=1, flags='C_CONTIGUOUS')
        indices = np.ctypeslib.ndpointer(dtype=np.int32, ndim=2, flags='C_CONTIGUOUS')
        fn.argtypes = [ct.c_int, ct.c_int, offsets, array, array, array, array, array,
                       array, array, ct.c_int, ct.c_int, ct.c_int, ct.c_double, ct.c_int,
                       ct.c_int, indices, array, ct.c_double]
        fn.restype = ct.c_int
    return fn


def advance_lateral(inputs, edges, rest, factor, substeps, passes, dt, frames):
    offsets = np.cumsum([0] + [len(s.pose) for s in inputs], dtype=np.int32)
    pose = np.concatenate([np.asarray(s.pose, dtype=np.float64) for s in inputs])
    x = np.concatenate([np.asarray(s.chain.positions, dtype=np.float64) for s in inputs])
    prev = np.concatenate([np.asarray(s.chain.previous, dtype=np.float64) for s in inputs])
    params = np.asarray([v if v is not None else (0.,) * 5 for s in inputs for v in s.values], dtype=np.float64)
    meta = np.asarray([(s.gravity.z, s.chain.previous_dt, *(s.elastic or (1., 1.))) for s in inputs], dtype=np.float64)
    caps = inputs[0].packed
    old = inputs[0].prior_packed
    if (any(len(s.pose) != len(s.chain.positions) or len(s.pose) != len(s.chain.previous) or
            len(s.pose) != len(s.values) for s in inputs) or pose.shape != (offsets[-1], 3) or
            x.shape != pose.shape or prev.shape != pose.shape or params.shape != (len(x), 5) or
            caps.shape[1:] != (8,) or (old is not None and old.shape != caps.shape) or
            edges.shape[1:] != (4,) or rest.shape != (len(edges), 3)):
        raise ValueError("Invalid XBone lateral constraint buffers")
    if not lateral_kernel()(len(inputs), len(x), offsets, pose, x, prev, params, meta,
                            caps if old is None else old, caps, len(caps), substeps, passes, dt,
                            frames, len(edges), edges, rest, factor):
        raise ValueError("Invalid XBone lateral constraint indices")
    for s, first, end in zip(inputs, offsets[:-1], offsets[1:]):
        s.chain.positions = [Vector(row) for row in x[first:end]]
        s.chain.previous = [Vector(row) for row in prev[first:end]]
        s.chain.previous_dt = dt


def advance(state, pose, values, capsules, gravity_z, substeps, passes, dt, frames, previous_capsules, elastic=None):
    p, x, prev, params = (np.ascontiguousarray(item, dtype=np.float64)
                          for item in (pose, state.positions, state.previous, values[1:]))
    count = len(p)
    if (count < 2 or len(state.parents) != count or p.shape != (count, 3) or x.shape != p.shape or prev.shape != p.shape or
            params.shape != (count - 1, 5) or capsules.shape[1:] != (8,) or previous_capsules.shape != capsules.shape):
        raise ValueError("Invalid XBone chain buffers")
    if state.is_linear:
        chain_kernel()(count, p, x, prev, params, previous_capsules, capsules, len(capsules), gravity_z, substeps,
                       passes, dt, state.previous_dt, frames, *(elastic or (1., 1.)))
    else:
        parents = np.asarray(state.parents, dtype=np.int32)
        if not fork_kernel()(count, parents, p, x, prev, params, previous_capsules, capsules, len(capsules), gravity_z, substeps, passes, dt,
                             state.previous_dt, frames):
            raise ValueError("Invalid XBone fork topology")
    state.positions = [Vector(row) for row in x]
    state.previous = [Vector(row) for row in prev]
    state.previous_dt = dt
