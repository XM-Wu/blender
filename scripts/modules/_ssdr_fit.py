# SPDX-License-Identifier: GPL-2.0-or-later
"""Fit sparse linear blend skinning to a constant-topology mesh sequence."""

import heapq

import numpy as np


def _neighborhoods(rest, edges, count):
    """Farthest-point seeds by surface distance keep adjacent folds independent."""
    neighbors = [[] for _ in rest]
    for a, b in edges:
        length = max(np.linalg.norm(rest[a] - rest[b]), 1e-10)
        neighbors[a].append((b, length))
        neighbors[b].append((a, length))
    distances = []
    nearest = np.full(len(rest), np.inf)
    for _ in range(count):
        seed = int(nearest.argmax())
        distance = np.full(len(rest), np.inf)
        distance[seed] = 0.
        queue = [(0., seed)]
        while queue:
            cost, a = heapq.heappop(queue)
            if cost > distance[a]:
                continue
            for b, length in neighbors[a]:
                total = cost + length
                if total < distance[b]:
                    distance[b] = total
                    heapq.heappush(queue, (total, b))
        distances.append(distance)
        nearest = np.minimum(nearest, distance)
        yield "Placing bones", len(distances) / count
    if not np.isfinite(nearest).all():
        raise ValueError("Use at least one bone per disconnected mesh component")
    distances = np.array(distances).T
    candidates = np.argsort(distances, axis=1, kind='stable')[:, :min(8, count)]
    d = np.take_along_axis(distances, candidates, axis=1)
    # A compact Gaussian initialization followed by simplex-constrained fitting.
    close = d[:, :min(4, count)]
    radius = np.maximum(np.where(np.isfinite(close), close, 0.).max(1), 1e-10)
    weights = np.exp(-3 * (close / radius[:, None]) ** 2)
    weights /= weights.sum(axis=1, keepdims=True)
    full = np.zeros((len(rest), count))
    np.put_along_axis(full, candidates[:, :close.shape[1]], weights, axis=1)
    return candidates, np.isfinite(d), full


def _rigid(rest, target, weights):
    """Solve proper rotations and translations for all frames of one bone."""
    weights = weights / weights.sum()
    origin = weights @ rest
    center = np.einsum('v,fvc->fc', weights, target)
    cov = np.einsum('vi,fvj->fij', (rest - origin) * weights[:, None], target - center[:, None])
    u, _, vt = np.linalg.svd(cov)
    u[:, :, -1] *= np.linalg.det(u @ vt)[:, None]
    rotation = (u @ vt).transpose(0, 2, 1)
    return rotation, center - rotation @ origin


def _simplex(values, allowed):
    ordered = np.sort(np.where(allowed, values, -np.inf), axis=1)[:, ::-1]
    # The largest prefix threshold projects onto nonnegative unit-sum weights.
    threshold = ((np.cumsum(ordered, axis=1) - 1.) / np.arange(1, ordered.shape[1] + 1)).max(axis=1)
    return np.where(allowed, np.maximum(values - threshold[:, None], 0.), 0.)


def _weight_step(rest, target, rotations, translations, candidates, allowed, weights):
    # Keep memory bounded for detailed cloth meshes. Center the residuals to
    # avoid conditioning the fit on the scene origin rather than deformation.
    for first in range(0, len(rest), 128):
        sl = slice(first, first + 128)
        idx = candidates[sl]
        delta = (np.einsum('fvkij,vj->fvki', rotations[:, idx], rest[sl])
                 + translations[:, idx] - target[:, sl, None])
        gram = np.einsum('fvki,fvli->vkl', delta, delta)
        step = 1. / np.maximum(np.abs(gram).sum(axis=2).max(axis=1), 1e-20)
        old = np.take_along_axis(weights[sl], idx, axis=1)
        w = old.copy()
        active = allowed[sl].copy()
        for iteration in range(48):
            if iteration == 24:
                best = np.argsort(-w, axis=1, kind='stable')[:, :4]
                active[:] = False
                np.put_along_axis(active, best, True, axis=1)
                active &= allowed[sl]
                w = _simplex(w, active)
            grad = np.einsum('vij,vj->vi', gram, w)
            w = _simplex(w - step[:, None] * grad, active)
        def error(x):
            return np.einsum('vi,vij,vj->v', x, gram, x)
        w = np.where((error(w) <= error(old))[:, None], w, old)
        np.put_along_axis(weights[sl], idx, w, axis=1)
        yield min(first + 128, len(rest)) / len(rest)


def fit_transforms_steps(rest, weights, positions, passes=4):
    """Fit per-frame bone transforms for a fixed skin. The bones and weights stay
    unchanged, so a new clip can be added without changing the exported skeleton."""
    target = np.asarray(positions, dtype=np.float64)
    rest = np.asarray(rest, dtype=np.float64)
    if target.ndim != 3 or target.shape[1:] != rest.shape or not np.isfinite(target).all():
        raise ValueError("The sampled clip does not match the skin's vertices")
    bone_count = weights.shape[1]
    rotations = np.empty((len(target), bone_count, 3, 3))
    translations = np.empty((len(target), bone_count, 3))
    prediction = np.zeros_like(target)
    bones = [np.flatnonzero(weights[:, b] > 1e-12) for b in range(bone_count)]
    for iteration in range(passes):
        for b, verts in enumerate(bones):
            if not len(verts):
                rotations[:, b], translations[:, b] = np.eye(3), 0.
                continue
            w = weights[verts, b]
            desired = target[:, verts]
            if iteration:
                previous = rest[verts] @ rotations[:, b].transpose(0, 2, 1) + translations[:, b, None]
                prediction[:, verts] -= previous * w[:, None]
                desired = (desired - prediction[:, verts]) / w[:, None]
            r, t = _rigid(rest[verts], desired, w * w)
            rotations[:, b], translations[:, b] = r, t
            prediction[:, verts] += (rest[verts] @ r.transpose(0, 2, 1) + t[:, None]) * w[:, None]
            if b % 16 == 0:
                yield "Fitting animation", (iteration + b / bone_count) / passes
    return (rotations, translations), np.linalg.norm(prediction - target, axis=2)


def fit_steps(positions, edges, bone_count=96, iterations=16, rest=None):
    """Yield stage progress and return the fit plus per-sample vertex distances.
    By default the first sample is the bind shape; pass rest to share one across clips."""
    target = np.asarray(positions, dtype=np.float64)
    if target.ndim != 3 or target.shape[2] != 3 or not np.isfinite(target).all():
        raise ValueError("Expected finite positions with shape (frames, vertices, 3)")
    if not 1 <= bone_count <= target.shape[1] or iterations < 1 or len(target) < 2:
        raise ValueError("Check the bone count, iteration count and frame range")
    rest = target[0] if rest is None else np.asarray(rest, dtype=np.float64)
    candidates, allowed, weights = yield from _neighborhoods(rest, edges, bone_count)
    rotations = np.empty((len(target), bone_count, 3, 3))
    translations = np.empty((len(target), bone_count, 3))
    prediction = np.zeros_like(target)
    for iteration in range(iterations + 1):
        if iteration:
            for fraction in _weight_step(rest, target, rotations, translations, candidates, allowed, weights):
                yield "Fitting animation", (iteration - 1 + .7 * fraction) / iterations
            prediction.fill(0.)
            for b in range(bone_count):
                verts = np.flatnonzero(weights[:, b])
                moved = rest[verts] @ rotations[:, b].transpose(0, 2, 1) + translations[:, b, None]
                prediction[:, verts] += moved * weights[verts, b, None]
        for b in range(bone_count):
            verts = np.flatnonzero(weights[:, b] > 1e-12)
            if not len(verts):
                if not iteration:
                    rotations[:, b] = np.eye(3)
                    translations[:, b] = 0.
                continue
            w = weights[verts, b]
            desired = target[:, verts]
            if iteration:
                previous = rest[verts] @ rotations[:, b].transpose(0, 2, 1) + translations[:, b, None]
                prediction[:, verts] -= previous * w[:, None]
                desired = (desired - prediction[:, verts]) / w[:, None]
            r, t = _rigid(rest[verts], desired, w * w)
            rotations[:, b], translations[:, b] = r, t
            moved = rest[verts] @ r.transpose(0, 2, 1) + t[:, None]
            prediction[:, verts] += moved * w[:, None]
            if b % 16 == 0:
                if iteration:
                    yield "Fitting animation", (iteration - .3 + .3 * b / bone_count) / iterations
                else:
                    yield "Initializing transforms", b / bone_count
    pivots = weights.T @ rest / np.maximum(weights.sum(axis=0)[:, None], 1e-20)
    return (pivots, weights, rotations, translations), np.linalg.norm(prediction - target, axis=2)


def finish_steps(steps):
    """Run the same incremental operation for scripts and background Blender."""
    while True:
        try:
            next(steps)
        except StopIteration as done:
            return done.value


def fit(positions, edges, bone_count=96, iterations=16):
    solution, _ = finish_steps(fit_steps(positions, edges, bone_count, iterations))
    return solution
