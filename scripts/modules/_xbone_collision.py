# SPDX-License-Identifier: GPL-2.0-or-later
"""XBone attachment geometry and finite bone-link contacts in world space."""

import numpy as np
from mathutils import Quaternion, Vector


def attachment(rig, col):
    bones = rig.data.edit_bones if rig.mode == 'EDIT' else rig.pose.bones
    joint = bones.get(col.bone)
    if joint is None:
        return None
    matrix = rig.matrix_world @ joint.matrix
    end = bones.get(col.end) if col.end else None
    if col.shape == 'CAPSULE' and col.end and end is None:
        return None
    segment = rig.matrix_world @ (end.head if end else joint.tail) - matrix.translation
    length = segment.length
    axis = segment.normalized() if length else matrix.to_quaternion() @ Vector((0, 1, 0))
    return matrix, axis, length


def capsule(rig, col):
    frame = attachment(rig, col)
    if frame is None:
        return None
    matrix, axis, length = frame
    a = matrix @ Vector(col.offset)
    if col.shape == 'SPHERE':
        return a, a, col.radius
    basis = matrix.to_quaternion()
    turn = Quaternion(col.axis_rotation).normalized()
    direction = basis @ (turn @ (basis.inverted() @ axis))
    return a, a + direction * col.get("cylinder_height", length), col.radius


def cylinder_height(col):
    if "cylinder_height" in col:
        return col["cylinder_height"]
    frame = attachment(col.id_data, col)
    return frame[2] if frame else 0.


def interpolate_capsules(previous, current, fraction):
    if previous is None or previous is current or fraction >= 1.:
        return current
    if fraction <= 0.:
        return previous
    return [(a0.lerp(a, fraction), b0.lerp(b, fraction), r0 + (r - r0) * fraction)
            for (a0, b0, r0), (a, b, r) in zip(previous, current)]


def set_height(col, value):
    col["cylinder_height"] = max(0., value)


def store_capsule(rig, col, start, end, radius, original_height):
    matrix, axis, _ = attachment(rig, col)
    col.offset = matrix.inverted_safe() @ start
    segment = end - start
    if segment.length > 1e-8:
        inv = matrix.to_quaternion().inverted()
        col.axis_rotation = (inv @ axis).rotation_difference(inv @ segment.normalized())
    if abs(segment.length - original_height) > 1e-6 * max(1., original_height):
        col.height = segment.length
    col.radius = radius


def mesh_contact_planes(meshes, old, predicted, parents, lengths, values, t0, t1, seconds):
    """Sweep link samples with the moving mesh and test the full shaft against its final pose."""
    planes = [[] for _ in parents]
    previous = np.asarray(old, dtype=np.float64)
    current = np.asarray(predicted, dtype=np.float64)
    links = np.arange(1, len(parents))
    parent = np.asarray(parents)[1:]
    radii = np.array([v[4] for v in values[1:]])
    lo = np.minimum(previous.min(axis=0), current.min(axis=0))
    hi = np.maximum(previous.max(axis=0), current.max(axis=0))
    for mesh in meshes:
        if (hi < mesh.tree.low[1]).any() or (lo > mesh.tree.high[1]).any():
            continue
        for radius in np.unique(radii):
            mask = radii == radius
            js, ps = links[mask], parent[mask]
            margin = mesh.surface_margin + radius
            counts = np.clip(np.ceil(np.asarray(lengths)[js] / (2 * margin)), 2, 32).astype(int)
            ts = np.concatenate([np.arange(1, n + 1) / n for n in counts])
            ids, bases = np.repeat(js, counts), np.repeat(ps, counts)
            starts = previous[bases] + ts[:, None] * (previous[ids] - previous[bases])
            ends = current[bases] + ts[:, None] * (current[ids] - current[bases])
            # The second query catches a finite face crossing between samples,
            # even for long links with both endpoints outside a thin obstacle.
            for indices, fractions, a, b, begin in (
                    (ids, ts, starts, ends, t0), (js, np.ones(len(js)), current[ps], current[js], t1)):
                out = b.copy()
                mesh.project(a, out, None, np.ones(len(a), dtype=bool), begin, t1, seconds, 0., margin)
                delta = out - b
                for i in np.flatnonzero(np.einsum("ij,ij->i", delta, delta) > 1e-14):
                    planes[indices[i]].append((fractions[i], Vector(out[i]), Vector(delta[i]).normalized()))
    return planes
