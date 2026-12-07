# SPDX-License-Identifier: GPL-2.0-or-later
"""XBone attachment geometry and finite bone-link contacts in world space."""

import numpy as np
from mathutils import Quaternion, Vector

CLOTH_CAPSULE = "_xcloth_capsule"

def cloth_selection(owner):
    if owner and owner.type == 'MESH' and "_xblender_proxy_cloth" not in owner:
        if CLOTH_CAPSULE in owner:
            return owner.proxy_cloth_capsule
        if owner.proxy_cloth.enabled:
            index = owner.proxy_cloth.capsule_index
            if 0 <= index < len(owner.proxy_cloth_capsules):
                return owner.proxy_cloth_capsules[index]
    return None


def attachment(rig, col, *, bone_name=None):
    name = col.bone if bone_name is None else bone_name
    if rig.type == 'MESH':
        armature = rig.proxy_cloth.capsule_armature
        if not name and (CLOTH_CAPSULE in rig or not armature):
            matrix = rig.matrix_world
            axis = (0, 0, 1) if CLOTH_CAPSULE in rig else (0, 1, 0)
            return matrix, matrix.to_quaternion() @ Vector(axis), rig.get(CLOTH_CAPSULE, .2)
        rig = armature
        if rig is None:
            return None
    bones = rig.data.edit_bones if rig.mode == 'EDIT' else rig.pose.bones
    joint = bones.get(name)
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


def capsule_direction(matrix, axis, col):
    basis = matrix.to_quaternion()
    turn = Quaternion(col.axis_rotation).normalized()
    return basis @ (turn @ (basis.inverted() @ axis))


def capsule(rig, col):
    frame = attachment(rig, col)
    if frame is None:
        return None
    matrix, axis, length = frame
    a = matrix @ Vector(col.offset)
    if col.shape == 'SPHERE':
        return a, a, col.radius
    direction = capsule_direction(matrix, axis, col)
    shape = a, a + direction * col.get("cylinder_height", length), col.radius
    return (*shape, col.end_radius) if col.separate_radii else shape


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
    result = []
    for old, new in zip(previous, current):
        shape = (old[0].lerp(new[0], fraction), old[1].lerp(new[1], fraction),
                 old[2] + (new[2] - old[2]) * fraction)
        if len(old) == 4 or len(new) == 4:
            shape += (old[-1] + (new[-1] - old[-1]) * fraction,)
        result.append(shape)
    return result


def tapered_contact(edge, delta, axis, radius, growth):
    """Minimize squared link-to-ball distance minus squared radius on the two finite segments."""
    uu, uv, uw = edge.length_squared, edge.dot(axis), edge.dot(delta)
    if uu == 0.:
        return 0., delta, 0.
    vv, vw = axis.length_squared - growth * growth, axis.dot(delta) + radius * growth
    candidates = [0., 1.]
    if vv > 0:
        candidates.extend((vw / vv, (vw + uv) / vv))
        det = uu * vv - uv * uv
        if det > 1e-12 * uu * vv:
            candidates.append((uu * vw - uv * uw) / det)
    best = float('inf')
    for t in candidates:
        if not 0 <= t <= 1:
            continue
        s = max(0., min(1., (uv * t - uw) / uu))
        normal = delta + s * edge - t * axis
        r = radius + t * growth
        score = normal.length_squared - r * r
        if score < best:
            best, contact = score, (s, normal, r - normal.length)
    return contact


def set_height(col, value):
    """Resize about the midpoint in world space. None restores automatic joint distance."""
    frame = attachment(col.id_data, col) if col.shape == 'CAPSULE' else None
    if frame:
        matrix, axis, joint_distance = frame
        old = col.get("cylinder_height", joint_distance)
        new = joint_distance if value is None else max(0., value)
        if new != old:
            delta = capsule_direction(matrix, axis, col) * ((old - new) * .5)
            col.offset = Vector(col.offset) + matrix.to_3x3().inverted_safe() @ delta
    if value is None:
        if "cylinder_height" in col:
            del col["cylinder_height"]
    else:
        col["cylinder_height"] = max(0., value)


def capsule_reference_rotation(basis, axis):
    # A chosen end bone can give the unrotated capsule a different axis from the attachment's Y.
    return Vector((0, 1, 0)).rotation_difference(basis.inverted() @ axis)


def rebind_bone(col, new_name, old_name, _is_set):
    """RNA set transform: re-express the current world placement in the new bone frame."""
    if new_name == old_name:
        return new_name
    rig = col.id_data
    pending_key = "_unbound_world_pose"
    old = attachment(rig, col, bone_name=old_name) if old_name else None
    if old:
        matrix, axis, length = old
        start = matrix @ Vector(col.offset)
        basis = matrix.to_quaternion()
        rotation = basis @ Quaternion(col.axis_rotation).normalized() @ capsule_reference_rotation(basis, axis)
        height = col.get("cylinder_height", length)
    elif pending_key in col:
        saved = col[pending_key]
        start, rotation = Vector(saved[:3]), Quaternion(saved[3:7])
        height = col.get("cylinder_height", saved[7])
    else:
        return new_name  # Initial assignment takes its placement from the attachment.

    new = attachment(rig, col, bone_name=new_name) if new_name else None
    if new is None:
        col[pending_key] = [*start, *rotation, height]
        return new_name
    matrix, axis, length = new
    try:
        inverse = matrix.inverted()
    except ValueError:
        return old_name  # A singular attachment cannot represent an arbitrary world position.
    col.offset = inverse @ start
    if col.shape == 'CAPSULE':
        basis = matrix.to_quaternion()
        reference = capsule_reference_rotation(basis, axis)
        col.axis_rotation = (basis.inverted() @ rotation @ reference.inverted()).normalized()
        if "cylinder_height" not in col and abs(length - height) > 1e-7 * max(length, height):
            col["cylinder_height"] = height
    if pending_key in col:
        del col[pending_key]
    return new_name


def store_capsule(rig, col, start, end, radius, original_height, *, rotation=None):
    matrix, axis, _ = attachment(rig, col)
    col.offset = matrix.inverted_safe() @ start
    segment = end - start
    if rotation is not None and col.shape == 'CAPSULE':
        basis = matrix.to_quaternion()
        reference = capsule_reference_rotation(basis, axis)
        col.axis_rotation = (basis.inverted() @ rotation @ reference.inverted()).normalized()
    elif segment.length > 1e-8:
        inv = matrix.to_quaternion().inverted()
        col.axis_rotation = (inv @ axis).rotation_difference(inv @ segment.normalized())
    if abs(segment.length - original_height) > 1e-6 * max(1., original_height):
        # The caller already supplied both endpoints, including the new start offset.
        col["cylinder_height"] = segment.length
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
