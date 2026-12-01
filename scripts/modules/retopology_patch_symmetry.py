# SPDX-License-Identifier: GPL-2.0-or-later
"""Half-space constraints for an editable Patch on a native Mirror cage.

Signed distances and merge thresholds follow the Mirror object's coordinate
system. Only the editable mesh and the persisted drawing choose a side; the
evaluated mesh already contains both halves.
"""
from itertools import chain

import numpy as np
from mathutils import Matrix, Vector
from mathutils.geometry import intersect_line_line_2d


class AxisPlane:
    def __init__(self, forward, inverse, axis, sign, tolerance):
        self.forward = forward
        self.inverse = inverse
        self.axis = axis
        self.sign = sign
        self.tolerance = tolerance
        row = forward[axis]
        n = Vector(row[:3])
        self.epsilon = tolerance / n.length
        self.normal = n.normalized() * sign
        self.origin = inverse.translation.copy()
        self.row = row.copy()

    def distance(self, co):
        row = self.row
        return self.sign * (row[0] * co[0] + row[1] * co[1] + row[2] * co[2] + row[3])

    def project(self, co):
        local = self.forward @ co
        local[self.axis] = 0
        return self.inverse @ local


class PatchSymmetry:
    def __init__(self, owner, hints=()):
        self.planes = []
        self.frames = {}
        self.awaiting_hint = False
        if owner is None:
            return
        coords = None
        hint_coords = None
        for mod in owner.modifiers:
            if mod.type != 'MIRROR' or not mod.show_viewport:
                continue
            if mod.mirror_object:
                reference = mod.mirror_object.matrix_world
                if abs(reference.to_3x3().determinant()) < 1e-18:
                    continue
                forward = reference.inverted() @ owner.matrix_world
                if abs(forward.to_3x3().determinant()) < 1e-18:
                    continue
            else:
                forward = Matrix.Identity(4)
            inverse = forward.inverted()
            for axis, enabled in enumerate(mod.use_axis):
                if not enabled:
                    continue
                self.frames.setdefault(axis, (forward, inverse))
                if not (mod.use_clip or mod.use_bisect_axis[axis]):
                    continue
                tol = max(1e-8, mod.merge_threshold if mod.use_clip else mod.bisect_threshold)
                if mod.use_bisect_axis[axis]:
                    sign = -1 if mod.use_bisect_flip_axis[axis] else 1
                else:
                    if coords is None:
                        coords = np.empty((len(owner.data.vertices), 3), dtype=np.float32)
                        owner.data.vertices.foreach_get("co", coords.ravel())
                    row = forward[axis]
                    d = np.einsum("ij,j->i", coords, row[:3]) + row[3]
                    positive = np.count_nonzero(d > tol)
                    negative = np.count_nonzero(d < -tol)
                    # An unambiguously one-sided base has priority. On an old
                    # two-sided mesh use the working stroke, then the majority.
                    sign = 1 if positive >= negative else -1
                    if (positive and negative) or not (positive or negative):
                        if hint_coords is None:
                            hint_coords = tuple(hints)
                        for co in hint_coords:
                            distance = sum(row[i] * co[i] for i in range(3)) + row[3]
                            if abs(distance) > tol:
                                sign = 1 if distance > 0 else -1
                                break
                        else:
                            self.awaiting_hint = True
                self.planes.append(AxisPlane(forward, inverse, axis, sign, tol))

    def on_plane(self, co, axis=0):
        co = Vector(co)
        if axis not in self.frames:
            co[axis] = 0
            return co
        forward, inverse = self.frames[axis]
        co = forward @ co
        co[axis] = 0
        return inverse @ co

    def constrain(self, co, original=None):
        co = Vector(co)
        # Project in modifier space, as Blender's native clipping does. For
        # stacked nonparallel frames, revisit earlier constraints if necessary.
        for iteration in range(8):
            corrected = False
            for p in self.planes:
                d = p.distance(co)
                locked = original is not None and abs(p.distance(original)) <= p.tolerance
                if d <= p.tolerance or locked:
                    if d and (iteration == 0 or abs(d) > min(p.tolerance * .01, 1e-8)):
                        co = p.project(co)
                        corrected = True
            if not corrected:
                break
        return co

    def clip_segment(self, a, b):
        """Liang-Barsky parameter interval of a segment in the editable domain."""
        enter, leave = 0.0, 1.0
        for p in self.planes:
            d0, d1 = p.distance(a), p.distance(b)
            d0 = 0.0 if abs(d0) <= p.tolerance else d0
            d1 = 0.0 if abs(d1) <= p.tolerance else d1
            if d0 < 0 and d1 < 0:
                return None
            if d0 < 0:
                enter = max(enter, d0 / (d0 - d1))
            elif d1 < 0:
                leave = min(leave, d0 / (d0 - d1))
            if enter > leave:
                return None
        return enter, leave


def from_draft(owner, draft, hints=()):
    lines = draft['lines'].values()
    # Mesh-bound endpoints are stronger evidence than an uncommitted cursor.
    ordered = (co for bound in (True, False) for line in lines if bool(line.get('verts')) == bound
               for co in line['points'])
    return PatchSymmetry(owner, chain(ordered, hints))


def collapsed_or_crossed(points):
    distances = [(a - b).length_squared for j, a in enumerate(points) for b in points[:j]]
    largest = max(distances)
    origin = points[0]
    area = sum(((a - origin).cross(b - origin) for a, b in zip(points, points[1:] + points[:1])), Vector())
    if min(distances) <= largest * 1e-14 or area.length_squared <= largest ** 2 * 1e-16:
        return True
    if len(points) != 4:
        return False
    # A bow-tie can have nonzero signed area. Check opposite segments on the
    # most stable projection even when conforming to a non-planar source.
    drop = max(range(3), key=lambda i: abs(area[i]))
    a, b, c, d = [Vector((p[(drop + 1) % 3], p[(drop + 2) % 3])) for p in points]
    return (intersect_line_line_2d(a, b, c, d) is not None or
            intersect_line_line_2d(b, c, d, a) is not None)


def solve(symmetry, lines, patches, solver, *, project, normal, allow_triangles, border_blend):
    """Fit control lines first so divisions redistribute across the kept half.

    Projecting all final vertices of an already tessellated overhanging patch
    onto a plane would pile up rows. Reject impossible regions before commit;
    geometry-line coordinates always remain those of the original mesh.
    """
    kwargs = dict(normal=normal, allow_triangles=allow_triangles, border_blend=border_blend)
    if not symmetry.planes:
        return solver.solve(lines, patches, project=project, **kwargs)

    # Shared nodes inherit the exact bound vertex, even within merge tolerance.
    bound_nodes = {}
    for line in lines.values():
        bound = line.get('verts') or line.get('end_verts') or (None, None)
        for j in (0, -1):
            if bound[j] is not None and bound[j] >= 0:
                bound_nodes[line['nodes'][j]] = Vector(line['points'][j])

    controls, invalid = {}, {}
    for key, line in lines.items():
        points = list(map(Vector, line['points']))
        if line.get('verts'):
            if any(p.distance(v) < -p.tolerance for v in points for p in symmetry.planes):
                invalid[key] = "A bound mesh edge crosses the mirror plane; trim the base mesh or choose another edge"
            controls[key] = line
            continue
        points = [symmetry.constrain(v) for v in points]
        for j in (0, -1):
            if line['nodes'][j] in bound_nodes:
                points[j] = bound_nodes[line['nodes'][j]]
                if any(p.distance(points[j]) < -p.tolerance for p in symmetry.planes):
                    invalid[key] = "A bound corner is outside the editable mirror side"
        if sum((b - a).length for a, b in zip(points, points[1:])) < 1e-8:
            invalid[key] = "A patch side collapses at the mirror plane; redraw or trim its boundary"
            continue
        controls[key] = dict(line, points=points)

    filtered = []
    skipped = {}
    for index, patch in enumerate(patches):
        reason = next((invalid[k] for k, _ in patch['sides'] if k in invalid), None)
        if reason and patch.get('enabled', True):
            skipped[index] = reason
        filtered.append(dict(patch, enabled=patch.get('enabled', True) and not reason))

    def constrained_projection(co):
        if project is None:
            return symmetry.constrain(co)
        return symmetry.constrain(project(co), original=co)

    result = solver.solve(controls, filtered, project=constrained_projection, **kwargs)
    result.skipped.update(skipped)
    # Validate the *projected* mesh, which may lie on a highly folded source
    # surface. Reflected coplanar cells duplicate themselves exactly.
    failed = {}
    for face, index in zip(result.faces, result.face_patches):
        if index in failed:
            continue
        points = [result.coords[i] for i in face]
        if any(p.distance(v) < -p.tolerance for v in points for p in symmetry.planes):
            failed[index] = "A patch face crosses a mirror plane; adjust its boundary"
        elif any(all(abs(p.distance(v)) <= p.tolerance for v in points) for p in symmetry.planes):
            failed[index] = "A patch face lies entirely on the mirror plane"
        elif collapsed_or_crossed(points):
            failed[index] = "A patch folds flat on the mirror plane; adjust its boundary or pattern"
    if failed:
        keep = [(f, i) for f, i in zip(result.faces, result.face_patches) if i not in failed]
        result.faces = [f for f, _ in keep]
        result.face_patches = [i for _, i in keep]
        result.skipped.update(failed)
    return result
