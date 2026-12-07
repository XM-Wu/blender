# SPDX-License-Identifier: GPL-2.0-or-later
"""Tetrahedral soft tissue attached to a weighted patch of a deforming mesh."""

from functools import cache

import numpy as np
from mathutils import Vector
from mathutils.geometry import closest_point_on_tri


# Only a leading stack of index-preserving deformation modifiers can feed the patch.
DEFORM_TYPES = {
    'ARMATURE', 'CAST', 'CORRECTIVE_SMOOTH', 'CURVE', 'DISPLACE', 'HOOK', 'LAPLACIANDEFORM',
    'LAPLACIANSMOOTH', 'LATTICE', 'MESH_DEFORM', 'SHRINKWRAP', 'SIMPLE_DEFORM', 'SMOOTH',
    'SURFACE_DEFORM', 'WARP', 'WAVE',
}


def region_slot(obj, *, include_cache=False):
    count = 0
    for mod in obj.modifiers:
        if mod.type == 'NODES' and mod.node_group and mod.node_group.get("_xblender_gel_cache"):
            if include_cache:
                count += 1
            continue
        if mod.type != 'COLLISION' and mod.type not in DEFORM_TYPES:
            break
        count += 1
    return count


def group_weights(obj, name, missing):
    group = obj.vertex_groups.get(name)
    if group is None:
        raise ValueError(missing)
    return np.array([next((g.weight for g in v.groups if g.group == group.index), 0.)
                     for v in obj.data.vertices])


def proxy_deformation(obj, ids):
    """Inputs used to preserve deforming seams and validate new proxy edges."""
    prefix = list(obj.modifiers)[:region_slot(obj, include_cache=True)]
    # A Hook can target individual vertex indices; smoothing, bound cages and
    # normal-based displacement can distinguish the two sides of a split seam.
    can_weld = all(m.type in {'ARMATURE', 'COLLISION', 'NODES'} for m in prefix)
    mesh = obj.data
    shapes = mesh.shape_keys.key_blocks if mesh.shape_keys else ()
    group_names = {key.vertex_group for key in shapes}
    layer_names = set()
    bone_groups = []
    skin_prefix = obj.get("_skin_source")
    for mod in prefix:
        if mod.type != 'ARMATURE' or not mod.object:
            continue
        group_names.add(mod.vertex_group)
        if mod.use_vertex_groups:
            bones = {b.name for b in mod.object.data.bones if b.use_deform}
            group_names.update(bones)
            bone_groups.append({g.index for g in obj.vertex_groups if g.name in bones})
            if isinstance(skin_prefix, str) and skin_prefix and obj.get("_skin_armature") == mod.object:
                layer_names.update(f"{skin_prefix}_r{g.skin_channel}" for g in obj.vertex_groups
                                   if g.name in bones and g.skin_channel)
    group_ids = {g.index for g in obj.vertex_groups if g.name in group_names}
    channels = [a for a in mesh.attributes if a.name in layer_names
                and a.domain == 'POINT' and a.data_type == 'FLOAT']
    @cache
    def deformation(vertex):
        source = int(ids[vertex])
        groups = tuple(sorted((g.group, g.weight) for g in mesh.vertices[source].groups
                              if g.group in group_ids))
        return groups, tuple(a.data[source].value for a in channels)

    @cache
    def support(vertex):
        groups, layer_weights = deformation(vertex)
        active = {g for g, w in groups if w > 0.}
        sets = [active & bones for bones in bone_groups]
        if channels:
            sets.append({i for i, weight in enumerate(layer_weights) if weight > 0.})
        # Empty sets designate vertices that ride the object instead of a bone.
        return tuple(s or {-1} for s in sets)

    poses = []
    if shapes:
        coords = np.empty((len(mesh.vertices), 3), dtype=np.float32)

        def coordinates(key):
            key.data.foreach_get("co", coords.ravel())
            return coords[ids].astype(float)

        basis = coordinates(shapes[0])
        poses.append(basis)
        for shape in list(shapes)[1:]:
            points = coordinates(shape)
            if mesh.shape_keys.use_relative:
                reference = basis if shape.relative_key == shapes[0] else coordinates(shape.relative_key)
                delta = points - reference
                group = obj.vertex_groups.get(shape.vertex_group)
                if group:
                    delta *= np.array([dict(deformation(v)[0]).get(group.index, 0.)
                                       for v in range(len(ids))])[:, None]
                if np.any(delta):
                    poses.extend(basis + delta * value for value in (shape.slider_min, shape.slider_max) if value)
            else:
                poses.append(points)
    return can_weld, deformation, support if bone_groups or channels else None, poses


def weld_patch_seams(points, rest, faces, pin_class, deformation, poses):
    """Join matching, oppositely wound open edges on the simulation copy only."""
    directed = faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
    _, first, counts = np.unique(np.sort(directed, axis=1), axis=0, return_index=True, return_counts=True)
    # Require coincident endpoints both before and after skinning.
    keys = np.column_stack((rest, points, pin_class))
    _, location = np.unique(keys, axis=0, return_inverse=True)
    location = location.ravel()
    edges = {}
    for edge in first[counts == 1]:
        a, b = directed[edge]
        i, j = location[a], location[b]
        edges.setdefault((min(i, j), max(i, j)), []).append((a, b, edge // 3))
    parent = np.arange(len(points))
    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for pairs in edges.values():
        if len(pairs) == 2:
            (a, b, f), (c, d, g) = pairs
            tri = points[faces[[f, g]]]
            normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            if normals[0] @ normals[1] <= 0:
                continue
            if (location[a] == location[d] and location[b] == location[c] and location[a] != location[b]
                    and deformation(a) == deformation(d) and deformation(b) == deformation(c)
                    and all(np.array_equal(p[a], p[d]) and np.array_equal(p[b], p[c]) for p in poses)):
                parent[root(d)] = root(a)
                parent[root(c)] = root(b)
    return np.array([root(i) for i in range(len(points))])


def simplify_patch(points, faces, pin_class, weights, ratio, support, shape_poses):
    """Collapse short edges of thin triangles without crossing seams or pin boundaries."""
    remap = np.arange(len(points))
    lengths = np.linalg.norm(points[faces] - points[np.roll(faces, 1, axis=1)], axis=2)
    # Preserve finer detail where the simulated displacement contributes most.
    # Uniformly weighted regions keep the selected proxy's original tolerance.
    midpoint = (weights.min() + weights.max()) * .5
    tolerance = np.median(lengths) * ratio * (1. + (midpoint - weights) / weights.max())
    while True:
        tri = points[faces]
        area = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        edges = np.linalg.norm(tri - np.roll(tri, -1, axis=1), axis=2)
        height = np.linalg.norm(area, axis=1) / np.maximum(edges.max(axis=1), 1e-30)
        thin = np.flatnonzero(height < tolerance[faces].min(axis=1))
        if not len(thin):
            break
        shortest = edges.argmin(axis=1)
        thin = thin[np.argsort(edges[thin, shortest[thin]])]
        incident = [[] for _ in points]
        for j, face in enumerate(faces):
            for vertex in face:
                incident[vertex].append(j)
        changed = set()
        remove = np.zeros(len(faces), dtype=bool)
        # Disjoint one-rings can be simplified in the same pass.
        short_edges = np.column_stack((faces[thin, shortest[thin]], faces[thin, (shortest[thin] + 1) % 3]))
        short_edges = short_edges[edges[thin, shortest[thin]] <= 2 * tolerance[short_edges].min(axis=1)]
        # Try both directions. Only one endpoint may be removable on an open
        # boundary or in a particular shape-key pose; success marks both as changed.
        directed = np.stack((short_edges, short_edges[:, ::-1]), axis=1)
        for a, b in directed.reshape(-1, 2):
            # Explicit pins carry their own skinned or externally driven target.
            # Interpolating a removed pin from its one-ring mixes in free nodes.
            if a in changed or b in changed or pin_class[a] != pin_class[b] or pin_class[b] >= 2:
                continue
            fa, fb = set(incident[a]), set(incident[b])
            shared = sorted(fa & fb)
            if len(shared) not in (1, 2):
                continue
            around_a = faces[sorted(fa)]
            around_b = faces[sorted(fb)]
            common = np.intersect1d(around_a, around_b)
            if not np.array_equal(common, np.unique(faces[shared])):
                continue
            neighbors, counts = np.unique(around_b, return_counts=True)
            boundary = neighbors[(neighbors != b) & (counts == 1)]
            if len(shared) == 1:
                if len(boundary) != 2 or a not in boundary:
                    continue
            elif len(boundary):
                continue
            if np.any(counts[neighbors != b] > 2):
                continue
            # Preserve boundary topology and reject flips, duplicate faces
            # and collapses that introduce a thinner triangle elsewhere.
            remaining = sorted(fb - fa)
            if not fa - fb:
                continue
            if not remaining:
                # Removing a boundary ear is legal only if its opposite edge
                # stays on the same triangle fan. Never remove the last face.
                if len(fb) != 1 or len(set(faces[shared[0]])) != 3:
                    continue
                c = next(node for node in faces[shared[0]] if node != a and node != b)
                if not (fa - fb).intersection(incident[c]):
                    continue
                if any(np.linalg.norm(p[a] - p[b]) > min(np.linalg.norm(p[c] - p[a]),
                                                          np.linalg.norm(p[c] - p[b])) / 1.5
                       for p in (points, *shape_poses)):
                    continue
            local = faces[remaining].copy()
            local[local == b] = a
            if support:
                # A newly introduced edge between individually rigid patches
                # can collapse under a pose that leaves every authored face valid.
                # Keep gradual blends eligible when the endpoints share a bone.
                added = set(np.unique(local)) - set(around_a.ravel())
                if any(sa.isdisjoint(sc) for c in added | {b}
                       for sa, sc in zip(support(a), support(c))):
                    continue
            if set(map(tuple, np.sort(local, axis=1))) & set(map(tuple, np.sort(around_a, axis=1))):
                continue
            p = points[local]
            new_area = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
            if np.any(np.einsum("ij,ij->i", new_area, area[remaining]) <= 0):
                continue
            new_edges = np.linalg.norm(p - np.roll(p, -1, axis=1), axis=2)
            if np.any(np.linalg.norm(new_area, axis=1) < new_edges.max(axis=1) * height[sorted(fb)].min()):
                continue
            if any(not preserves_shape_faces(pose, faces[remaining], local) for pose in shape_poses):
                continue
            changed.update(around_a.ravel())
            changed.update(neighbors)
            faces[remaining] = local
            remove[shared] = True
            remap[b] = a
        if not changed:
            break
        faces = faces[~remove]
    # Resolve collapse chains in bulk instead of rescanning the entire mapping
    # for each removed vertex of a dense display mesh.
    while not np.array_equal(remap, remap[remap]):
        remap = remap[remap]
    return faces, remap


def preserves_shape_faces(pose, old_faces, new_faces):
    a, b, c = pose[old_faces].transpose(1, 0, 2)
    old_normals = np.cross(b - a, c - a)
    a, b, c = pose[new_faces].transpose(1, 0, 2)
    new_normals = np.cross(b - a, c - a)
    return np.all(np.einsum('ij,ij->i', new_normals, old_normals) > 0.)


def mesh_triangles(mesh):
    mesh.calc_loop_triangles()
    triangles = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int32)
    mesh.loop_triangles.foreach_get('vertices', triangles)
    return triangles.reshape(-1, 3)


class SurfaceBinding:
    """Bind a weighted display patch to a reduced surface without crossing disconnected shells."""

    def __init__(self, obj, weights, pinning, world, proxy='BALANCED', *, reduction_ratio=None, triangles=None,
                 weld_original=False):
        mesh = obj.data
        if triangles is None:
            triangles = mesh_triangles(mesh)
        triangles = triangles[np.any(weights[triangles] > 0., axis=1)]
        if not len(triangles):
            raise ValueError("The simulation region needs weighted vertices on a face")
        self.output_ids, faces = np.unique(triangles, return_inverse=True)
        points = world[self.output_ids]
        pin_class = (weights[self.output_ids] == 0.).astype(int)
        if pinning is not None:
            pin_class += 2 * (pinning[self.output_ids] > .5)
        faces = faces.reshape(-1, 3)
        seam = remap = np.arange(len(points))
        if proxy != 'ORIGINAL' or weld_original:
            rest = np.empty((len(mesh.vertices), 3), dtype=np.float32)
            mesh.vertices.foreach_get("co", rest.ravel())
            can_weld, deformation, support, poses = proxy_deformation(obj, self.output_ids)
            seam = (weld_patch_seams(points, rest[self.output_ids], faces, pin_class, deformation, poses)
                    if can_weld else np.arange(len(points)))
            faces = seam[faces]
        if proxy != 'ORIGINAL':
            tolerance = reduction_ratio if reduction_ratio is not None else (.8 if proxy == 'FAST' else .35)
            faces, remap = simplify_patch(points, faces, pin_class, weights[self.output_ids],
                                          tolerance, support, poses)
        retained, indices = np.unique(faces, return_inverse=True)
        self.faces = indices.reshape(-1, 3)
        self.ids = self.output_ids[retained]
        self.output_nodes = np.searchsorted(retained, remap[seam])
        # Interpolate removed vertices on the surviving one-ring of their
        # representative. A nearby garment or another island cannot steal the bind.
        self.bound_rows = np.flatnonzero(remap[seam] != seam)
        self.bind_faces = np.empty((len(self.bound_rows), 3), dtype=np.int32)
        self.bind_weights = np.empty((len(self.bound_rows), 3))
        rings = [[] for _ in retained]
        for face in self.faces:
            for node in face:
                rings[node].append(face)
        for row, vertex in enumerate(self.bound_rows):
            p = Vector(points[vertex])
            best = np.inf
            for face in rings[self.output_nodes[vertex]]:
                tri = points[retained[face]]
                q = closest_point_on_tri(p, *(Vector(v) for v in tri))
                distance = (p - q).length_squared
                if distance < best:
                    best = distance
                    uv = np.linalg.lstsq((tri[1:] - tri[0]).T, np.asarray(q) - tri[0], rcond=None)[0]
                    bary = np.clip([1 - uv.sum(), *uv], 0, 1)
                    self.bind_faces[row], self.bind_weights[row] = face, bary / bary.sum()
        self.output_weights = weights[self.output_ids, None]

    def display_offsets(self, offsets):
        result = offsets[self.output_nodes]
        result[self.bound_rows] = np.einsum('ij,ijk->ik', self.bind_weights, offsets[self.bind_faces])
        return self.output_weights * result


class SurfaceRegion(SurfaceBinding):
    def __init__(self, obj, weights, pinning, world, proxy='BALANCED'):
        triangles = mesh_triangles(obj.data)
        super().__init__(obj, weights, pinning, world, proxy, triangles=triangles)
        self.shells = []
        # The volume of a closed display mesh includes the tissue outside the
        # painted patch. Keep disconnected shells and their pressure independent.
        labels = np.arange(len(weights))
        while True:
            old = labels.copy()
            np.minimum.at(labels, triangles.ravel(), np.repeat(old[triangles].min(axis=1), 3))
            labels = labels[labels]
            if np.array_equal(labels, old):
                break
        for island in np.unique(labels[weights > 0]):
            faces = triangles[labels[triangles[:, 0]] == island]
            if not len(faces):
                continue
            ids, local = np.unique(faces, return_inverse=True)
            local = local.reshape(-1, 3)
            directed = local[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
            pairs, edges, counts = np.unique(np.sort(directed, axis=1), axis=0, return_inverse=True, return_counts=True)
            if np.all(counts == 2) and not np.any(np.bincount(edges.ravel(), weights=np.sign(directed[:, 1]-directed[:, 0]))):
                mobility = weights[ids].copy()
                if pinning is not None:
                    mobility[pinning[ids] > .5] = 0
                neighbors = np.concatenate((pairs, pairs[:, ::-1]))
                self.shells.append((ids, local, mobility, neighbors.T))
        closed_ids = np.concatenate([s[0] for s in self.shells]) if self.shells else []
        self.open_faces = ~np.isin(self.ids[self.faces[:, 0]], closed_ids)
        n = len(self.ids)
        self.tets = np.column_stack((n + np.arange(len(self.faces)), self.faces))
        self.weights = weights[self.ids, None]
        self.pin_weights = np.zeros(n) if pinning is None else pinning[self.ids]
        # Output vertices are shared by incident tetrahedra. Each triangle has its
        # own attached interior node so even open patches have positive rest volume.
        self.pinned = np.r_[(self.weights[:, 0] == 0.) | (self.pin_weights > .5),
                            np.ones(len(self.faces), dtype=bool)]
        self.edges = np.unique(np.sort(self.faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), axis=1), axis=0)
        self.degree = np.bincount(self.edges.ravel(), minlength=n)[:, None]

    def nodes(self, surface, depth):
        tri = surface[self.faces]
        normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        area = np.linalg.norm(normal, axis=1)
        if not np.isfinite(area).all() or np.any(area == 0.):
            raise ValueError("The simulation region contains a collapsed face")
        # Project the apex over the incenter to give narrow faces balanced side walls.
        sides = np.linalg.norm(tri[:, [1, 2, 0]] - tri[:, [2, 0, 1]], axis=2)
        center = np.einsum('ij,ijk->ik', sides / sides.sum(axis=1)[:, None], tri)
        interior = center - depth * normal / area[:, None]
        return np.concatenate((surface, interior))

    def pose_rotations(self, old, new):
        """Local change of frame at each skin vertex and interior attachment."""
        n = len(self.ids)
        step = new[:n] - old[:n]
        if np.max(np.abs(step - step[0])) < 1e-8 * max(np.ptp(old, axis=0).max(), 1e-12):
            return None

        def frames(nodes):
            tri = nodes[self.faces]
            x = tri[:, 1] - tri[:, 0]
            normal = np.cross(x, tri[:, 2] - tri[:, 0])
            area = np.linalg.norm(normal, axis=1)
            z = normal / area[:, None]
            x /= np.linalg.norm(x, axis=1, keepdims=True)
            return np.stack((x, np.cross(z, x), z), axis=1), area

        old_frame, area = frames(old)
        new_frame, _ = frames(new)
        rotation = new_frame.transpose(0, 2, 1) @ old_frame
        # Disconnected patches may ride different bones. Average adjacent face
        # frames locally rather than assigning the whole region one rotation.
        nodal = np.zeros((n, 3, 3))
        for ids in self.faces.T:
            np.add.at(nodal, ids, rotation * area[:, None, None])
        weight = np.bincount(self.faces.ravel(), np.repeat(area, 3), minlength=n)
        return np.concatenate((nodal / weight[:, None, None], rotation))

    def smooth_offsets(self, offsets, amount):
        a, b = self.edges.T
        average = np.zeros_like(offsets)
        np.add.at(average, a, offsets[b])
        np.add.at(average, b, offsets[a])
        return offsets + amount * (average / self.degree - offsets)

    def retain_surface(self, positions, gel, fraction):
        """Recover local tissue volume on the smoothed surface before display contact."""
        if gel.kernels:
            moved = gel.kernels.retain_surface(positions, self.open_faces, fraction)
            if moved is not None:
                return moved
        n = len(self.ids)
        apex = gel.x[n:]
        mobility = gel.inverse_mass[:n]
        moved = False
        for _ in range(32):
            u, v, w = (positions[self.faces] - apex[:, None]).transpose(1, 0, 2)
            vw = np.cross(v, w)
            six = gel.orientation * np.einsum('ij,ij->i', u, vw)
            deficit = 6 * fraction * gel.volume - six
            bad = self.open_faces & (deficit > 6e-5 * gel.volume)
            if not bad.any():
                break
            ids = self.faces[bad]
            grad = np.stack((vw[bad], np.cross(w[bad], u[bad]), np.cross(u[bad], v[bad])), axis=1)
            grad *= gel.orientation[bad, None, None]
            direction = mobility[ids, None] * grad
            denom = np.einsum("ijk,ijk->i", grad, direction)
            gain = np.divide(deficit[bad], denom, out=np.zeros_like(denom), where=denom > 1e-24)
            corr = (gain[:, None, None] * direction).reshape(-1, 3)
            flat = ids.ravel()
            delta = np.column_stack([np.bincount(flat, weights=a, minlength=n) for a in corr.T])
            delta /= np.maximum(1, np.bincount(flat, minlength=n))[:, None]
            # Limit each update by its own tissue depth; a small triangle elsewhere
            # on the garment must not throttle the recovery of the whole patch.
            bound = np.full(n, np.inf)
            top_area = np.linalg.norm(np.cross(v[bad] - u[bad], w[bad] - u[bad]), axis=1)
            np.minimum.at(bound, flat, np.repeat(2 * gel.volume[bad] / np.maximum(top_area, 1e-24), 3))
            delta *= np.minimum(1., bound[:, None] /
                                np.maximum(np.linalg.norm(delta, axis=1, keepdims=True), 1e-24))
            if not np.any(delta):
                break
            positions += delta
            moved = True
        return moved

    def retain_shells(self, rest, delta, fraction, project):
        """Recover visible volume with a smooth outward motion on the mobile patch."""
        for ids, faces, mobility, (src, dst) in self.shells:
            base = rest[ids]
            origin = base.mean(axis=0)
            def measure(points):
                a, b, c = (points - origin)[faces].transpose(1, 0, 2)
                normals = np.cross(b - a, c - a)
                return np.einsum('ij,ij->', a, normals) / 6., normals
            volume, normals = measure(base)
            sign = np.sign(volume)
            normals *= sign
            def vertex_vectors(normals):
                return np.column_stack([np.bincount(faces.ravel(), weights=np.repeat(axis, 3),
                                        minlength=len(ids)) for axis in normals.T])
            direction = vertex_vectors(normals)
            direction *= (mobility / np.maximum(np.linalg.norm(direction, axis=1), 1e-24))[:, None]
            points = base + delta[ids]
            if fraction * abs(volume) - sign * measure(points)[0] <= 1e-4 * abs(volume):
                continue
            # Diffuse displacement across the contact rim and ease pressure in
            # from pinned seams. Equal radial offsets across a binary mask tear
            # the silhouette at the last mobile vertex.
            rest_edges = np.maximum(np.linalg.norm(base[src] - base[dst], axis=1), 1e-16)
            weights = 1. / rest_edges
            weights /= np.bincount(src, weights=weights, minlength=len(ids))[src]
            free = mobility > 0
            taper = mobility.copy()
            for _ in range(8):
                taper = np.minimum(mobility, np.bincount(src, weights=weights * taper[dst]))
            direction *= taper[:, None]
            for _ in range(32):
                shift = points - base
                smooth = np.column_stack([np.bincount(src, weights=weights * axis[dst]) for axis in shift.T])
                candidate = points + .65 * mobility[:, None] * (smooth - shift)
                project(points, candidate, free)
                points = candidate
                current, normals = measure(points)
                deficit = fraction * abs(volume) - sign * current
                if deficit <= 1e-4 * abs(volume):
                    continue
                slope = sign * np.einsum('ij,ij->', vertex_vectors(normals), direction) / 6.
                if slope <= 1e-16:
                    break
                candidate = points + direction * min(deficit / slope, abs(volume)**(1/3) * .12)
                project(points, candidate, free)
                points = candidate
            delta[ids] = points - base
