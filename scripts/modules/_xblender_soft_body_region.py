# SPDX-License-Identifier: GPL-2.0-or-later
"""Tetrahedral soft tissue attached to a weighted patch of a deforming mesh."""

import numpy as np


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
        if mod.type not in DEFORM_TYPES:
            break
        count += 1
    return count


def group_weights(obj, name, missing):
    group = obj.vertex_groups.get(name)
    if group is None:
        raise ValueError(missing)
    return np.array([next((g.weight for g in v.groups if g.group == group.index), 0.)
                     for v in obj.data.vertices])


class SurfaceRegion:
    def __init__(self, obj, weights, pinning):
        mesh = obj.data
        mesh.calc_loop_triangles()
        triangles = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int32)
        mesh.loop_triangles.foreach_get('vertices', triangles)
        triangles = triangles.reshape(-1, 3)
        triangles = triangles[np.any(weights[triangles] > 0., axis=1)]
        if not len(triangles):
            raise ValueError("The simulation region needs weighted vertices on a face")
        self.ids, faces = np.unique(triangles, return_inverse=True)
        self.faces = faces.reshape(-1, 3)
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
        interior = tri.mean(axis=1) - depth * normal / area[:, None]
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
