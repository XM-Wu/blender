# SPDX-License-Identifier: GPL-2.0-or-later
"""Identify corresponding sides of a thin garment before reducing the simulation surface."""
from collections import Counter, defaultdict
from dataclasses import dataclass

import numpy as np
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree

from _xblender_soft_body_region import SurfaceBinding, mesh_triangles


def surface_tree(points, faces):
    return BVHTree.FromPolygons(points, faces, all_triangles=True)


def nearest_vertices(points, vertices):
    tree = KDTree(len(vertices))
    for i in vertices:
        tree.insert(points[i], int(i))
    tree.balance()
    return tree


def face_patches(points, faces, normals, candidates):
    """Connect matched faces along their own sheet, stopping at the thickness walls."""
    parent = np.arange(len(faces))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    edges = defaultdict(list)
    for i in candidates:
        a, b, c = faces[i]
        for u, v in ((a, b), (b, c), (c, a)):
            edges[min(u, v), max(u, v)].append((i, u, v))
    borders = defaultdict(list)
    for adjacent in edges.values():
        if len(adjacent) == 2:
            a, b = adjacent[0][0], adjacent[1][0]
            if normals[a] @ normals[b] > 0.:
                parent[root(a)] = root(b)
        elif len(adjacent) == 1:
            face, u, v = adjacent[0]
            start, end = tuple(points[u]), tuple(points[v])
            borders[min(start, end), max(start, end)].append((face, start, end))
    # A UV split on one side should not turn one physical sheet into competing
    # candidates for its continuous lining. Leave ambiguous coincident edges alone.
    for seam in borders.values():
        if len(seam) == 2:
            (a, u, v), (b, x, y) = seam
            if u == y and v == x and normals[a] @ normals[b] > 0.:
                parent[root(a)] = root(b)
    return np.array([root(i) for i in range(len(faces))])


@dataclass
class Sheet:
    front: np.ndarray
    back: np.ndarray
    direct: dict
    closest: np.ndarray
    triangles: np.ndarray


def fold_sheets(points, faces, radius):
    """Only remove reciprocal patches that also match at their boundaries in bind space."""
    tri = points[faces]
    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    length = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(length[:, None], 1e-30)
    centers = tri.mean(axis=1)
    epsilon = max(radius * 1e-5, 1e-12)
    tree = surface_tree(points, faces)
    candidates = {}
    for i, center in enumerate(centers):
        best = radius + epsilon
        for near, _, j, distance in tree.find_nearest_range(center, radius):
            if j == i or distance >= best or abs(normals[i] @ normals[j]) < .75:
                continue
            # A close point along the plane is ordinarily the next triangle on
            # a fold or a seam. Thickness is measured across the surface.
            if distance > epsilon and abs(normals[i] @ (np.asarray(near)-center)) < .8 * distance:
                continue
            if normals[i] @ normals[j] > 0 and any(v in faces[j] for v in faces[i]):
                continue
            candidates[i] = j
            best = distance
    if not candidates:
        return faces, []

    labels = face_patches(points, faces, normals, candidates)
    patches = defaultdict(list)
    votes = defaultdict(Counter)
    for i, j in candidates.items():
        patches[labels[i]].append(i)
        votes[labels[i]][labels[j]] += length[i]
    mates = {}
    for patch, counts in votes.items():
        mate, score = counts.most_common(1)[0]
        if mate != patch and score >= .85 * sum(counts.values()):
            mates[patch] = mate

    keep = np.ones(len(faces), dtype=bool)
    claimed = np.zeros(len(points), dtype=bool)
    sheets = []
    for a, b in mates.items():
        if a >= b or mates.get(b) != a:
            continue
        # Retain the more detailed side, with source face order as a stable tie-break.
        sides = sorted((patches[a], patches[b]), key=lambda fs: (-len(fs), fs[0]))
        front_faces, back_faces = (faces[s] for s in sides)
        front, back = np.unique(front_faces), np.unique(back_faces)
        vertices = np.union1d(front, back)
        if np.array_equal(front, back) or claimed[vertices].any():
            continue
        front_tree = surface_tree(points, front_faces)
        back_tree = surface_tree(points, back_faces)
        nearest = [front_tree.find_nearest(points[v]) for v in back]
        if (any(hit[2] is None or hit[3] > radius + epsilon for hit in nearest) or
                any(back_tree.find_nearest(points[v])[3] > radius + epsilon for v in front)):
            continue
        front_kd = nearest_vertices(points, front)
        back_kd = nearest_vertices(points, back)
        direct = {}
        for v in back:
            _, u, d = front_kd.find(points[v])
            if d <= radius + epsilon and back_kd.find(points[u])[1] == v:
                direct[int(v)] = u
        # Remove a Solidify-style rim only when both ends belong to this pair.
        exclusive = np.setdiff1d(back, front)
        touched = np.isin(faces, exclusive).any(axis=1)
        external = touched & ~np.isin(faces, vertices).all(axis=1)
        if np.any(external):
            # The removed side continues past the pair, as a lining turns away at an opening.
            # Reattach that continuation to the kept side at the matching vertices. Without a
            # partner for every shared vertex, the contact is part of a longer independent fold.
            shared = np.unique(faces[external][np.isin(faces[external], exclusive)])
            if not all(int(v) in direct for v in shared):
                continue
            moved = faces[external].copy()
            for v in shared:
                moved[moved == v] = direct[int(v)]
            if any(len(set(f.tolist())) < 3 for f in moved):
                continue
            # The continuation winds like the lining, against the kept side. Flip it as a whole
            # when any face runs along a kept edge in the same direction.
            directed = {(int(a), int(b)) for f in front_faces for a, b in zip(f, np.roll(f, -1))}
            if any((int(a), int(b)) in directed for f in moved for a, b in zip(f, np.roll(f, -1))):
                moved = moved[:, ::-1].copy()
            trial = faces.copy()
            trial[external] = moved
            survivors = keep & ~(touched & ~external)
            survivors[sides[1]] = False
            if max(Counter(tuple(sorted(e)) for f in trial[survivors]
                           for e in zip(f, np.roll(f, -1))).values()) > 2:
                continue
            faces = trial
        # Shared boundary vertices stay on the surviving sheet.
        keep[touched & ~external] = False
        keep[sides[1]] = False
        claimed[vertices] = True
        sheets.append(Sheet(front, back, direct, np.array([hit[0][:] for hit in nearest]),
                            front_faces[[hit[2] for hit in nearest]]))
    return faces[keep], sheets


def cloth_binding(obj, weights, pins, world, detail, merge, distance):
    mesh = obj.data
    n = len(mesh.vertices)
    faces = mesh_triangles(mesh)
    faces = faces[np.any(weights[faces] > 0., axis=1)]
    if not len(faces):
        raise ValueError("The simulation region needs weighted vertices on a face")
    local = np.empty((n, 3), dtype=np.float32)
    mesh.vertices.foreach_get('co', local.ravel())
    linear = np.asarray(obj.matrix_world.to_3x3())
    rest = local @ linear.T
    partners = np.arange(n, dtype=np.int32)
    sheets = []
    if merge:
        extent = np.max(np.ptp(rest[np.unique(faces)], axis=0))
        edges = np.linalg.norm(rest[faces] - rest[np.roll(faces, 1, axis=1)], axis=2)
        radius = distance or min(.01 * extent, .35 * np.median(edges))
        if radius > 0.:
            faces, sheets = fold_sheets(rest, faces, radius)

    mobility = weights.copy()
    anchors = np.zeros(n) if pins is None else pins.copy()
    thickness = np.zeros(n, dtype=np.float32)
    for sheet in sheets:
        # Signed offsets in object space, where the display modifier is evaluated.
        tri = local[sheet.triangles]
        normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
        normals /= np.maximum(np.linalg.norm(normals, axis=1)[:, None], 1e-30)
        thickness[sheet.back] = np.einsum('ij,ij->i', normals, local[sheet.back]-sheet.closest @ np.linalg.pinv(linear).T)
        # Paired vertices follow the midpoint of the two animated skins.
        if len(sheet.direct) == len(sheet.front) == len(sheet.back):
            thickness[sheet.back] *= .5
            for v, u in sheet.direct.items():
                partners[u] = v
                thickness[u] = -thickness[v]
        for v, p, face in zip(sheet.back, sheet.closest, sheet.triangles):
            if v in sheet.direct:
                nodes = [sheet.direct[v]]
            else:
                tri = rest[face]
                uv = np.linalg.lstsq((tri[1:]-tri[0]).T, p-tri[0], rcond=None)[0]
                nodes = face[np.array([1.-uv.sum(), *uv]) > 1.e-5]
            mobility[nodes] = np.maximum(mobility[nodes], weights[v])
            if pins is not None:
                anchors[nodes] = np.maximum(anchors[nodes], pins[v])

    region = SurfaceBinding(obj, mobility, anchors, (world + world[partners]) * .5, detail, triangles=faces,
                            weld_original=bool(sheets),
                            reduction_ratio={'FINE': .8, 'MEDIUM': 1.5, 'COARSE': 2.5}.get(detail))
    ids = np.zeros((n, 3), dtype=np.int32)
    bary = np.zeros((n, 3), dtype=np.float32)
    ids[region.output_ids, 0] = region.output_nodes
    bary[region.output_ids, 0] = 1.
    rows = region.output_ids[region.bound_rows]
    ids[rows], bary[rows] = region.bind_faces, region.bind_weights

    for sheet in sheets:
        unpaired = [i for i,v in enumerate(sheet.back) if v not in sheet.direct]
        if unpaired:
            # Project only onto this sheet's reduced faces, never a neighboring garment.
            selected = region.faces[np.isin(region.ids[region.faces], sheet.front).all(axis=1)]
            if not len(selected):
                raise ValueError("The paired cloth surface has no surviving triangles")
            points = rest[region.ids]
            tree = surface_tree(points, selected)
            for row in unpaired:
                q, _, face, _ = tree.find_nearest(sheet.closest[row])
                nodes = selected[face]
                tri = points[nodes]
                uv = np.linalg.lstsq((tri[1:]-tri[0]).T, np.asarray(q)-tri[0], rcond=None)[0]
                coeff = np.clip([1.-uv.sum(), *uv], 0., 1.)
                v = sheet.back[row]
                ids[v], bary[v] = nodes, coeff/coeff.sum()
        for v, u in sheet.direct.items():
            ids[v], bary[v] = ids[u], bary[u]
    anchor = np.maximum(1.-mobility[region.ids], anchors[region.ids])
    # The normal of a pinned edge can rotate as its free neighbor swings.
    # At an anchor both display skins must keep their authored attachment.
    thickness *= np.sum(bary * (1.-anchor[ids]), axis=1)
    if pins is not None:
        bary[pins >= 1.] = 0.
    return region, partners[region.ids], anchor, ids, bary * weights[:, None], thickness, len(sheets)
