# SPDX-License-Identifier: GPL-2.0-or-later
"""Rest-pose topology for horizontal XBone distance constraints."""

import numpy as np


def dependencies(chains, bones):
    moving = {}
    for i, chain in enumerate(chains):
        for j in chain.drivers:
            name = chain.names[j]
            if name in moving:
                raise ValueError(f"Two chains would drive the same bone: {name}")
            moving[name] = i
    ancestors = [bones[c.names[0]].parent_recursive for c in chains]
    parents = [next((moving[b.name] for b in row if b.name in moving), None) for row in ancestors]
    depths = [0] * len(chains)
    for i in sorted(range(len(chains)), key=lambda i: len(ancestors[i])):
        if parents[i] is not None:
            depths[i] = depths[parents[i]] + 1
    return moving, depths, parents


def root_pairs(points, mode):
    count = len(points)
    if count < 2 or mode == 'NONE':
        return []
    if mode != 'AUTO':
        pairs = [(i, i + 1) for i in range(count - 1)]
        if mode == 'LOOP' and count > 2:
            pairs.append((count - 1, 0))
        return pairs
    # A mutual nearest-neighbor strip avoids fan-shaped connections. Reject
    # shortcuts on an open strip where another root lies between the pair.
    coords = np.asarray(points, dtype=np.float64)
    delta = coords[:, None] - coords[None, :]
    distances = np.einsum('ijk,ijk->ij', delta, delta)
    np.fill_diagonal(distances, np.inf)
    nearest = np.argsort(distances, axis=1, kind='stable')[:, :min(2, count - 1)]
    return [(i, int(j)) for i, row in enumerate(nearest) for j in row
            if i < j and i in nearest[j] and not np.any(
                np.maximum(distances[i], distances[j]) < distances[i, j] * (1 - 1e-6))]


class LateralLinks:
    def __init__(self, members, chains, bones, mode):
        rows, positions, roots = [], [], []
        for index in members:
            chain = chains[index]
            joints = [bones[name] for name in chain.names]
            coords = [(b.head_local if hasattr(b, 'head_local') else b.head).copy() for b in joints]
            positions.append(coords)
            depths = [0] * len(coords)
            levels = []
            for j, p in enumerate(chain.parents[1:], 1):
                depths[j] = depths[p] + 1
                if depths[j] > len(levels):
                    levels.append([])
                levels[depths[j] - 1].append(j)
            rows.append(levels)
            # Midpoints also distinguish strands starting at a common joint.
            child_center = sum((coords[j] for j in levels[0]), coords[0] * 0) / len(levels[0])
            roots.append(coords[0].lerp(child_center, .5))
        edges, vectors = [], []
        for a, b in root_pairs(roots, mode):
            for left, right in zip(rows[a], rows[b]):
                # Pair fork particles one-to-one within each joint depth.
                pairs = sorted(((positions[b][j] - positions[a][i]).length_squared, i, j)
                               for i in left for j in right)
                used_a, used_b = set(), set()
                for _, i, j in pairs:
                    if i in used_a or j in used_b:
                        continue
                    delta = positions[b][j] - positions[a][i]
                    edges.append((a, i, b, j))
                    vectors.append(tuple(delta))
                    used_a.add(i)
                    used_b.add(j)
        # A strand with no neighbor keeps its independent timestep.
        used = sorted({a for a, _, _, _ in edges} | {b for _, _, b, _ in edges})
        remap = {old: new for new, old in enumerate(used)}
        self.members = tuple(members[i] for i in used)
        edges = [(remap[a], i, remap[b], j) for a, i, b, j in edges]
        self.edges = np.asarray(edges, dtype=np.int32).reshape(-1, 4)
        self.rest = np.asarray(vectors, dtype=np.float64).reshape(-1, 3)
        self.edge_list = edges

    def lines(self, positions):
        return [(positions[a][i], positions[b][j]) for a, i, b, j in self.edge_list]


def networks(cfg, chains, depths, bones, settings=None):
    groups = {}
    for i, chain in enumerate(cfg.chains if settings is None else settings):
        group = cfg.groups.get(chain.group_id) if chain.group_id else None
        if group and group.lateral_mode != 'NONE':
            groups.setdefault((group.name, depths[i]), []).append(i)
    result = []
    for (key, _), members in groups.items():
        if len(members) >= 2:
            links = LateralLinks(members, chains, bones, cfg.groups[key].lateral_mode)
            if len(links.edges):
                result.append((key, links))
    return result


def project(predicted, links, rest_vectors, rest_lengths, factor, reverse):
    indices = range(len(links.edge_list) - 1, -1, -1) if reverse else range(len(links.edge_list))
    for e in indices:
        a, i, b, j = links.edge_list[e]
        left, right = predicted[a][i], predicted[b][j]
        delta = right - left
        length = delta.length
        correction = (delta * (1 - rest_lengths[e] / length) if length > 1e-9 else -rest_vectors[e])
        correction *= .5 * factor
        left += correction
        right -= correction
