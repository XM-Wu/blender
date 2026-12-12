# SPDX-License-Identifier: GPL-2.0-or-later
"""Pick the displayed surface and resolve a dab to editable skin-layer vertices."""

import numpy as np


def values(collection, field, dtype, width=1):
    array = np.empty(len(collection) * width, dtype=dtype)
    collection.foreach_get(field, array)
    return array.reshape(-1, width) if width != 1 else array


def attribute(mesh, key, domain, kind):
    attr = mesh.attributes.get(key)
    if attr is not None and attr.domain == domain and attr.data_type == kind:
        if kind == 'FLOAT_VECTOR':
            return values(attr.data, "vector", np.float32, 3)
        return values(attr.data, "value", np.int32)
    return None


def adjacency(edges, count):
    a, b = edges.T
    origins = np.concatenate((a, b))
    destinations = np.concatenate((b, a))
    return (np.concatenate(([0], np.cumsum(np.bincount(origins, minlength=count)))),
            destinations[np.argsort(origins, kind='stable')])


class BrushSurface:
    def __init__(self, obj, *, direct):
        mesh = obj.data
        self.prefix = obj.skin_layers.prefix
        self.edges = self.offsets = self.neighbors = None
        self.direct = direct
        if self.direct:
            return

        # These ordinary attributes survive operations such as sorting or joining geometry
        # nodes which may discard Blender's native original indices. New, unrelated geometry
        # receives zero face IDs. Older .blend files acquire the attributes on their first dab.
        self.reference = values(mesh.vertices, "co", np.float32, 3)
        self.face_starts = values(mesh.polygons, "loop_start", np.int32)
        self.face_sizes = values(mesh.polygons, "loop_total", np.int32)
        self.corners = values(mesh.loops, "vertex_index", np.int32)
        # Brush hits index the current editable mesh, while the stack marker retains pre-edit IDs.
        fields = ((".source_vert", 'POINT', 'INT', "value", np.arange(1, len(mesh.vertices) + 1, dtype=np.int32)),
                  (".source_co", 'POINT', 'FLOAT_VECTOR', "vector", self.reference),
                  (".source_face", 'FACE', 'INT', "value", np.arange(1, len(mesh.polygons) + 1, dtype=np.int32)))
        changed = False
        for suffix, domain, kind, field, data in fields:
            key = self.prefix + suffix
            if np.array_equal(attribute(mesh, key, domain, kind), data):
                continue
            attr = mesh.attributes.get(key) or mesh.attributes.new(key, kind, domain)
            attr.data.foreach_set(field, data.ravel())
            changed = True
        if changed:
            mesh.update()

    def source_ids(self, surface, region, face_index):
        """Map displayed vertices in the dab, including samples between original controls."""
        count = len(self.reference)
        raw = attribute(surface, self.prefix + ".source_vert", 'POINT', 'INT')
        native = values(surface.vertices, "original_index", np.int32)
        candidate = native if raw is None else raw - 1
        valid = (candidate >= 0) & (candidate < count)
        native_match = valid & (native == candidate) if raw is not None else np.zeros(len(native), dtype=bool)
        ids = np.where(native_match, candidate, -1)
        uncertain = ~native_match & region
        if not uncertain.any():
            return ids

        # Subdivision interpolates integer attributes: an in-range number is not proof of
        # ownership. Require a native index or an unaltered reference position as a witness.
        ref = attribute(surface, self.prefix + ".source_co", 'POINT', 'FLOAT_VECTOR')
        if ref is not None:
            rows = np.flatnonzero(uncertain & valid)
            match = rows[np.all(ref[rows] == self.reference[candidate[rows]], axis=1)]
            ids[match] = candidate[match]

        # For an interpolated display vertex use only corners of its own source polygon.
        # In particular a nearby disconnected shell must never receive the weight.
        face_ids = attribute(surface, self.prefix + ".source_face", 'FACE', 'INT')
        if face_ids is None:
            if raw is None:
                return ids
            face_ids = values(surface.polygons, "original_index", np.int32)
        else:
            face_ids -= 1
        good_faces = (face_ids >= 0) & (face_ids < len(self.face_starts))
        if not good_faces.any():
            return ids
        loops = values(surface.loops, "vertex_index", np.int32)
        faces = np.repeat(np.where(good_faces, face_ids, -1), values(surface.polygons, "loop_total", np.int32))
        take = uncertain[loops] & (faces >= 0)
        source_face = np.full(len(ids), -1, np.int32)
        source_face[loops[take]] = faces[take]
        if good_faces[face_index]:
            source_face[list(surface.polygons[face_index].vertices)] = face_ids[face_index]
        rows = np.flatnonzero(uncertain & (source_face >= 0))
        sizes = self.face_sizes[source_face[rows]]
        for size in np.unique(sizes):
            points = rows[sizes == size]
            # Bound the temporary corner array even on dense meshes with large n-gons.
            batch = max(1, 65536 // int(size))
            for start in range(0, len(points), batch):
                chunk = points[start:start + batch]
                starts = self.face_starts[source_face[chunk]]
                corners = self.corners[starts[:, None] + np.arange(size)]
                # Disambiguate coincident vertices with different skinning, and also accept a
                # native point index corroborated by the source face if the point tag was lost.
                witnessed = ids[chunk] if raw is not None else native[chunk]
                owned = np.any(witnessed[:, None] == corners, axis=1)
                ids[chunk] = np.where(owned, witnessed, -1)
                if ref is not None and not owned.all():
                    generated = chunk[~owned]
                    choices = corners[~owned]
                    delta = self.reference[choices] - ref[generated, None, :]
                    nearest = np.einsum("ijk,ijk->ij", delta, delta).argmin(axis=1)
                    ids[generated] = choices[np.arange(len(generated)), nearest]
        return ids

    def connected(self, corners, inside):
        # Walk the displayed surface; coincident but disconnected layers stay separate.
        todo = list(corners)
        picked = []
        while todo:
            i = todo.pop()
            if inside[i]:
                inside[i] = False
                picked.append(i)
                todo.extend(self.neighbors[self.offsets[i]:self.offsets[i + 1]])
        return np.asarray(picked, dtype=np.intp)

    def sample(self, evaluated, face_index, location, radius, allowed, volume):
        surface = evaluated.data
        corners = np.asarray(surface.polygons[face_index].vertices, dtype=np.intp)
        coords = values(surface.vertices, "co", np.float32, 3)
        delta = (coords - np.asarray(location)) @ np.asarray(evaluated.matrix_world.to_3x3()).T
        squared = np.einsum("ij,ij->i", delta, delta)
        inside = squared < radius * radius
        if not volume:
            # Static source topology is available throughout a regular deformation stroke.
            # A geometry node can reorder edges even without changing the mesh size.
            if not self.direct or self.offsets is None:
                edges = values(surface.edges, "vertices", np.int32, 2)
                if (self.offsets is None or len(self.offsets) != len(coords) + 1
                        or not np.array_equal(edges, self.edges)):
                    self.edges = edges
                    self.offsets, self.neighbors = adjacency(edges, len(coords))
        if self.direct:
            inside &= allowed
            picks = np.flatnonzero(inside) if volume else self.connected(corners, inside)
            if not volume and not len(picks):
                closest = corners[squared[corners].argmin()]
                if allowed[closest]:
                    return np.array([closest]), np.zeros(1)
            return picks, np.sqrt(squared[picks])
        region = inside.copy()
        region[corners] = True
        ids = self.source_ids(surface, region, face_index)
        hit = corners[ids[corners] >= 0]
        if not len(hit):
            return np.empty(0, dtype=np.intp), np.empty(0)

        usable = inside & (ids >= 0) & allowed[np.maximum(ids, 0)]
        if volume:
            picks = np.flatnonzero(usable)
        else:
            picks = self.connected(hit, usable)
            if not len(picks):
                closest = hit[squared[hit].argmin()]
                if allowed[ids[closest]]:
                    return ids[[closest]], np.zeros(1)

        # A mirrored copy, a shell and its rim can all be in one dab. Apply the strongest
        # falloff to the source once; repeated writes would also corrupt normalization.
        unique, inverse = np.unique(ids[picks], return_inverse=True)
        distances = np.full(len(unique), np.inf)
        np.minimum.at(distances, inverse, squared[picks])
        return unique, np.sqrt(distances)
