# SPDX-License-Identifier: GPL-2.0-or-later
"""Topology operations in the local space of the editable Retopo Mesh."""

import bmesh


def from_mesh(mesh):
    bm = bmesh.new()
    bm.from_mesh(mesh)
    return bm


def write_mesh(bm, mesh):
    # Retopology selects vertices. Keep all three domains consistent when
    # returning to Blender's regular mesh editing tools.
    bm.select_mode = {'VERT'}
    bm.select_flush_mode()
    bm.normal_update()
    bm.to_mesh(mesh)
    mesh.update()


def unpack(bm):
    bm.verts.index_update()
    return (
        [v.co[:] for v in bm.verts],
        [tuple(v.index for v in e.verts) for e in bm.edges],
        [tuple(v.index for v in f.verts) for f in bm.faces],
        [v.index for v in bm.verts if v.select],
    )


def select(bm, verts):
    bm.select_history.clear()
    chosen = set(verts)
    for v in bm.verts:
        v.select = v in chosen
    bm.select_mode = {'VERT'}
    bm.select_flush_mode()


def edge(bm, a, b):
    return bm.edges.get((a, b)) or bm.edges.new((a, b))


def face(bm, verts, normal):
    if len(set(verts)) != len(verts):
        raise ValueError("A face needs distinct vertices")
    f = bm.faces.get(verts)
    if f is None:
        f = bm.faces.new(verts)
        f.normal_update()
        if f.normal.dot(normal(f.calc_center_median())) < 0:
            f.normal_flip()
    return f


def chain(edges):
    """Return an ordered open or closed chain, rejecting branches and disconnected pieces."""
    neighbors = {}
    for e in edges:
        a, b = e.verts
        neighbors.setdefault(a, []).append(b)
        neighbors.setdefault(b, []).append(a)
    if not neighbors or any(len(adj) > 2 for adj in neighbors.values()):
        return [], False
    ends = [v for v, adj in neighbors.items() if len(adj) == 1]
    ring = not ends
    order = [next(iter(neighbors)) if ring else ends[0]]
    previous = None
    while True:
        nxt = next((v for v in neighbors[order[-1]] if v != previous), None)
        if nxt is None or nxt == order[0]:
            break
        previous = order[-1]
        order.append(nxt)
    return (order, ring) if len(order) == len(neighbors) else ([], False)


def selected_chain(bm):
    return chain(e for e in bm.edges if e.select and len(e.link_faces) < 2)


def sample(points, count, closed=False):
    """Even arc-length samples including the endpoints of an open stroke."""
    path = list(points)
    if closed:
        path.append(path[0])
    lengths = [(b - a).length for a, b in zip(path, path[1:])]
    length = sum(lengths)
    if length < 1e-8 or count < 2:
        raise ValueError("Draw a longer stroke")
    j, offset = 0, 0.0
    result = []
    for i in range(count):
        distance = length * i / (count if closed else count - 1)
        while j + 1 < len(lengths) and offset + lengths[j] < distance:
            offset += lengths[j]
            j += 1
        t = (distance - offset) / lengths[j] if lengths[j] else 0.0
        result.append(path[j].lerp(path[j + 1], t))
    return result


def bridge(bm, before, after, closed, normal, rows=1, project=None):
    if len(before) != len(after):
        raise ValueError("Both rows need the same number of vertices")
    # Align open ends, or find the least-twisted cyclic correspondence.
    choices = [after, list(reversed(after))]
    if closed:
        choices = [row[k:] + row[:k] for row in choices for k in range(len(row))]
    after = min(choices, key=lambda row: sum((a.co - b.co).length_squared for a, b in zip(before, row)))
    previous = before
    for step in range(1, rows + 1):
        current = after if step == rows else [
            bm.verts.new(project(a.co.lerp(b.co, step / rows))) for a, b in zip(before, after)]
        for i in range(len(before) if closed else len(before) - 1):
            j = (i + 1) % len(before)
            face(bm, [previous[i], previous[j], current[j], current[i]], normal)
        previous = current


def add_row(bm, points, closed, normal, rows=1, project=None):
    prior, prior_closed = selected_chain(bm)
    if prior and prior_closed == closed and len(points) != len(prior):
        points = sample(points, len(prior), closed)
    row = [bm.verts.new(p) for p in points]
    for a, b in zip(row, row[1:]):
        edge(bm, a, b)
    if closed:
        edge(bm, row[-1], row[0])
    if prior and prior_closed == closed:
        bridge(bm, prior, row, closed, normal, rows, project)
    select(bm, row)
    return row


def contour(source, origin, plane_normal, count):
    # The cut is made in a detached copy of the evaluated source. Only the
    # connected section under the stroke is sampled (e.g. one finger).
    bm = bmesh.new()
    try:
        bm.from_mesh(source)
        cut = bmesh.ops.bisect_plane(
            bm, geom=[*bm.verts, *bm.edges, *bm.faces], dist=1e-6,
            plane_co=origin, plane_no=plane_normal,
        )["geom_cut"]
        pending = {e for e in cut if isinstance(e, bmesh.types.BMEdge)}
        sections = []
        while pending:
            group = {pending.pop()}
            todo = list(group)
            while todo:
                for v in todo.pop().verts:
                    for other in v.link_edges:
                        if other in pending:
                            pending.remove(other)
                            group.add(other)
                            todo.append(other)
            ordered, closed = chain(group)
            if ordered and closed:
                distance = min((v.co - origin).length_squared for v in ordered)
                sections.append((distance, ordered))
        if not sections:
            raise ValueError("Draw across a closed surface section")
        return sample([v.co for v in min(sections, key=lambda item: item[0])[1]], count, True)
    finally:
        bm.free()


def split_crossings(bm, crossings, project, *, endpoints=()):
    """Split crossed edges once and connect the entrance/exit in each traversed face."""
    borders = {}
    cut = list(endpoints)
    for v in endpoints:
        for face in v.link_faces:
            borders.setdefault(face, []).append(v)
    for e, start, t in crossings:
        linked = list(e.link_faces)
        if t < 0.001:
            v = start
        elif t > 0.999:
            v = e.other_vert(start)
        else:
            _, v = bmesh.utils.edge_split(e, start, t)
            v.co = project(v.co)
        cut.append(v)
        for f in linked:
            vs = borders.setdefault(f, [])
            if v not in vs:
                vs.append(v)
    for f, verts in borders.items():
        if len(verts) == 2 and not bm.edges.get(verts):
            bmesh.utils.face_split(f, *verts)
    select(bm, cut)
    return cut


def loop_crossings(first, start, t, *, visible_only=False):
    pending = [(first, start)]
    seen = {first}
    crossings = []
    while pending:
        e, a = pending.pop()
        crossings.append((e, a, t))
        for f in e.link_faces:
            if len(f.verts) != 4 or (visible_only and (f.hide or any(v.hide for v in f.verts))):
                continue
            opp = next(other for other in f.edges if not any(v in e.verts[:] for v in other.verts))
            if opp in seen or (visible_only and opp.hide):
                continue
            seen.add(opp)
            adjacent = next(side.other_vert(a) for side in f.edges if side != e and a in side.verts[:])
            pending.append((opp, adjacent))
    return crossings
