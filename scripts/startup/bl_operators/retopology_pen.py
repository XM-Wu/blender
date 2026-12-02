# SPDX-License-Identifier: GPL-2.0-or-later
"""Selection and incremental PolyPen edits in the output mesh's local space."""

from math import ceil, cos, pi, sin
from time import monotonic
import numpy as np
import bmesh
import retopology_geometry as topology
from mathutils import Vector, geometry
import gpu
from gpu_extras.batch import batch_for_shader


DOMAINS = ('VERT', 'EDGE', 'FACE')


def elements(mesh):
    return (mesh.vertices, mesh.edges, mesh.polygons)


SELECT_ATTRS = (".select_vert", ".select_edge", ".select_poly")


def mask(mesh, domain):
    attr = mesh.attributes.get(SELECT_ATTRS[domain])
    size = len(elements(mesh)[domain])
    if attr is None:
        return np.zeros(size, dtype=np.bool_)
    values = np.empty(size, dtype=np.bool_)
    attr.data.foreach_get("value", values)
    return values


def selection(mesh):
    return [set(np.flatnonzero(mask(mesh, d)).tolist()) for d in range(3)]


def set_selection(mesh, old, new):
    for d, (items, before, after) in enumerate(zip(elements(mesh), old, new)):
        removed, added = before - after, after - before
        if len(removed) + len(added) > 32:
            attr = mesh.attributes.get(SELECT_ATTRS[d])
            if attr is None:
                attr = mesh.attributes.new(SELECT_ATTRS[d], 'BOOLEAN', ('POINT','EDGE','FACE')[d])
            values = np.zeros(len(items), dtype=np.bool_)
            if after:
                values[list(after)] = True
            attr.data.foreach_set("value", values)
        else:
            for i in removed:
                items[i].select = False
            for i in added:
                items[i].select = True


def connected_selection(mesh, groups):
    verts, edges, faces = [set(group) for group in groups]
    for i in faces:
        face = mesh.polygons[i]
        verts.update(face.vertices)
        edges.update(mesh.loops[j].edge_index for j in face.loop_indices)
    for i in edges:
        verts.update(mesh.edges[i].vertices)
    return [verts, edges, faces]


def pick(mesh, surface, xy, boundary=False, *, exclude_vertex=-1, exclude_selected=False, vertex_radius=10):
    vi, ei, t = mesh.retopology_pick(surface.view.perspective_matrix @ surface.matrix,
                                     width=surface.region.width, height=surface.region.height,
                                     x=xy.x, y=xy.y, boundary=boundary, exclude_vertex=exclude_vertex,
                                     exclude_selected=exclude_selected, vertex_radius=vertex_radius)
    if vi >= 0 and not surface.visible(mesh.vertices[vi].co):
        vi = -1
    if ei >= 0:
        a, b = mesh.edges[ei].vertices
        co = mesh.vertices[a].co.lerp(mesh.vertices[b].co, t)
        if not surface.visible(surface.project(co)):
            ei = -1
    return vi, ei, t


def face_at(context, mesh, s, xy):
    if not mesh.polygons:
        return -1
    from . import retopology_mirror
    owner = context.object
    if any(m.type == 'MIRROR' and m.show_viewport and any(m.use_axis) for m in owner.modifiers):
        ok, co, _, i = retopology_mirror.base_face_at(owner, *s.ray(xy))
    else:
        ok, co, _, i = owner.evaluated_get(context.evaluated_depsgraph_get()).ray_cast(*s.ray(xy))
    if ok and 0 <= i < len(mesh.polygons) and not mesh.polygons[i].hide and s.visible(s.project(co)):
        return i
    return -1


def element_at(context, surface, xy, domain=None):
    mesh = context.object.data
    modes = context.scene.retopology_select_mode if domain is None else {DOMAINS[domain]}
    vi, ei, _ = pick(mesh, surface, xy, vertex_radius=14)
    if 'VERT' in modes and vi >= 0:
        return 0, vi
    if 'EDGE' in modes and ei >= 0:
        return 1, ei
    if 'FACE' in modes:
        fi = face_at(context, mesh, surface, xy)
        if fi >= 0:
            return 2, fi
    return None


_preceding_click = None


def clear_preceding_click():
    global _preceding_click
    _preceding_click = None


def select(context, s, path, extend, *, force_box=False, track_double=False, add_only=False):
    global _preceding_click
    mesh = context.object.data
    modes = context.scene.retopology_select_mode
    hits = [set(), set(), set()]
    a, b = path[0], path[-1]
    box = force_box or (a-b).length > 5
    if box:
        def inside(co):
            p = s.screen(co)
            return (p is not None and min(a.x,b.x) <= p.x <= max(a.x,b.x) and
                    min(a.y,b.y) <= p.y <= max(a.y,b.y) and s.visible(s.project(co)))
        if 'VERT' in modes:
            hits[0].update(v.index for v in mesh.vertices if not v.hide and inside(v.co))
        if 'EDGE' in modes:
            hits[1].update(e.index for e in mesh.edges if not e.hide and
                           inside(sum((mesh.vertices[i].co for i in e.vertices), Vector()) * .5))
        if 'FACE' in modes:
            hits[2].update(f.index for f in mesh.polygons if not f.hide and inside(f.center))
    else:
        hit = element_at(context, s, b)
        if hit is not None:
            domain, index = hit
            hits[domain].add(index)
    before = selection(mesh)
    if extend:
        hits = toggle_selection(mesh, before, hits, toggle=not box and not add_only)
    after = connected_selection(mesh, hits)
    # The first physical click runs the normal pick before WM recognizes a
    # double-click. Retain its selection delta for native extend/deselect and
    # repeated boundary cycling. Never retain pointers to mesh elements.
    _preceding_click = None
    if track_double and not box:
        removed = [a-b for a,b in zip(before,after)]
        added = [b-a for a,b in zip(before,after)]
        _preceding_click = (mesh.session_uid, monotonic(), path[-1].copy(), removed, added)
    set_selection(mesh, before, after)
    previous = bmesh.utils._mesh_path_anchor(mesh)
    clicked = None if box else hit
    if clicked is not None and clicked[1] in after[clicked[0]]:
        anchor = clicked
    elif extend and previous and previous[1] in after[previous[0]]:
        anchor = previous
    else:
        anchor = (-1, -1)
    bmesh.utils._mesh_path_anchor(mesh, *anchor)
    mesh.update_gpu_tag()


def toggle_selection(mesh, before, hits, *, toggle):
    # Edges and faces imply their boundary elements. Strip those before toggling
    # so removing a component doesn't immediately select it again on flush.
    verts, edges, faces = before
    implied_verts, _, _ = connected_selection(mesh, [(), edges, faces])
    face_edges = connected_selection(mesh, [(), (), faces])[1]
    explicit = [verts - implied_verts, edges - face_edges, faces.copy()]
    for domain, group in enumerate(hits):
        removed = (group & before[domain]) if toggle else set()
        explicit[domain].difference_update(removed)
        explicit[domain].update(group - removed)
        if domain == 0 and removed:
            explicit[1] = {i for i in explicit[1] if not removed.intersection(mesh.edges[i].vertices)}
            explicit[2] = {i for i in explicit[2] if not removed.intersection(mesh.polygons[i].vertices)}
        elif domain == 1 and removed:
            explicit[2] = {i for i in explicit[2]
                           if not any(mesh.loops[j].edge_index in removed for j in mesh.polygons[i].loop_indices)}
    return explicit


def vertex_path_edges(mesh, path):
    # A path that bends around a quad may also have a chord. Only the edges
    # between consecutive path vertices belong to the strip.
    if len(path) < 2:
        return set()
    order = np.full(len(mesh.vertices), -2, dtype=np.int32)
    order[list(path)] = np.arange(len(path), dtype=np.int32)
    edges = np.empty((len(mesh.edges), 2), dtype=np.int32)
    mesh.edges.foreach_get("vertices", edges.ravel())
    a, b = order[edges.T]
    return set(np.flatnonzero((a >= 0) & (b >= 0) & (np.abs(a-b) == 1)).tolist())


def select_loop(context, surface, xy, *, extend=False, deselect=False):
    mesh = context.object.data
    modes = context.scene.retopology_select_mode
    vi, ei, t = pick(mesh, surface, xy, vertex_radius=14)
    fi = face_at(context, mesh, surface, xy) if 'FACE' in modes else -1
    if ei < 0 and fi >= 0:
        # A large face may be wider than the edge hit radius. Use its nearest
        # projected side so moving the pointer across the face picks the other loop.
        best = float("inf")
        for loop_index in mesh.polygons[fi].loop_indices:
            edge = mesh.edges[mesh.loops[loop_index].edge_index]
            a, b = (surface.screen(mesh.vertices[i].co) for i in edge.vertices)
            if a is None or b is None or edge.hide:
                continue
            axis = b - a
            fraction = max(0, min(1, (xy - a).dot(axis) / max(axis.length_squared, 1e-10)))
            distance = (xy - a.lerp(b, fraction)).length_squared
            if distance < best:
                ei, t, best = edge.index, fraction, distance
    if ei < 0:
        return False
    global _preceding_click
    previous = _preceding_click
    _preceding_click = None
    if previous is not None:
        uid, when, first_xy, removed, added = previous
        if (uid == mesh.session_uid and monotonic() - when <= context.preferences.inputs.mouse_double_click_time / 1000
                and (first_xy - xy).length <= context.preferences.inputs.drag_threshold_mouse + 1):
            now = selection(mesh)
            if all(extra <= selected and not (lost & selected)
                   for selected, extra, lost in zip(now, added, removed)):
                # Restoring into a different topology is never valid.
                restored = [(s - extra) | lost for s, extra, lost in zip(now, added, removed)]
                if all(not group or max(group) < len(items) for group, items in zip(restored, elements(mesh))):
                    set_selection(mesh, now, restored)
    mode = sum(1 << d for d, domain in enumerate(DOMAINS) if domain in modes)
    if not mesh.retopology_select_loop(ei, mode, extend=extend, deselect=deselect):
        return False
    if deselect:
        anchor = (-1, -1)
    elif 'FACE' in modes and fi >= 0 and mesh.polygons[fi].select:
        anchor = (2, fi)
    elif 'EDGE' in modes and mesh.edges[ei].select:
        anchor = (1, ei)
    elif 'VERT' in modes:
        anchor = (0, mesh.edges[ei].vertices[int(t > .5)])
    else:
        anchor = (-1, -1)
    bmesh.utils._mesh_path_anchor(mesh, *anchor)
    mesh.update_gpu_tag()
    return True


def select_path(context, surface, xy):
    mesh = context.object.data
    modes = context.scene.retopology_select_mode
    before = selection(mesh)
    anchor = bmesh.utils._mesh_path_anchor(mesh)
    if not anchor or DOMAINS[anchor[0]] not in modes or anchor[1] not in before[anchor[0]]:
        # An existing selected edge/face may have been made by another tool.
        anchor = next(((d, next(iter(before[d]))) for d in (2, 1, 0)
                       if DOMAINS[d] in modes and len(before[d]) == 1), None)
    hit = element_at(context, surface, xy, anchor[0] if anchor else None)
    if hit is None:
        return False
    domain, destination = hit
    path = ()
    if anchor and anchor != hit:
        path = bmesh.utils._mesh_shortest_path(mesh, domain, anchor[1], destination)
    path = path or (destination,)
    hits = [set(), set(), set()]
    hits[domain].update(path)
    # Native Edit Mode selects the whole path unless every element is already
    # selected; acting on a fully selected path toggles that path off.
    deselect = hits[domain] <= before[domain]
    if domain == 0 and not deselect:
        hits[1] = vertex_path_edges(mesh, path)
    explicit = toggle_selection(mesh, before, hits, toggle=deselect)
    after = connected_selection(mesh, explicit)
    set_selection(mesh, before, after)
    bmesh.utils._mesh_path_anchor(mesh, *(hit if destination in after[domain] else (-1, -1)))
    mesh.update_gpu_tag()
    return True


def snap_position(mesh, target, fallback):
    vi, ei, t = target
    if vi >= 0:
        return mesh.vertices[vi].co.copy()
    if ei >= 0:
        a, b = mesh.edges[ei].vertices
        return mesh.vertices[a].co.lerp(mesh.vertices[b].co, t)
    return fallback


def plan(mesh, s, xy, mode, *, target_snap=False):
    """One description for both the hover drawing and the committed edit."""
    old = selection(mesh)
    vs, es, fs = old
    snap = pick(mesh, s, xy)
    source_vertex = s.target_vertex(xy) if target_snap and max(snap[:2]) < 0 else None
    hit = source_vertex if source_vertex is not None else s.hit(xy)
    point = snap_position(mesh, snap, hit)
    if point is None:
        return None
    count = len(mesh.vertices)
    new, splits, markers = [], {}, [source_vertex] if source_vertex is not None else []
    complex_edit = bool(mesh.shape_keys)

    def endpoint(co, target):
        nonlocal complex_edit
        vi, ei, factor = target
        if vi >= 0 or ei >= 0:
            complex_edit = True
            markers.append(co)
        if vi >= 0:
            return vi
        i = count + len(new)
        if ei >= 0:
            splits[i] = (ei, factor)
        new.append(co)
        return i

    v, edge, t = snap
    polygon, line, known = [], [], {}
    replaced = None
    base = next(iter(es)) if len(es) == 1 and len(vs) == 2 else -1
    if v >= 0 and v in vs:
        tip = endpoint(point, snap)
        selected = [tip]
    elif base >= 0 and mode != 'VERTEX' and (v >= 0 or edge != base):
        a, b = mesh.edges[base].vertices
        known[tuple(sorted((a, b)))] = base
        if mode != 'EDGE' and mesh.edges[base].face_count >= 2:
            return None
        if (v < 0 and edge >= 0 and mode not in {'EDGE', 'TRI'} and mesh.edges[edge].face_count < 2
                and not vs.intersection(mesh.edges[edge].vertices)):
            c, d = mesh.edges[edge].vertices
            ca, cb, cc, cd = (mesh.vertices[i].co for i in (a, b, c, d))
            if (ca-cc).length_squared + (cb-cd).length_squared > (ca-cd).length_squared + (cb-cc).length_squared:
                c, d = d, c
            polygon, selected = [a, b, d, c], [c, d]
            markers.extend(mesh.vertices[i].co.copy() for i in selected)
            complex_edit = True
            tip = c
        elif mode == 'QUAD':
            # The mouse places the center unless it explicitly snaps a corner.
            span = mesh.vertices[b].co - mesh.vertices[a].co
            corners = [s.project(point - span * .5), s.project(point + span * .5)]
            fixed = -1
            if v >= 0 or edge >= 0 or source_vertex is not None:
                fixed = min(range(2), key=lambda k: (mesh.vertices[(a,b)[k]].co - point).length_squared)
                corners[fixed] = point
                corners[1-fixed] = s.project(point + (span if fixed == 0 else -span))
            row = []
            for k, co in enumerate(corners):
                pixels = s.screen(co)
                target = snap if k == fixed else (
                    pick(mesh, s, pixels, exclude_selected=True) if pixels is not None else (-1, -1, 0))
                row.append(endpoint(snap_position(mesh, target, co), target))
            if len(set([a, b, *row])) != 4:
                return None
            polygon, selected = [a, b, row[1], row[0]], row
            tip = row[0]
        else:
            tip = endpoint(point, snap)
            polygon = [] if mode == 'EDGE' else [a, b, tip]
            selected = polygon[:] if mode == 'MIXED' else [b, tip] if polygon else [tip]
    else:
        tip = endpoint(point, snap)
        selected = [tip]
    if v not in vs and mode == 'MIXED' and len(fs) == 1 and len(vs) == 3:
        face_id = next(iter(fs))
        face = mesh.polygons[face_id]
        ids = list(face.vertices)
        if len(ids) == 3:
            loop_edges = [mesh.loops[i].edge_index for i in face.loop_indices]
            boundary = [k for k, e in enumerate(loop_edges) if mesh.edges[e].face_count == 1]
            def distance(k):
                a, b = (s.screen(mesh.vertices[ids[j % 3]].co) for j in (k,k+1))
                if a is None or b is None:
                    return float("inf")
                axis = b-a
                return (xy-a.lerp(b,max(0,min(1,(xy-a).dot(axis)/max(1e-9,axis.length_squared))))).length
            if not boundary and not (edge in loop_edges and v < 0):
                return None
            if edge in loop_edges and v < 0:
                k = loop_edges.index(edge)
            else:
                k = min(boundary, key=distance)
            a,b,c = ids[k],ids[(k+1)%3],ids[(k+2)%3]
            polygon, selected = [a,tip,b,c], [tip,b]
            replaced = (face_id,loop_edges[k])
            known = {tuple(sorted((ids[j],ids[(j+1)%3]))): e for j,e in enumerate(loop_edges)}
            # Existing per-corner data must follow its original vertex.
            complex_edit |= (face_id != len(mesh.polygons)-1 or any(
                attr.domain == 'CORNER' and attr.name not in {'.corner_vert','.corner_edge'}
                for attr in mesh.attributes))
    elif v not in vs and len(vs) == 1 and mode != 'VERTEX':
        a = next(iter(vs))
        if a != tip:
            line = [a,tip]
            selected = [tip] if mode == 'EDGE' else line[:]
    def coord(i):
        return mesh.vertices[i].co.copy() if i < count else new[i-count]
    if polygon and len(set(polygon)) == len(polygon):
        if geometry.normal([coord(i) for i in polygon]).dot(s.normal(point)) < 0:
            polygon.reverse()
    return dict(old=old, new=new, line=line, polygon=polygon, selected=selected, known=known,
                replaced=replaced, complex=complex_edit, coords=[coord(i) for i in polygon or line or selected],
                anchors=[mesh.vertices[i].co.copy() for i in sorted(vs)] if len(vs) <= 4 else [],
                point=point, tip=tip, splits=splits, markers=markers)


def split_targets(bm, mesh, specs):
    """Split each original edge in parameter order, preserving its faces and corner layers."""
    bm.edges.ensure_lookup_table()
    grouped = {}
    for key, (ei, t) in specs.items():
        grouped.setdefault(ei, []).append((t, key))
    # Resolve every original index before BMesh changes its element tables.
    originals = {ei: bm.edges[ei] for ei in grouped}
    result = {}
    for ei, cuts in grouped.items():
        edge = originals[ei]
        near, far = edge.verts
        if near.index != mesh.edges[ei].vertices[0]:
            near, far = far, near
        previous = 0.0
        for t, key in sorted(cuts):
            if t <= previous + 1e-6:
                result[key] = near
            elif t >= 1 - 1e-6:
                result[key] = far
            else:
                _, near = bmesh.utils.edge_split(edge, near, (t-previous)/(1-previous))
                result[key] = near
                edge = bm.edges.get((near, far))
                previous = t
    return result


def connect(bm, a, b):
    if a == b or bm.edges.get((a,b)):
        return
    common_face = next((f for f in a.link_faces if b in f.verts[:]), None)
    if common_face:
        bmesh.utils.face_split(common_face, a, b)
    else:
        bm.edges.new((a,b))


def append_connected(mesh, p):
    bm = topology.from_mesh(mesh)
    try:
        count = len(mesh.vertices)
        bm.verts.ensure_lookup_table()
        used = set(p['polygon']) | set(p['line']) | set(p['selected'])
        verts = {i: bm.verts[i] for i in used if i < count}
        if p['replaced']:
            fi, ei = p['replaced']
            bm.faces.ensure_lookup_table()
            bm.edges.ensure_lookup_table()
            face, side = bm.faces[fi], bm.edges[ei]
        verts.update(split_targets(bm, mesh, p['splits']))
        for i, co in enumerate(p['new'], count):
            if i not in verts:
                verts[i] = bm.verts.new(co)
        if p['replaced']:
            tip = verts[p['tip']]
            if tip not in face.verts[:]:
                _, added = bmesh.utils.edge_split(side, side.verts[0], .5)
                added.co = tip.co
                bmesh.ops.weld_verts(bm, targetmap={added: tip})
        elif p['polygon']:
            corners = [verts[i] for i in p['polygon']]
            if len(set(corners)) != len(corners):
                raise ValueError("Snap to distinct corners")
            if not bm.faces.get(corners):
                sides = (bm.edges.get((v,corners[i-1])) for i,v in enumerate(corners))
                if any(e is not None and len(e.link_faces) >= 2 for e in sides):
                    raise ValueError("This edge already has two faces")
                bm.faces.new(corners)
        elif p['line']:
            connect(bm, *(verts[i] for i in p['line']))
        topology.select(bm, [verts[i] for i in p['selected']])
        topology.write_mesh(bm, mesh)
    finally:
        bm.free()


def weld_drag(mesh, source, target, groups):
    vi, ei, t = target
    bm = topology.from_mesh(mesh)
    try:
        bm.verts.ensure_lookup_table()
        moved = bm.verts[source]
        selected = [bm.verts[i] for i in groups[0] if i != source]
        dest = bm.verts[vi] if vi >= 0 else split_targets(bm, mesh, {0: (ei,t)})[0]
        bmesh.ops.weld_verts(bm, targetmap={moved: dest})
        keep = [v for v in selected if v.is_valid]
        if source in groups[0]:
            keep.append(dest)
        topology.select(bm, keep)
        topology.write_mesh(bm, mesh)
    finally:
        bm.free()


def append(mesh, p):
    """Append only the affected Mesh domains; existing attributes stay on their elements."""
    if p['complex']:
        append_connected(mesh, p)
        return
    old = p['old']
    start = len(mesh.vertices)
    if p['new']:
        mesh.vertices.add(len(p['new']))
        for i, co in enumerate(p['new'], start):
            mesh.vertices[i].co = co
            old[0].add(i)  # Blender selects newly allocated elements.
    face = p['polygon']
    line = p['line']
    pairs = list(zip(face,face[1:]+face[:1])) if face else ([tuple(line)] if line else [])
    edges = p['known'].copy()
    if p['replaced']:
        _, reused = p['replaced']
        a = face.index(start)
        pair = tuple(sorted((start, face[a-1])))
        edges = {k:v for k,v in edges.items() if v != reused}
        mesh.edges[reused].vertices = pair
        edges[pair] = reused
    missing = [tuple(sorted(pair)) for pair in pairs if tuple(sorted(pair)) not in edges]
    if missing:
        first = len(mesh.edges)
        mesh.edges.add(len(missing))
        for i,pair in enumerate(missing, first):
            mesh.edges[i].vertices = pair
            edges[pair] = i
            old[1].add(i)
    out_faces = set()
    if face:
        if p['replaced']:
            fi = p['replaced'][0]
            offset = mesh.polygons[fi].loop_start
            mesh.loops.add(1)
        else:
            fi, offset = len(mesh.polygons), len(mesh.loops)
            mesh.polygons.add(1)
            mesh.loops.add(len(face))
            mesh.polygons[fi].loop_start = offset
            old[2].add(fi)
        for j, (a,b) in enumerate(pairs, offset):
            mesh.loops[j].vertex_index = a
            mesh.loops[j].edge_index = edges[tuple(sorted((a,b)))]
        if set(face) == set(p['selected']):
            out_faces.add(fi)
    out_v = set(p['selected'])
    out_e = {e for pair,e in edges.items() if set(pair) <= out_v}
    set_selection(mesh, old, [out_v,out_e,out_faces])
    mesh.update()


def draw_preview(s, p):
    if not p:
        return
    points = [s.screen(co) for co in p['coords']]
    anchors = [s.screen(co) for co in p['anchors']]
    tip = s.screen(p['point'])
    if tip is None or any(co is None for co in points):
        return
    pairs = list(zip(points, points[1:]))
    if p['polygon'] and len(points) >= 3:
        pairs.append((points[-1], points[0]))
    draw_guides(pairs, anchors, tip, fill=points if p['polygon'] else (), replaced=p['replaced'],
                snapped=[s.screen(co) for co in p['markers']], insertion=True)


def draw_guides(pairs, anchors, tip, *, fill=(), replaced=False, targets=(), snapped=(), insertion=False):
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    stroke = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
    def draw(kind, pts, color, width=1.8):
        if pts:
            sh = stroke if kind in {'LINES', 'LINE_STRIP'} else shader
            sh.bind()
            if sh == stroke:
                sh.uniform_float("viewportSize", gpu.state.viewport_get()[2:])
                sh.uniform_float("lineWidth", width)
            sh.uniform_float("color", color)
            batch_for_shader(sh, kind, {"pos": [(v.x,v.y,0) for v in pts]}).draw(sh)
    blend = gpu.state.blend_get()
    gpu.state.blend_set('ALPHA')
    try:
        if len(fill) >= 3:
            draw('TRIS',[v for i in range(1,len(fill)-1) for v in (fill[0],fill[i],fill[i+1])],
                 (1,.46,.04,.28))
        if replaced and len(anchors)==3 and all(v is not None for v in anchors):
            draw('LINES',[v for pair in zip(anchors,anchors[1:]+anchors[:1]) for v in pair],(1,.60,.02,.9))
        segments = []
        for a,b in pairs:
            length = (b-a).length
            if length < .1:
                continue
            for i in range(0,ceil(length),9):
                segments.extend((a.lerp(b,i/length),a.lerp(b,min(1,(i+4.5)/length))))
        if insertion and not segments:
            # The first insertion has no predecessor. Give Ctrl an immediate dashed cursor.
            for i in range(0, 16, 2):
                segments.extend(tip + Vector((cos(j*pi/8), sin(j*pi/8))) * 8 for j in (i, i+1))
        draw('LINES',segments,(1,.92,.015,1),2.2)
        rings = []
        for center in (*anchors, *targets):
            if center is not None:
                circle = [center+Vector((cos(i*pi/10),sin(i*pi/10)))*5 for i in range(21)]
                rings.extend(v for pair in zip(circle,circle[1:]) for v in pair)
        draw('LINES',rings,(1,.91,.025,1),2.0)
        for center in snapped:
            if center is not None:
                circle = [center + Vector((cos(i*pi/12), sin(i*pi/12))) * 8 for i in range(25)]
                draw('LINE_STRIP', circle, (0.3, 1.0, 0.66, 1))

        draw('LINES',[tip+Vector(d) for d in ((-7,0),(7,0),(0,-7),(0,7))],(1,.98,.72,1),1.25)
    finally:
        gpu.state.blend_set(blend)
