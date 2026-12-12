# SPDX-License-Identifier: GPL-2.0-or-later
"""UV orientation, mirror, edge-chain straightening and island rectangularization."""
import math
import bpy
import bmesh
from collections import defaultdict, deque
from mathutils import Vector
from mathutils.geometry import box_fit_2d
from bpy.props import EnumProperty, PointerProperty
from bpy_extras.bmesh_utils import bmesh_linked_uv_islands
from .uvcalc_transform import is_face_uv_selected_fn_from_context, is_loop_edge_uv_selected_fn_from_context


MODES = (
    ('ORIENT_H', 'Orient Horizontally', 'Rotate island long side to U'),
    ('ORIENT_V', 'Orient Vertically', 'Rotate island long side to V'),
    ('ORIENT_3D', 'Align UV to 3D', 'Orient selected islands using the main 3D axis, falling back when it has no stable tangent direction'),
    ('ROTATE_CW', 'Rotate Clockwise 90°', 'Rotate each selected island clockwise 90 degrees around its bounds center'),
    ('ROTATE_CCW', 'Rotate Counterclockwise 90°', 'Rotate each selected island counterclockwise 90 degrees around its bounds center'),
    ('ROTATE_180', 'Rotate 180°', 'Rotate each selected island 180 degrees around its bounds center'),
    ('STRAIGHT', 'Straighten', 'Straighten selected open edge chains between their endpoints'),
    ('STRAIGHT_H', 'Straighten Horizontally', 'Straighten selected open edge chains along U'),
    ('STRAIGHT_V', 'Straighten Vertically', 'Straighten selected open edge chains along V'),
    ('RECT_H', 'Rectangularize Horizontally', 'Rectify selected face regions along U, pick four island corners, or straighten an open chain along U'),
    ('RECT_V', 'Rectangularize Vertically', 'Rectify selected face regions along V, pick four island corners, or straighten an open chain along V'),
    ('FLIP_U', 'Flip U', 'Mirror selected UVs horizontally around their bounds center per island'),
    ('FLIP_V', 'Flip V', 'Mirror selected UVs vertically around their bounds center per island'),
)

AXES = (('X','+X',''),('Y','+Y',''),('Z','+Z',''),
        ('NEG_X','−X',''),('NEG_Y','−Y',''),('NEG_Z','−Z',''))
TARGET_ANGLES = {'POS_U':0.0, 'NEG_U':math.pi, 'POS_V':math.pi/2, 'NEG_V':-math.pi/2}


class UVToolsOrientationSettings(bpy.types.PropertyGroup):
    mirror_axis: EnumProperty(
        name="Mesh Mirror Axis",
        description="Local mesh axis used to pair symmetric faces",
        items=[(axis, axis, "") for axis in "XYZ"],
        default='X',
    )
    reference: EnumProperty(name='Reference', default='BOUNDS', items=(
        ('BOUNDS','UV Shape','Orient the UV bounding rectangle'),
        ('EDGES','Selected Edges','Use selected UV edges to orient the whole island without deforming it'),
        ('GEOMETRY','3D Direction','Use model-space directions to orient the whole island')))
    axis: EnumProperty(name='Main Axis', items=AXES, default='Z')
    fallback_axis: EnumProperty(name='Fallback', items=AXES, default='Y')
    space: EnumProperty(name='Space', items=(('LOCAL','Local','Object local axes'),('WORLD','World','World axes including object transforms')), default='LOCAL')
    target: EnumProperty(name='Target', default='POS_V', items=(
        ('POS_U','+U',''),('NEG_U','−U',''),('POS_V','+V',''),('NEG_V','−V','')))


def rotate_points(points, angle):
    center = Vector(((min(p.x for p in points)+max(p.x for p in points))/2,
                     (min(p.y for p in points)+max(p.y for p in points))/2))
    c, s = math.cos(angle), math.sin(angle)
    return [center+Vector((c*(p.x-center.x)-s*(p.y-center.y),
                           s*(p.x-center.x)+c*(p.y-center.y))) for p in points]


def selected_edge_angle(faces, layer, selected, vertical):
    ids, _, _ = nodes_for(faces, layer)
    seen = set()
    cosine = sine = total = 0.0
    for face in faces:
        for loop in face.loops:
            if not selected(loop):
                continue
            other = loop.link_loop_next
            key = tuple(sorted((ids[loop], ids[other])))
            if key in seen:
                continue
            seen.add(key)
            direction = other[layer].uv-loop[layer].uv
            length = direction.length
            if length < 1e-12:
                continue
            angle = math.atan2(direction.y, direction.x)
            cosine += length*math.cos(2*angle)
            sine += length*math.sin(2*angle)
            total += length
    if total <= 1e-12 or math.hypot(cosine,sine) < total*1e-4:
        raise ValueError('Select a clear UV edge direction; perpendicular or collapsed selections are ambiguous')
    angle = (math.pi/2 if vertical else 0.0)-math.atan2(sine,cosine)/2
    # Edges have no intrinsic forward direction: prefer the smallest rigid rotation.
    return (angle+math.pi/2) % math.pi-math.pi/2


def geometry_axis_direction(triangles, layer, axis, matrix=None):
    """Area-weighted tangent gradients, normalized to avoid UV density dominating direction.

    Return None for a normal-to-surface axis or incoherent folded geometry. This
    is our implementation, not a reproduction of RizomUV's proprietary solver.
    """
    direction = Vector((0,0))
    total_area = weight_sum = 0.0
    index = {'X':0,'Y':1,'Z':2}[axis[-1]]
    sign = -1 if axis.startswith('NEG_') else 1
    axis_vector = Vector(tuple(sign if i == index else 0 for i in range(3)))
    for tri in triangles:
        p = [matrix @ loop.vert.co if matrix is not None else loop.vert.co for loop in tri]
        a, b = p[1]-p[0], p[2]-p[0]
        normal = a.cross(b)
        area = normal.length*.5
        total_area += area
        if area < 1e-12 or normal.length < (a.length_squared+b.length_squared)*1e-8:
            continue
        normal.normalize()
        relevance = (axis_vector-normal*axis_vector.dot(normal)).length
        if relevance < 1e-6:
            continue
        u, v = tri[1][layer].uv-tri[0][layer].uv, tri[2][layer].uv-tri[0][layer].uv
        determinant = u.x*v.y-u.y*v.x
        if abs(determinant) <= max(u.length_squared+v.length_squared,1e-20)*1e-8:
            continue
        h1,h2 = a.dot(axis_vector),b.dot(axis_vector)
        gradient = Vector(((h1*v.y-h2*u.y)/determinant,(u.x*h2-v.x*h1)/determinant))
        if gradient.length < 1e-12:
            continue
        weight = area*relevance
        direction += gradient.normalized()*weight
        weight_sum += weight
    if weight_sum < max(total_area*1e-6,1e-12) or direction.length < weight_sum*.1:
        return None
    return direction.normalized()


def orient(points, vertical):
    center = (Vector((min(p.x for p in points), min(p.y for p in points))) +
              Vector((max(p.x for p in points), max(p.y for p in points)))) * 0.5
    def rotate(angle):
        c, s = math.cos(angle), math.sin(angle)
        return [Vector((c*(p.x-center.x)-s*(p.y-center.y),
                        s*(p.x-center.x)+c*(p.y-center.y))) + center for p in points]
    angle = box_fit_2d(points)
    # box_fit_2d returns the angle applied to the input coordinates.
    result = rotate(angle)
    width = max(p.x for p in result)-min(p.x for p in result)
    height = max(p.y for p in result)-min(p.y for p in result)
    if (vertical and width > height) or (not vertical and height > width):
        result = rotate(angle + math.pi/2)
    return result


def nodes_for(faces, layer):
    nodes, loops, coordinates = {}, defaultdict(list), {}
    for face in faces:
        for loop in face.loops:
            key = (loop.vert.index, tuple(loop[layer].uv))
            node = nodes.setdefault(key, len(nodes))
            loops[node].append(loop)
            coordinates[node] = loop[layer].uv.copy()
    return {loop: node for node, items in loops.items() for loop in items}, loops, coordinates


def grid_pentagon(face, ids, loops, triangles):
    """Identify a subdivided side shared by two cells or exposed by the selection."""
    candidates = []
    for loop in face.loops:
        n = ids[loop]
        a, b = ids[loop.link_loop_prev], ids[loop.link_loop_next]
        if any(len(l.face.verts) != 5 or {ids[l.link_loop_prev], ids[l.link_loop_next]} != {a, b}
               for l in loops[n]):
            continue
        p = loop.vert.co
        pa, pb = loop.link_loop_prev.vert.co, loop.link_loop_next.vert.co
        angle = (pa - p).angle(pb - p, 0.0)
        if angle >= 3 * math.pi / 4:
            candidates.append((angle, loop))
    if not candidates:
        raise ValueError('Pentagon does not have a subdivided grid edge')
    loop = max(candidates, key=lambda item: item[0])[1]
    n = ids[loop]
    a, b = ids[loop.link_loop_prev], ids[loop.link_loop_next]
    # The mesh tessellator may clip a triangle made of these three points.
    # That triangle needs the original bend on its side of the chord.
    ear = any({ids[l] for l in tri} == {a, n, b} for tri in triangles[face])
    return n, a, b, ear


def rectangle(faces, layer, triangles=None):
    ids, loops, old = nodes_for(faces, layer)
    polygons = [[ids[l] for l in face.loops] for face in faces]
    quads = []
    splits = {}
    for face, polygon in zip(faces, polygons):
        if len(polygon) == 4:
            quads.append(polygon)
        elif len(polygon) == 5 and triangles is not None:
            n, a, b, ear = grid_pentagon(face, ids, loops, triangles)
            quads.append([i for i in polygon if i != n])
            if ear or n not in splits:
                splits[n] = (a, b, ear)
        else:
            raise ValueError('Rectangularize requires a regular quad island')
    neighbors = defaultdict(list)
    for i, quad in enumerate(quads):
        for j in range(4):
            neighbors[tuple(sorted((quad[j], quad[(j+1)%4])))].append(i)
    if any(len(items) > 2 for items in neighbors.values()):
        raise ValueError('Non-manifold UV island')
    grid = dict(zip(quads[0], ((0, 0), (1, 0), (1, 1), (0, 1))))
    queue, done = deque([0]), {0}
    while queue:
        fi = queue.popleft()
        q = quads[fi]
        for j in range(4):
            a, b, inside = q[j], q[(j+1)%4], q[(j+3)%4]
            for ni in neighbors[tuple(sorted((a, b)))]:
                if ni in done:
                    continue
                other = quads[ni]
                k = other.index(b)
                if other[(k+1)%4] != a:
                    raise ValueError('Inconsistent quad winding')
                offset = (grid[a][0]-grid[inside][0], grid[a][1]-grid[inside][1])
                for node, base in ((other[(k+2)%4], a), (other[(k+3)%4], b)):
                    value = (grid[base][0]+offset[0], grid[base][1]+offset[1])
                    if node in grid and grid[node] != value:
                        raise ValueError('Island has an incompatible loop or pole; add a seam')
                    grid[node] = value
                done.add(ni)
                queue.append(ni)
    if len(done) != len(quads) or len(set(grid.values())) != len(grid):
        raise ValueError('Island is not a rectangular quad grid')
    if splits.keys() & grid.keys():
        raise ValueError('Inconsistent subdivided grid edge')
    xs, ys = [v[0] for v in grid.values()], [v[1] for v in grid.values()]
    nx, ny = max(xs)-min(xs), max(ys)-min(ys)
    if nx*ny != len(quads):
        raise ValueError('Island has holes or a non-rectangular boundary')
    lengths = (defaultdict(list), defaultdict(list))
    for a, b in neighbors:
        x, y = grid[a], grid[b]
        axis = 0 if x[0] != y[0] else 1
        distance = (loops[a][0].vert.co-loops[b][0].vert.co).length
        lengths[axis][min(x[axis], y[axis])].append(distance)
    axes = []
    for axis, values in enumerate((xs, ys)):
        positions = {min(values): 0.0}
        for i in range(min(values), max(values)):
            samples = lengths[axis][i]
            positions[i+1] = positions[i] + sum(samples)/len(samples)
        axes.append(positions)
    result = {n: Vector((axes[0][xy[0]], axes[1][xy[1]])) for n, xy in grid.items()}
    for n, (a, b, ear) in splits.items():
        pa, p, pb = (loops[i][0].vert.co for i in (a, n, b))
        chord = pb - pa
        if chord.length_squared == 0:
            raise ValueError('Collapsed grid edge')
        t = (p - pa).length / ((p - pa).length + (pb - p).length)
        result[n] = result[a].lerp(result[b], t)
        if ear:
            # The logical quad winds counter-clockwise in grid coordinates.
            # Restore the triangle altitude to the outside of its directed edge.
            edge = result[b] - result[a]
            altitude_ratio = chord.cross(p - pa).length / chord.length_squared
            result[n] += Vector((edge.y, -edge.x)) * altitude_ratio

    def signed_area(coords, polygon):
        origin = coords[polygon[0]]
        return sum((coords[a] - origin).cross(coords[b] - origin)
                   for a, b in zip(polygon[1:], polygon[2:])) * 0.5

    old_area = sum(abs(signed_area(old, p)) for p in polygons)
    new_area = sum(abs(signed_area(result, p)) for p in polygons)
    if min(old_area, new_area) < 1e-16:
        raise ValueError('Degenerate island')
    # Keep UV area, center and winding; only the grid shape changes.
    sign = signed_area(old, polygons[0])
    old_center = sum(old.values(), Vector((0, 0)))/len(old)
    center = sum(result.values(), Vector((0, 0)))/len(result)
    scale = math.sqrt(old_area/new_area)
    result = {n: Vector(((p.x-center.x)*scale, (p.y-center.y)*scale*(1 if sign > 0 else -1))) + old_center
              for n, p in result.items()}
    if splits:
        for face in faces:
            for tri in triangles[face]:
                a, b, c = (result[ids[l]] for l in tri)
                if (b - a).cross(c - a) * sign <= 0:
                    raise ValueError('Subdivided grid edge folds a triangle')
    return loops, result


def align_quad_strips(faces, ids, coords, fixed, tris):
    """Give each continuous quad row or column a common coordinate inside the box."""
    edge_axes = defaultdict(set)
    for face in faces:
        if len(face.loops) != 4:
            continue
        edges = [(ids[l], ids[l.link_loop_next]) for l in face.loops]
        # Opposite edges follow the same grid direction. Normalize each vote
        # so short cross-edges count as much as the long edges of a thin quad.
        score = 0.0
        for i, (a, b) in enumerate(edges):
            d = (coords[b] - coords[a]).normalized()
            score += (1 if i % 2 == 0 else -1) * (abs(d.x) - abs(d.y))
        for i, (a, b) in enumerate(edges):
            constant_axis = (int(score > 0) + i) % 2
            edge_axes[tuple(sorted((a, b)))].add(constant_axis)
    constraints = [(a, b, next(iter(axes))) for (a, b), axes in edge_axes.items() if len(axes) == 1]
    if not constraints:
        return coords
    original_areas = [(coords[b] - coords[a]).cross(coords[c] - coords[a]) for a, b, c in tris]
    # Bound the work even on a large region with many incompatible poles.
    for _ in range(8):
        result = {n: p.copy() for n, p in coords.items()}
        for axis in (0, 1):
            graph = defaultdict(list)
            for a, b, constant_axis in constraints:
                if constant_axis == axis:
                    graph[a].append(b)
                    graph[b].append(a)
            while graph:
                strip = [next(iter(graph))]
                seen = set(strip)
                for n in strip:
                    for other in graph.pop(n):
                        if other not in seen:
                            seen.add(other)
                            strip.append(other)
                anchors = {coords[n][axis] for n in strip if n in fixed[axis]}
                if len(anchors) > 1:
                    continue
                value = next(iter(anchors)) if anchors else sum(coords[n][axis] for n in strip) / len(strip)
                for n in strip:
                    result[n][axis] = value

        # Where rows merge at a pole, exact alignment can flatten or flip
        # a triangle. Release constraints there and retain the other strips.
        bad = set()
        for (a, b, c), area in zip(tris, original_areas):
            if (result[b] - result[a]).cross(result[c] - result[a]) / area < 0.01:
                bad.update((a, b, c))
        if not bad:
            return result
        remaining = [edge for edge in constraints if edge[0] not in bad and edge[1] not in bad]
        if not remaining or len(remaining) == len(constraints):
            break
        constraints = remaining
    return coords


def disk_rectangle(faces, layer, triangles, corners=None):
    """Map a triangulated disk to a rectangular boundary with uniform barycentric weights."""
    ids, loops, old = nodes_for(faces, layer)
    tris = [tuple(ids[l] for l in tri) for face in faces for tri in triangles[face]]
    directed = set()
    graph = defaultdict(set)
    signed_area = 0.0
    for a, b, c in tris:
        signed_area += (old[b] - old[a]).cross(old[c] - old[a]) * 0.5
        for start, end in ((a, b), (b, c), (c, a)):
            if start == end or (start, end) in directed:
                raise ValueError('Cut the non-manifold or inconsistently wound UV island first')
            directed.add((start, end))
            graph[start].add(end)
            graph[end].add(start)
    boundary = [(a, b) for a, b in directed if (b, a) not in directed]
    successor = dict(boundary)
    if (len(successor) != len(boundary) or len(boundary) < 3 or
            set(successor) != set(successor.values()) or
            len(old) - sum(map(len, graph.values())) // 2 + len(tris) != 1):
        raise ValueError('Rect needs a disk with one closed UV boundary')
    ring = []
    node = min(successor)
    while node in successor:
        ring.append(node)
        node = successor.pop(node)
    if successor or node != ring[0]:
        raise ValueError('Cut a seam to give the UV island a single boundary')
    if abs(signed_area) < 1e-16:
        raise ValueError('Island has zero signed UV area')

    lengths = []
    for i, node in enumerate(ring):
        nxt = ring[(i + 1) % len(ring)]
        lengths.append((loops[node][0].vert.co - loops[nxt][0].vert.co).length)
    if min(lengths) <= 0:
        raise ValueError('Boundary contains a zero-length mesh edge')
    if corners is None:
        # A degree-two ear would collapse if both its edges landed on one side.
        def corner_priority(i):
            n = ring[i]
            incoming = old[ring[i-1]] - old[n]
            outgoing = old[ring[(i+1) % len(ring)]] - old[n]
            return (len(graph[n]) != 2, incoming.angle(outgoing, math.pi), i)
        indices = sorted(sorted(range(len(ring)), key=corner_priority)[:4])
    else:
        indices = [i for i, n in enumerate(ring) if n in corners]
        if len(indices) != 4:
            raise ValueError('Select four distinct corners on the island boundary')

    sides = []
    for i, start in enumerate(indices):
        end = indices[(i + 1) % len(indices)]
        sides.append(list(range(start, end)) if end > start else
                     list(range(start, len(ring))) + list(range(end)))
    spans = [sum(lengths[i] for i in side) for side in sides]
    if len(sides) == 3:
        # Three boundary vertices admit a right triangle without splitting a UV.
        # Keep the longest mesh edge opposite the right angle.
        longest = spans.index(max(spans))
        shift = (longest + 2) % 3
        sides = sides[shift:] + sides[:shift]
        spans = spans[shift:] + spans[:shift]
        width, height = spans[0], spans[2]
        box = ((0, 0), (width, 0), (0, height))
        box_area = width * height / 2
    else:
        width, height = (spans[0] + spans[2]) / 2, (spans[1] + spans[3]) / 2
        box = ((0, 0), (width, 0), (width, height), (0, height))
        box_area = width * height
    scale = math.sqrt(abs(signed_area) / box_area)
    box = [Vector((x * scale, y * math.copysign(scale, signed_area))) for x, y in box]
    result = {}
    for k, side in enumerate(sides):
        distance = 0.0
        for i in side:
            result[ring[i]] = box[k].lerp(box[(k+1) % len(box)], distance / spans[k])
            if len(box) == 4:
                axis = 1 - k % 2
                result[ring[i]][axis] = box[k][axis]
            distance += lengths[i]

    interior = sorted(set(old) - result.keys())
    if interior:
        # Dirichlet graph Laplacian. Store only neighbor indices, even for large islands.
        import numpy as np
        index = {n: i for i, n in enumerate(interior)}
        rows, cols = [], []
        rhs = np.zeros((len(interior), 2))
        degree = np.array([len(graph[n]) for n in interior])
        for i, n in enumerate(interior):
            for neighbor in graph[n]:
                if neighbor in index:
                    rows.append(i)
                    cols.append(index[neighbor])
                else:
                    rhs[i] += result[neighbor]
        rows = np.asarray(rows, dtype=np.intp)
        cols = np.asarray(cols, dtype=np.intp)
        solution = np.zeros_like(rhs)
        for axis in range(2):
            residual = rhs[:, axis].copy()
            direction = residual.copy()
            norm = residual @ residual
            tolerance = norm * 1e-20
            for _ in range(len(interior)):
                if norm <= tolerance:
                    break
                product = degree * direction - np.bincount(rows, weights=direction[cols], minlength=len(interior))
                step = norm / (direction @ product)
                solution[:, axis] += step * direction
                residual -= step * product
                next_norm = residual @ residual
                direction = residual + (next_norm / norm) * direction
                norm = next_norm
            if not math.isfinite(norm) or norm > tolerance:
                raise ValueError('Interior UV solve did not converge')
        result.update((n, Vector(uv)) for n, uv in zip(interior, solution))
    for a, b, c in tris:
        if (result[b] - result[a]).cross(result[c] - result[a]) * signed_area <= 0:
            raise ValueError('These corners collapse a face; select four other boundary UVs or split the island')
    if len(box) == 4:
        fixed = [set(), set()]
        for k, side in enumerate(sides):
            axis = 1 - k % 2
            fixed[axis].update(ring[i] for i in side)
            fixed[axis].add(ring[indices[(k + 1) % 4]])
        result = align_quad_strips(faces, ids, result, fixed, tris)
    offset = (sum(old.values(), Vector((0, 0))) - sum(result.values(), Vector((0, 0)))) / len(old)
    return loops, {n: p + offset for n, p in result.items()}


def transform_selection(ts, bm, faces, ids, edge_selected, face_selected):
    sync_mesh = ts.use_uv_select_sync and not bm.uv_select_sync_valid
    select_mode = ts.uv_select_mode
    if ts.use_uv_select_sync:
        select_mode = ('FACE' if ts.mesh_select_mode[2] else
                       'EDGE' if ts.mesh_select_mode[1] else 'VERTEX')
    chosen = set()
    edges = set()
    for face in faces:
        if face.hide or (not ts.use_uv_select_sync and not face.select):
            continue
        for loop in face.loops:
            a, b = ids[loop], ids[loop.link_loop_next]
            if select_mode == 'EDGE':
                if edge_selected(loop):
                    edges.add(tuple(sorted((a, b))))
                    chosen.update((a, b))
            elif select_mode == 'VERTEX':
                selected = loop.vert.select if sync_mesh else loop.uv_select_vert
                if selected:
                    chosen.add(a)
            elif face_selected(face, False):
                chosen.add(a)
    return select_mode, chosen, edges


def connected_face_regions(faces, ids, *, by_vertex=False):
    """Group UV faces by shared edges, or by welded points for deformation."""
    def links(face):
        for loop in face.loops:
            a = ids[loop]
            yield a if by_vertex else tuple(sorted((a, ids[loop.link_loop_next])))

    linked_faces = defaultdict(list)
    for face in faces:
        for link in links(face):
            linked_faces[link].append(face)
    remaining = set(faces)
    for seed in faces:
        if seed not in remaining:
            continue
        remaining.remove(seed)
        region = [seed]
        for face in region:
            for link in links(face):
                for neighbor in linked_faces.pop(link, ()):
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        region.append(neighbor)
        yield region


def rectangle_plan(faces, layer, triangles, corners, vertical):
    if corners is None and all(len(face.verts) in {4, 5} for face in faces):
        try:
            nodes, points = rectangle(faces, layer, triangles)
        except ValueError:
            nodes, points = disk_rectangle(faces, layer, triangles)
    else:
        nodes, points = disk_rectangle(faces, layer, triangles, corners)

    # Grid traversal can start at any corner. Of the two orientations along
    # the requested axis, keep the one closest to the original UV directions.
    center = sum(points.values(), Vector((0, 0))) / len(points)
    width = max(p.x for p in points.values()) - min(p.x for p in points.values())
    height = max(p.y for p in points.values()) - min(p.y for p in points.values())
    turn = width > height if vertical else height > width
    offsets = {}
    for n, p in points.items():
        offset = p - center
        offsets[n] = Vector((-offset.y, offset.x)) if turn else offset
    alignment = sum(d.dot(nodes[n][0][layer].uv - center) for n, d in offsets.items())
    sign = -1 if alignment < 0 else 1
    for n, offset in offsets.items():
        value = center + sign * offset
        for loop in nodes[n]:
            yield loop, layer, value


def extend_rectangle_boundary(faces, ids, nodes, old, targets, triangles, layer):
    """Keep the attachment welded, spreading motion only when adjacent triangles would fold."""
    graph = defaultdict(set)
    rest_tris = []
    for face in faces:
        for tri in triangles[face]:
            a, b, c = (ids[l] for l in tri)
            graph[a].update((b, c))
            graph[b].update((a, c))
            graph[c].update((a, b))
            area = (old[b] - old[a]).cross(old[c] - old[a])
            rest_tris.append((a, b, c, area))

    def valid(values):
        for a, b, c, area in rest_tris:
            if area:
                pa, pb, pc = (values.get(n, old[n]) for n in (a, b, c))
                if (pb - pa).cross(pc - pa) / area < 0.01:
                    return False
        return True

    anchors = graph.keys() & targets.keys()
    if not anchors or valid(targets):
        return
    # Fit a similarity transform to the shared boundary. Its rotation also
    # carries an attached region around when Rect changes the long axis.
    center = sum((old[n] for n in anchors), Vector((0, 0))) / len(anchors)
    dest = sum((targets[n] for n in anchors), Vector((0, 0))) / len(anchors)
    spread = sum((old[n] - center).length_squared for n in anchors)
    real, imag = 1.0, 0.0
    if spread:
        real = sum((old[n] - center).dot(targets[n] - dest) for n in anchors) / spread
        imag = sum((old[n] - center).cross(targets[n] - dest) for n in anchors) / spread

    def fitted(n):
        x, y = old[n] - center
        return dest + Vector((real * x - imag * y, imag * x + real * y))

    # Extend the small residual from that fit along mesh edges. Try bands of
    # increasing width, leaving distant UVs at their original coordinates.
    residual = {n: targets[n] - fitted(n) for n in anchors}
    frontier = anchors
    motion = {}
    depth = 0
    while frontier:
        neighbors = {b for a in frontier for b in graph[a] if b not in residual}
        depth += 1
        for n in neighbors:
            parents = graph[n] & frontier
            offset = sum((residual[p] for p in parents), Vector((0, 0))) / len(parents)
            value = fitted(n)
            if any(l[layer].pin_uv for l in nodes[n]):
                offset = old[n] - value
            else:
                motion[n] = (depth, value + offset - old[n])
            residual[n] = offset
        frontier = neighbors

    width = 2
    while width < 2 * depth:
        candidate = {n: old[n] + delta * (1 - d / width)
                     for n, (d, delta) in motion.items() if d < width}
        if valid(targets | candidate):
            targets.update(candidate)
            return
        width *= 2
    candidate = {n: old[n] + delta for n, (_, delta) in motion.items()}
    if not valid(targets | candidate):
        raise ValueError('The attached UV faces would fold; adjust the selection or pinned UVs')
    targets.update(candidate)


def welded_rectangle_plan(island, regions, layer, triangles, corners, vertical):
    ids, nodes, old = nodes_for(island, layer)
    targets = {}
    rest = set(island)
    for region in regions:
        rest.difference_update(region)
        for loop, _, value in rectangle_plan(region, layer, triangles, corners, vertical):
            n = ids[loop]
            if n in targets and targets[n] != value:
                raise ValueError('Selected regions give a shared UV different positions')
            targets[n] = value
    for attached in connected_face_regions(rest, ids, by_vertex=True):
        extend_rectangle_boundary(attached, ids, nodes, old, targets, triangles, layer)
    for n, value in targets.items():
        for loop in nodes[n]:
            yield loop, layer, value


class UVTOOLS_OT_transform(bpy.types.Operator):
    bl_idname = 'uv_tools.transform'
    bl_label = 'UV Transform'
    bl_options = {'REGISTER', 'UNDO'}
    mode: EnumProperty(items=MODES)

    @classmethod
    def description(cls, context, properties):
        return next(item[2] for item in MODES if item[0] == properties.mode)

    @classmethod
    def poll(cls, context):
        return context.mode == 'EDIT_MESH' and context.area and context.area.type == 'IMAGE_EDITOR'

    def execute(self, context):
        plans, meshes = [], []
        settings = context.scene.uv_tools_orientation
        fallback_count = 0
        # BMLoop wrappers do not keep their parent BMesh wrapper alive.
        # Retain every owner, including earlier meshes in multi-object edit mode.
        bmeshes = []
        try:
            for obj in context.objects_in_mode_unique_data:
                if obj.type != 'MESH':
                    continue
                bm = bmesh.from_edit_mesh(obj.data)
                bmeshes.append(bm)
                bm.verts.index_update()
                layer = bm.loops.layers.uv.active
                if layer is None:
                    continue
                meshes.append(obj.data)
                face_selected = is_face_uv_selected_fn_from_context(context.scene, bm)
                edge_selected = is_loop_edge_uv_selected_fn_from_context(context.scene, bm)
                triangles_by_face = defaultdict(list)
                if self.mode == 'ORIENT_3D' or self.mode.startswith('RECT'):
                    for tri in bm.calc_loop_triangles():
                        triangles_by_face[tri[0].face].append(tri)
                for island in bmesh_linked_uv_islands(bm, layer):
                    faces = island
                    if self.mode.startswith(('FLIP', 'RECT')):
                        faces = [f for f in faces if not f.hide and
                                 (context.scene.tool_settings.use_uv_select_sync or f.select)]
                    elif any(f.hide for f in faces):
                        continue
                    mode = self.mode
                    corners = None
                    if mode.startswith(('RECT', 'FLIP')):
                        ids, nodes, points = nodes_for(faces, layer)
                        select_mode, chosen, edges = transform_selection(
                            context.scene.tool_settings, bm, faces, ids, edge_selected, face_selected)
                        if not chosen:
                            continue
                        if mode.startswith('FLIP'):
                            axis = int(mode == 'FLIP_V')
                            middle_twice = min(points[n][axis] for n in chosen) + max(points[n][axis] for n in chosen)
                            for n in chosen:
                                value = points[n].copy()
                                value[axis] = middle_twice - value[axis]
                                plans.extend((loop, layer, value) for loop in nodes[n])
                            continue
                        if select_mode in {'FACE', 'ISLAND'}:
                            selected_faces = [face for face in faces if face_selected(face, False)]
                        else:
                            selected_faces = faces
                            counts = defaultdict(int)
                            for loop, a in ids.items():
                                b = ids[loop.link_loop_next]
                                counts[tuple(sorted((a, b)))] += 1
                            border = {edge for edge, count in counts.items() if count == 1}
                            if select_mode == 'VERTEX':
                                edges = {edge for edge in counts if all(n in chosen for n in edge)}
                            if select_mode == 'VERTEX' and len(chosen) == 4 and chosen <= {n for e in border for n in e}:
                                corners = chosen
                            elif edges != border and edges != set(counts):
                                if not edges or chosen != {n for e in edges for n in e}:
                                    raise ValueError('Select a connected point chain or four boundary corners')
                                # A filled point/edge selection is a face region. An
                                # open chain still uses the straightening operation.
                                selected_faces = []
                                covered = set()
                                for face in faces:
                                    face_edges = {tuple(sorted((ids[l], ids[l.link_loop_next]))) for l in face.loops}
                                    if face_edges <= edges:
                                        selected_faces.append(face)
                                        covered.update(face_edges)
                                if covered != edges:
                                    mode = 'STRAIGHT' + mode[-2:]
                        if mode.startswith('RECT'):
                            regions = (faces,) if corners is not None else connected_face_regions(selected_faces, ids)
                            # Weld only to faces shown in the UV editor. Hidden faces, and
                            # faces outside the mesh selection without sync, keep their UVs.
                            plans.extend(welded_rectangle_plan(
                                faces, regions, layer, triangles_by_face, corners, mode == 'RECT_V'))
                            continue
                    if mode.startswith('STRAIGHT'):
                        graph = defaultdict(set)
                        if self.mode.startswith('STRAIGHT'):
                            ids, nodes, points = nodes_for(faces, layer)
                            edges = {(ids[l], ids[l.link_loop_next]) for l in ids if edge_selected(l)}
                        for a, b in edges:
                            graph[a].add(b)
                            graph[b].add(a)
                        remaining = set(graph)
                        while remaining:
                            component, todo = set(), [next(iter(remaining))]
                            while todo:
                                node = todo.pop()
                                if node not in component:
                                    component.add(node); todo.extend(graph[node]-component)
                            remaining -= component
                            ends = [n for n in component if len(graph[n]) == 1]
                            if len(ends) != 2 or any(len(graph[n]) > 2 for n in component):
                                raise ValueError('Select open edge chains without branches or closed loops')
                            chain = [min(ends)]
                            while len(chain) < len(component):
                                chain.append(next(n for n in graph[chain[-1]] if len(chain) == 1 or n != chain[-2]))
                            a, b = points[chain[0]], points[chain[-1]]
                            distance = (b-a).length
                            if distance < 1e-12:
                                raise ValueError('Chain endpoints overlap')
                            direction = (b-a).normalized()
                            if mode == 'STRAIGHT_H':
                                direction = Vector((1 if b.x >= a.x else -1, 0))
                            elif mode == 'STRAIGHT_V':
                                direction = Vector((0, 1 if b.y >= a.y else -1))
                            lengths = [(points[y]-points[x]).length for x, y in zip(chain, chain[1:])]
                            total, offset = sum(lengths), 0.0
                            start = (a+b)*0.5-direction*distance*0.5
                            for i, node in enumerate(chain):
                                value = start + direction*(distance*offset/total)
                                plans.extend((loop, layer, value) for loop in nodes[node])
                                if i < len(lengths): offset += lengths[i]
                    elif any(face_selected(f, True) for f in faces):
                        _, nodes, points = nodes_for(faces, layer)
                        ordered = list(points)
                        values = [points[n] for n in ordered]
                        if self.mode == 'ORIENT_3D':
                            triangles = [tri for face in faces for tri in triangles_by_face[face]]
                            matrix = obj.matrix_world if settings.space == 'WORLD' else None
                            direction = geometry_axis_direction(triangles,layer,settings.axis,matrix)
                            if direction is None:
                                direction = geometry_axis_direction(triangles,layer,settings.fallback_axis,matrix)
                                fallback_count += 1
                            if direction is None:
                                raise ValueError('Neither 3D axis gives a stable UV direction; choose another axis or select reference edges')
                            result = rotate_points(values,TARGET_ANGLES[settings.target]-math.atan2(direction.y,direction.x))
                        elif self.mode in {'ORIENT_H','ORIENT_V'} and settings.reference == 'EDGES':
                            result = rotate_points(values,selected_edge_angle(faces,layer,edge_selected,self.mode=='ORIENT_V'))
                        elif self.mode.startswith('ROTATE'):
                            angle = {'ROTATE_CW': -math.pi/2, 'ROTATE_CCW': math.pi/2, 'ROTATE_180': math.pi}[self.mode]
                            center = Vector(((min(p.x for p in values)+max(p.x for p in values))/2,
                                             (min(p.y for p in values)+max(p.y for p in values))/2))
                            c, s = math.cos(angle), math.sin(angle)
                            result = [center + Vector((c*(p.x-center.x)-s*(p.y-center.y),
                                                       s*(p.x-center.x)+c*(p.y-center.y))) for p in values]
                        else:
                            result = orient(values, self.mode.endswith('_V'))
                        plans.extend((loop, layer, value) for n, value in zip(ordered, result) for loop in nodes[n])
            if not plans:
                raise ValueError('Select UV islands or open UV edge chains')
            for loop, layer, value in plans:
                if loop[layer].pin_uv and (loop[layer].uv-value).length > 1e-6:
                    raise ValueError('Unpin affected UVs before transforming')
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        for loop, layer, value in plans:
            loop[layer].uv = value
        for mesh in meshes:
            bmesh.update_edit_mesh(mesh, loop_triangles=False, destructive=False)
        if fallback_count:
            self.report({'INFO'}, 'Used fallback axis for {} island(s)'.format(fallback_count))
        return {'FINISHED'}


def register():
    bpy.types.Scene.uv_tools_orientation = PointerProperty(type=UVToolsOrientationSettings)


def unregister():
    del bpy.types.Scene.uv_tools_orientation


classes = (UVToolsOrientationSettings, UVTOOLS_OT_transform)
