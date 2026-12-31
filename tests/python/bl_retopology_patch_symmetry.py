# SPDX-License-Identifier: GPL-2.0-or-later
"""Verify mirrored Patch projection, existing edge identity, and evaluated manifold seams."""
from collections import Counter
from copy import deepcopy
import json
from math import radians
from types import SimpleNamespace
from unittest.mock import Mock, patch

import bpy
from mathutils import Matrix, Vector
from bl_operators import retopology_patch as operators

import retopology_patch_geometry as geometry
import retopology_patch_symmetry as symmetry


def rectangle(points):
    lines = {key: dict(nodes=(key, (key + 1) % 4), points=(start, points[(key + 1) % 4]), divisions=2)
             for key, start in enumerate(points)}
    return dict(lines=lines, patches=[dict(sides=[(key, False) for key in lines])])


def solve(owner, draft, project=None):
    clip = symmetry.from_draft(owner, draft)
    return symmetry.solve(clip, draft['lines'], draft['patches'], geometry, project=project,
                          normal=None, allow_triangles=True, border_blend=1)


def close(a, b):
    return (Vector(a) - Vector(b)).length < 1e-5


mesh = bpy.data.meshes.new("Retopo")
owner = bpy.data.objects.new("Retopo", mesh)
bpy.context.collection.objects.link(owner)
coords = [(x, y, 0) for y in (0, .5, 1) for x in (1, 2)]
mesh.from_pydata(coords, [], [(0, 1, 3, 2), (2, 3, 5, 4)])
mesh.update()
mod = owner.modifiers.new("Mirror", 'MIRROR')
mod.use_clip = True

draft = rectangle([(-.3, 0, 0), (1, 0, 0), (1, 1, 0), (-.3, 1, 0)])
draft['lines'][1].update(verts=[0, 2, 4], points=[coords[i] for i in (0, 2, 4)])
clip = symmetry.from_draft(owner, draft)
assert clip.clip_segment((1, 0, 0), (-3, 0, 0)) == (0, .25)
assert clip.clip_segment((-1, 0, 0), (-3, 0, 0)) is None
assert close(clip.constrain((-2, 3, 1)), (0, 3, 1))
assert close(clip.constrain((.2, 3, 1), original=(0, 4, 1)), (0, 3, 1))

# Projecting on a sloped target would shift the new seam away from the mirror.
# Constraints restore it after projection and never move an existing mesh vertex.
result = solve(owner, draft, lambda co: co + Vector((.02, 0, 0)))
assert not result.skipped, result.skipped
assert len(result.faces) == 4
assert all(v.x >= 0 for v in result.coords)
assert all(result.coords[i].x == 0 for i in result.lines[3])
assert [result.bindings[i] for i in result.lines[1]] == [0, 2, 4]
mapping = geometry.commit(mesh, result)
assert all(close(mesh.vertices[v].co, result.coords[i]) for i, v in mapping.items())
assert [mesh.vertices[i].co[:] for i in range(6)] == coords
bpy.context.view_layer.update()
evaluated = owner.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
counts = Counter(tuple(sorted(k)) for p in evaluated.polygons for k in p.edge_keys)
seam_edges = [e for e in counts if all(abs(evaluated.vertices[i].co.x) < 1e-6 for i in e)]
assert len(seam_edges) == 2 and all(counts[e] == 2 for e in seam_edges)
assert len(evaluated.polygons) == 12 and all(p.area > 0 for p in evaluated.polygons)

# A mesh-bound path cannot move independently of the real mesh.
bad = rectangle([(1, 0, 0), (1, 1, 0), (-.2, 1, 0), (-.2, 0, 0)])
bad['lines'][1].update(verts=[0, 1], divisions=1)
refused = solve(owner, bad)
assert not refused.faces and "bound mesh edge" in refused.skipped[0], refused.skipped
vertical = rectangle([(0, 0, 0), (0, 1, 0), (0, 1, 1), (0, 0, 1)])
refused = solve(owner, vertical)
assert not refused.faces and "entirely" in refused.skipped[0], refused.skipped

# Modifier flags, mirror object transform, negative side, and two planes at once.
mod.use_clip = False
assert not symmetry.from_draft(owner, draft).planes
assert any(v.x < 0 for v in solve(owner, draft).coords)
reference = bpy.data.objects.new("Rotated Mirror", None)
bpy.context.collection.objects.link(reference)
reference.location = (5, -2, 1)
reference.rotation_euler.z = radians(31)
owner.location = (2, 4, -1)
owner.scale = (2, .5, 1)
bpy.context.view_layer.update()
mod.mirror_object = reference
mod.use_axis = (True, True, False)
mod.use_bisect_axis = (True, True, False)
mod.use_bisect_flip_axis = (True, False, False)
to_owner = owner.matrix_world.inverted() @ reference.matrix_world
to_mirror = reference.matrix_world.inverted() @ owner.matrix_world
clip = symmetry.from_draft(owner, draft)
p = to_owner @ Vector((2, -4, .7))
assert close(to_mirror @ clip.constrain(p), (0, 0, .7))
assert close(to_mirror @ clip.on_plane(p, 1), (2, 0, .7))
p, q = [to_owner @ Vector(v) for v in [(-1, 2, 0), (3, 2, 0)]]
t0, t1 = clip.clip_segment(p, q)
assert abs(t0) < 1e-6 and abs(t1 - .25) < 1e-6
mod.show_viewport = False
assert not symmetry.from_draft(owner, draft).planes

# An empty base can start on either side. A later crossing gesture keeps the
# persisted sketch's side, and a truly one-sided base takes precedence over it.
empty = bpy.data.objects.new("Empty Retopo", bpy.data.meshes.new("Empty Mesh"))
bpy.context.collection.objects.link(empty)
empty.modifiers.new("Mirror", 'MIRROR').use_clip = True
assert symmetry.from_draft(empty, {'lines': {}}, [(0, 1, 2)]).awaiting_hint
neg = rectangle([(-1, 0, 0), (-3, 0, 0), (-3, 1, 0), (-1, 1, 0)])
clip = symmetry.from_draft(empty, neg, hints=[(1, 1, 1)])
assert not clip.awaiting_hint and clip.planes[0].sign == -1 and close(clip.constrain((1, 2, 3)), (0, 2, 3))
empty.data.from_pydata([(2, 0, 0)], [], [])
assert not symmetry.from_draft(empty, {'lines': {}}).awaiting_hint and symmetry.from_draft(empty, neg).planes[0].sign == 1

# A small bow-tie can have significant total area despite opposite edges crossing.
bow = [(1, 0, 5), (5, 1, 5), (1, 1, 5), (3, 0, 5)]
assert symmetry.collapsed_or_crossed(list(map(Vector, bow)))
assert not symmetry.collapsed_or_crossed(list(map(Vector, [bow[i] for i in (0, 3, 1, 2)])))

# A discarded line in one patch must never break a neighboring successful
# generate, or create unused vertices from the pending patch.
mixed = rectangle([(1, 0, 0), (2, 0, 0), (2, 1, 0), (1, 1, 0)])
for k, line in neg['lines'].items():
    mixed['lines'][k + 4] = dict(line, nodes=[n + 4 for n in line['nodes']])
mixed['patches'].append(dict(sides=[(k + 4, False) for k in neg['lines']]))
result = solve(empty, mixed)
assert result.faces and set(result.face_patches) == {0} and set(result.skipped) == {1}
mapping = geometry.commit(empty.data, result)
operators.remaining_after_commit(mixed, result, mapping)
assert set(mixed['lines']) == set(range(4, 8)) and len(mixed['patches']) == 1
assert len(empty.data.vertices) == 10 and len(empty.data.polygons) == 4


class StrokeChart:
    """Orthographic test surface with 100 pixels per world unit."""
    targets = (True,)
    matrix = Matrix.Identity(4)
    inverse = Matrix.Identity(4)
    view = SimpleNamespace(view_matrix=Matrix.Identity(4))
    hit = staticmethod(lambda xy: Vector((xy.x / 100, xy.y / 100, 0)))
    screen = staticmethod(lambda co: co.xy * 100)
    project = staticmethod(lambda co: co.copy())
    normal = staticmethod(lambda co: Vector((0, 0, 1)))
    visible = staticmethod(lambda co: True)


stroke_owner = bpy.data.objects.new("Stroke", bpy.data.meshes.new("Cage"))
bpy.context.collection.objects.link(stroke_owner)
stroke_mirror = stroke_owner.modifiers.new("Mirror", 'MIRROR')
stroke_mirror.use_clip = True
ctx = SimpleNamespace(object=stroke_owner, scene=bpy.context.scene)
ctx.scene.retopo_patch_snap = 12
ctx.scene.retopo_patch_mode = 'FREEHAND'
jitter = [(2, 0), (-5, 10), (-14, 17), (3, 24), (14, 31), (-1, 38), (5, 60)]
with patch.object(operators, 'surface_for', return_value=StrokeChart()):
    fresh = operators.read_draft(stroke_owner)
    trace = list(map(Vector, jitter))
    # Exercise the overlay entry point with the actual raw coordinates. Neither
    # projecting the path nor fitting a seam is needed until the button release.
    live = operators.PatchStroke(ctx, fresh)
    live.cursor = Vector((-17, 64))
    ctx.region = SimpleNamespace(as_pointer=lambda: 1)
    with (patch.object(operators, '_stroke', (1, trace, False, live)),
          patch.object(operators, 'active_tool', return_value=True),
          patch.object(operators, 'endpoint', return_value=('new', None, -1)),
          patch.object(operators, 'gpu', Mock(**{'state.viewport_get.return_value': (0, 0, 800, 600)})),
          patch.object(operators, 'batch_for_shader') as batch,
          patch.object(live, 'completed_path', side_effect=AssertionError("clipped while drawing"))):
        operators.draw_live(ctx)
    assert batch.call_args.args[2]['pos'] == [(x, y, 0) for x, y in [*jitter, (-17, 64)]]
    operators.finish_line(ctx, fresh, trace)
    points = fresh['lines'][fresh['line']]['points']
    assert all(abs(p[0]) < 1e-6 for p in points) and close(points[-1], (0, .6, 0))
    assert [tuple(p) for p in trace] == jitter

    # An actual crossing is cut at the original line intersection, including
    # one whose last retained sample lay inside the screen-space snap band.
    stroke_mirror.use_bisect_axis[0] = True
    stroke = operators.PatchStroke(ctx, operators.read_draft(stroke_owner))
    points = stroke.completed_path(list(map(Vector, [(40, 0), (5, 20), (-25, 50)])))[2]
    assert close(points[-1], (0, .25, 0)), points
    # Genuine excursions (and gaps in the target) leave separate pieces. Use
    # the longest visible piece without connecting across the rejected region.
    trace = [(17, 0), (-40, 10), (-40, 45), (40, 65), (50, 95)]
    points = stroke.completed_path(list(map(Vector, trace)))[2]
    assert close(points[0], (0, .55, 0)) and close(points[-1], (.5, .95, 0)), points
    assert all(p.y >= .55 - 1e-6 for p in points)
    with patch.object(StrokeChart, 'hit', side_effect=lambda xy: None if xy.y == 30 else Vector((*xy / 100, 0))):
        points = stroke.completed_path(list(map(Vector, [(20, 0), (20, 5), (20, 30), (20, 50), (20, 90)])))[2]
    assert close(points[0], (.2, .5, 0)) and close(points[-1], (.2, .9, 0))

    # A rotated reference with X and Y enabled has two different seam lines
    # in screen space; a freehand path crossing both stays in the chosen quadrant.
    reference.location = (0, 0, 0)
    reference.rotation_euler.z = radians(45)
    bpy.context.view_layer.update()
    stroke_mirror.mirror_object = reference
    stroke_mirror.use_axis = (True, True, False)
    stroke_mirror.use_bisect_axis = (True, True, False)
    local = [(0.4, -.4, 0), (.4, .4, 0), (-.4, .4, 0)]
    pixels = [(reference.matrix_world @ Vector(co)).xy * 100 for co in local]
    points = stroke.completed_path(pixels)[2]
    back = reference.matrix_world.inverted()
    assert close(back @ points[0], (.4, 0, 0)) and close(back @ points[-1], (0, .4, 0))

# Two saved patches on a mirror seam. A connecting stroke ends very near
# the *projected* corner, but its old ID is distinct from that corner.
seam_owner = bpy.data.objects.new("Seam", bpy.data.meshes.new("Seam"))
target = bpy.data.objects.new("Plane", bpy.data.meshes.new("Plane"))
target.data.from_pydata([(-1, -1, 0), (2, -1, 0), (2, 4, 0), (-1, 4, 0)], [], [(0, 1, 2, 3)])
for obj in (seam_owner, target):
    bpy.context.collection.objects.link(obj)
seam_owner.retopology_targets.add().object = target
seam_owner.modifiers.new("Mirror", 'MIRROR').use_clip = True
bpy.context.view_layer.update()
saved = operators.read_draft(seam_owner)
points = [(x, y, 0) for x in range(2) for y in range(4)]
points[1] = (0, 1, .0008)
points.append((0, 1.00004, 0))
for a, b in [(0, 1), (2, 3), (4, 5), (5, 6), (6, 7), (0, 4), (1, 5), (2, 6), (3, 7), (8, 2)]:
    tip = operators.add_line(saved, (str(a), str(b)), [points[a], points[b]], 4)
saved['lines'][tip].update(divisions=3, manual_count=True)
saved['next_node'] = len(points)
operators.rebuild(saved, StrokeChart())
assert len(saved['patches']) == 2
saved['patches'][0]['enabled'] = False
raw = json.dumps(saved)
seam_owner.retopo_patch_draft = raw
recovered = operators.read_draft(seam_owner)
assert seam_owner.retopo_patch_draft == raw and not seam_owner.data.vertices
assert len(recovered['patches']) == 3 and sum(p['enabled'] for p in recovered['patches']) == 2
assert recovered['lines'][tip]['nodes'] == ['1', '2']
assert recovered['lines'][tip]['divisions'] == recovered['lines']['4']['divisions'] == 3
assert operators.read_draft(seam_owner) == recovered

# A deliberate gap, an ambiguous second tip and a newly edited draft must
# never be auto-welded. Conform off uses the original endpoint positions.
for case in ('gap', 'coincident', 'ambiguous', 'edited', 'no_conform'):
    variant = deepcopy(saved)
    if case == 'gap':
        variant['lines'][tip]['points'][0] = (0, 1.0005, 0)
    elif case == 'coincident':
        variant['lines'][tip]['points'][0] = points[1]
    elif case == 'ambiguous':
        operators.add_line(variant, ('9', '3'), [points[8], points[3]], 4)
    elif case == 'edited':
        variant['seam_checked'] = True
    elif case == 'no_conform':
        ctx.scene.retopo_patch_conform = False
    seam_owner.retopo_patch_draft = json.dumps(variant)
    assert operators.read_draft(seam_owner)['lines'][tip]['nodes'] == ['8', '2'], case
ctx.scene.retopo_patch_conform = True

# The displayed point can be outside the original screen-space snap radius.
chart = StrokeChart()
chart.project = lambda co: Vector((*co.xy, 0))
chart.screen = lambda co: Vector((co.x + co.z, co.y)) * 20000
xy = chart.screen(Vector((0, 1, 0)))
assert (chart.screen(Vector(points[1])) - xy).length > 12
snap = operators.weld_target(saved, chart, xy, '8', 12)
assert snap[1] == '1' and close(snap[0], points[1])
del saved['lines'][tip]
picked, position, _ = operators.endpoint(saved, chart, seam_owner.data, xy, None, 12)
assert picked == '1' and close(position, points[1])
saved['lines']['1']['anchors'] = {'1': 0}
assert '1' not in operators.projected_corners(saved, chart)
print("Patch symmetry checks passed")
