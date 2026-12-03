# SPDX-License-Identifier: GPL-2.0-or-later
"""Subdivide a Patch draft and edit its shared curve before committing topology."""
from pathlib import Path
from tempfile import TemporaryDirectory
from retopology_patch_lines import remove_line
from types import SimpleNamespace
from copy import deepcopy
import json

import bpy
from mathutils import Vector
import retopology_patch_curves as curves
from bl_operators import retopology_patch as patch
from retopology_patch_symmetry import PatchSymmetry


class Plane:
    targets = (True,)
    symmetry = PatchSymmetry(None)
    normal = staticmethod(lambda co: Vector((0, 0, 1)))
    screen = staticmethod(lambda co: Vector(co).xy * 100)
    project = staticmethod(lambda co: Vector((co.x, co.y, 0)))
    visible = staticmethod(lambda co: True)
    require_hit = staticmethod(lambda xy: Vector((xy.x/100, xy.y/100, 0)))


s = Plane()
obj = bpy.data.objects.new('Patch curve fixture', bpy.data.meshes.new('Cage'))
bpy.context.collection.objects.link(obj)
mesh = obj.data
mesh.from_pydata([(0, 0, 0), (.5, 0, 0), (1, 0, 0), (0, -1, 0), (1, -1, 0)], [], [(0, 3, 4, 2, 1)])
mesh.update()
draft = patch.read_draft(obj)


def side(a, b, pts, verts=None):
    return patch.add_line(draft, (a, b), pts, 2, verts)


side('a', 'b', [(0, 0, 0), (.5, 0, 0), (1, 0, 0)], [0, 1, 2])
side('b', 'c', [(1, 0, 0), (1, 1, 0)])
side('c', 'd', [(1, 1, 0), (0, 1, 0)])
side('d', 'a', [(0, 1, 0), (0, 0, 0)])
patch.rebuild(draft, s)
assert len(draft['patches']) == 1
settings = SimpleNamespace(retopo_patch_snap=6, retopo_patch_divisions=2, retopo_patch_density=3,
                           retopo_patch_conform=True, retopo_patch_blend=0., retopo_patch_allow_triangles=True)
ctx = SimpleNamespace(scene=settings, object=obj)
stroke = SimpleNamespace(straight=False, completed_path=lambda path: (s, path, None))


def divide(d, path):
    patch.finish_division(ctx, d, list(map(Vector, path)), stroke)


divide(draft, [(50, 0), (45, 30), (55, 70), (50, 100)])
assert len(draft['patches']) == 2 and len(mesh.polygons) == 1
divider = draft['line']
assert all(divider in dict(p['sides']) for p in draft['patches'])
assert sorted(tuple(l['verts']) for l in draft['lines'].values() if 'verts' in l) == [(0, 1), (1, 2)]
# Removing a first-level divider restores the original four-sided parent and
# rejoins its two mesh-bound half-paths without changing mesh topology.
restored = deepcopy(draft)
remove_line(restored, divider)
patch.rebuild(restored, s)
assert len(restored['patches']) == 1 and len(restored['lines']) == 4
bound = next(l for l in restored['lines'].values() if 'verts' in l)
assert bound['verts'] in ([0, 1, 2], [2, 1, 0])
before_invalid = deepcopy(restored)
try:
    divide(restored, [(50, 0), (140, 50), (50, 100)])
    raise AssertionError("Accepted a divider outside the parent")
except ValueError:
    assert restored == before_invalid
# A divider may also start and end on the same free side, forming a lens.
lens = deepcopy(restored)
divide(lens, [(100, 20), (80, 50), (100, 80)])
assert len(lens['patches']) == 2
line = draft['lines'][divider]
assert patch.bound_nodes(draft['lines'])[line['nodes'][0]] == 1
spans, handles = curves.controls(line)
assert len(line['bezier']) == 3*spans+1
for handle in ((0, 1), (spans, -1)):
    moved = deepcopy(line)
    delta = Vector((.05, .03, 0))
    curves.move(moved, line, handle, None, delta, s)
    assert moved['points'][0] == tuple(line['points'][0]) and moved['points'][-1] == tuple(line['points'][-1])
    assert (curves.controls(moved)[1][handle]-handles[handle]-delta).length < .0001
draft['lines'][divider] = moved
edited = moved['points']
# Hundreds of tablet events on a straight or gently curved stroke still give a single cubic.
for n in (8, 600):
    stroke_line = {'points': [(t/n, .45*(t/n)*(1-t/n), 0) for t in range(n+1)]}
    curves.fit_line(stroke_line, s)
    assert curves.controls(stroke_line)[0] == 1
    assert len(stroke_line['points']) == 25
    assert stroke_line['points'][0] == (0,0,0) and stroke_line['points'][-1] == (1,0,0)
    assert max(abs(y-.45*x*(1-x)) for x,y,z in stroke_line['points']) < .01
# An inserted control point subdivides the cubic exactly, without changing
# either its shape or the requested number of mesh divisions.
guide = {'points': [(0,0,0),(.3,.4,0),(.8,.4,0),(1,0,0)], 'divisions': 5}
control = list(map(Vector, guide['points']))
curves.evaluate(guide, control, s)
assert curves.insert_knot(guide, .37, s) and guide['divisions'] == 5
pieces = curves.polygon(guide)
def cubic(p,t):
    a,b,c,d=p
    return (1-t)**3*a + 3*t*(1-t)**2*b + 3*t*t*(1-t)*c + t**3*d
for i in range(51):
    t = i/50
    edited_co = cubic(pieces[:4], t/.37) if t<.37 else cubic(pieces[3:],(t-.37)/.63)
    assert (edited_co-cubic(control,t)).length<1e-6

# Deleting a just-inserted knot is the inverse of subdivision.
merged = deepcopy(guide)
assert curves.remove_knot(merged, 1, s)
assert max((a-b).length for a,b in zip(curves.polygon(merged),control)) < 1e-5
assert not curves.remove_knot(merged, 0, s) and not curves.remove_knot(merged, 1, s)
assert merged['divisions']==guide['divisions']
# Deleting a moved knot fits just its two spans with fixed endpoints.
adjusted = deepcopy(guide)
curves.move(adjusted,guide,(1,0),None,Vector((.08,.11,0)),s)
assert curves.remove_knot(adjusted,1,s)
assert len(adjusted['bezier'])==4 and adjusted['points'][0]==guide['points'][0] and adjusted['points'][-1]==guide['points'][-1]
assert not curves.remove_knot(dict(guide, verts=[0,1]),1,s)

# A dangling endpoint welds to an interior control as a true three-way
# junction. The graph's two new sides retain the controls on either side.
network = patch.read_draft(obj)
target = patch.add_line(network, ('l','r'), guide['points'], 5)
network['lines'][target].update(guide)
branch = patch.add_line(network, ('outside','tip'), [(0,1,0),(.2,.6,0)], 3)
co = pieces[3]
patch.weld_endpoint(network,'tip',(co,None,target,.5,None),s)
node = network['lines'][branch]['nodes'][-1]
assert sum(node in l['nodes'] for l in network['lines'].values()) == 3
for l in network['lines'].values():
    j = 0 if l['nodes'][0]==node else -1
    assert (Vector(l['points'][j])-co).length<1e-6
assert all(len(l['bezier'])==4 for k,l in network['lines'].items() if k != branch)

# A genuine corner needs more than one span, independent of sample density.
corner = {'points': [(0,0,0), (1,0,0), (1,1,0)]}
curves.fit_line(corner, s)
assert 1 < curves.controls(corner)[0] <= 4
corner['points'] = [(0,0,0),(0,1,0)]
assert curves.controls(corner)[0] == 1 and abs(curves.controls(corner)[1][0,1].x) < 1e-6
assert len(patch.solve(json.loads(json.dumps(draft)), s, settings).faces) > 0
# Another partition can share the first divider. Existing inactive neighbors
# retain their state when their boundary is split.
left = next(p for p in draft['patches'] if any(k == '4' for k, rev in p['sides']))
right = next(p for p in draft['patches'] if p is not left)
right['enabled'] = False
draft['patch'] = patch.key_of(left['sides'])
mid = s.screen(Vector(edited[len(edited)//2]))
divide(draft, [(0, 50), (23, 50), mid])
assert len(draft['patches']) == 3 and sum(not p['enabled'] for p in draft['patches']) == 1
obj.retopo_patch_draft = json.dumps(draft)
name = obj.name
with TemporaryDirectory() as folder:
    path = str(Path(folder)/'editable-patch.blend')
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
obj = bpy.data.objects[name]
mesh = obj.data
assert patch.read_draft(obj) == json.loads(json.dumps(draft))
result = patch.solve(patch.read_draft(obj), s, settings)
assert len(set(result.face_patches)) == 2
patch.solver.commit(mesh, result)
assert not mesh.validate()
print("PASS: curve knots and tangents, shared dividers, locked mesh side, repeated partition and commit")
