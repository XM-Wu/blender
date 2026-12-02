# SPDX-License-Identifier: GPL-2.0-or-later
"""Measure Relax on a planar surface and a rounded crease with two flat flanks."""
from math import sin, cos
import bpy
from mathutils import Vector, Matrix
from types import SimpleNamespace
from bl_operators import retopology as rt


def location(s, y, curved):
    k = 1.8 if curved else 0
    if not k:
        return (s, y, 0.)
    arc = max(-.4, min(.4, s))
    x = sin(k*arc)/k + (s-arc)*cos(k*arc)
    z = (1-cos(k*arc))/k + (s-arc)*sin(k*arc)
    return (x, y, z)


def grid(name, half, curved, skew=0.):
    cols = 2*half+1
    pts = [location(1.6*i/half + (skew if i == -3 else 0.), y, curved)
           for y in (-.3, 0., .3) for i in range(-half, half+1)]
    faces = [(i, i+1, i+cols+1, i+cols) for i in range(2*cols) if i%cols != cols-1]
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(pts, [], faces)
    mesh.update()
    return mesh


def run(curved, amount):
    obj = bpy.data.objects.new("Reference", grid("Reference surface", 160, curved))
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.update()
    surface = object.__new__(rt.Surface)
    surface.matrix = surface.inverse = Matrix.Identity(4)
    surface.targets = [rt.Target(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()))]
    surface.offset = 0.
    surface.mirror_clip = rt.mirror.clip_context(obj)
    surface.region = SimpleNamespace(width=200, height=200)
    surface.view = SimpleNamespace(perspective_matrix=Matrix.Identity(4))
    surface.visible = lambda co: True
    surface.screen = lambda co: (co.xy + Vector((1,1)))*100
    mesh = grid("Editable cage", 8, curved, 0 if curved else .06)
    pins = mesh.attributes.new(rt._BRUSH_PIN, 'BOOLEAN', 'POINT')
    for v in mesh.vertices:
        if v.index%17 in (0,16) or v.index == 8:
            pins.data[v.index].value = True
    fixed = {v.index:v.co.copy() for v in mesh.vertices if pins.data[v.index].value}
    count = (len(mesh.vertices),len(mesh.edges),len(mesh.polygons))
    stroke = rt.RelaxStroke(mesh, surface, amount)
    original = {}
    try:
        for _ in range(36):
            stroke.dab(mesh,surface,Vector((100,100)),500,.65,original)
    finally:
        stroke.close()
    assert count == (len(mesh.vertices),len(mesh.edges),len(mesh.polygons))
    assert all(mesh.vertices[i].co == co for i,co in fixed.items())
    coords = [v.co.copy() for v in mesh.vertices]
    assert all((surface.project(p)-p).length < 1e-5 for p in coords)
    bpy.data.objects.remove(obj,do_unlink=True)
    return coords


plain, adaptive = run(False,0),run(False,1)
assert max((a-b).length for a,b in zip(plain,adaptive)) < 1e-5
plain, adaptive = run(True,0),run(True,1)
def spacing(coords):
    mid = coords[17:34]
    return sum((mid[i+1]-mid[i]).length for i in (6,7,8,9))/4

baseline, result = spacing(plain), spacing(adaptive)
assert result < .93*baseline, (result,baseline)
print("PASS: curvature-zone mean edge length %.5f -> %.5f; flat equivalence, pins and connectivity" % (baseline,result))
