# SPDX-License-Identifier: GPL-2.0-or-later
"""Pins follow mesh topology and survive brush previews, deselection and file reload."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import bpy
from mathutils import Matrix, Vector
from bl_operators import retopology as rt
import retopology_geometry as topology


class Chart:
    matrix = Matrix.Identity(4)
    view = SimpleNamespace(perspective_matrix=Matrix.Identity(4))
    region = SimpleNamespace(width=200, height=200)
    visible = staticmethod(lambda p: True)
    project = staticmethod(lambda p: p.copy())
    screen = staticmethod(lambda p: (p.xy + Vector((1, 1))) * 100)
    hit = staticmethod(lambda xy: Vector((xy.x / 100 - 1, xy.y / 100 - 1, 0)))


assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
owner = bpy.context.object
mesh = owner.data
mesh.from_pydata([(x, 0, 0) for x in (0, .3, .4, 1)], [(0, 1), (1, 2), (2, 3)], [])
mesh.update()
for v in mesh.vertices:
    v.select = v.index == 1
assert bpy.ops.retopology.brush_pin() == {'FINISHED'}
mesh.vertices[1].select = False
source = bpy.data.objects['Cube'].data
assert rt._BRUSH_PIN not in source.attributes

with TemporaryDirectory() as folder:
    name = owner.name
    path = str(Path(folder) / 'pins.blend')
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    mesh = bpy.data.objects[name].data
    assert [p.value for p in mesh.attributes[rt._BRUSH_PIN].data] == [False, True, False, False]
    chart = Chart()
    original = [v.co.copy() for v in mesh.vertices]
    center = chart.screen(original[1])
    stroke = rt.RelaxStroke(mesh, chart)
    changed = {}
    assert stroke.dab(mesh, chart, center, 80, .7, changed)
    stroke.close()
    assert 2 in changed and mesh.vertices[1].co == original[1]
    assert bpy.data.objects[name] == bpy.context.object
    if bpy.context.object.mode != 'RETOPOLOGY':
        bpy.ops.object.mode_set(mode='RETOPOLOGY')

    bm = topology.from_mesh(mesh)
    try:
        assert rt.brush(bm, chart, [center, center + Vector((0, 12))], 60, False)
        topology.write_mesh(bm, mesh)
    finally:
        bm.free()
    assert mesh.vertices[1].co == original[1] and mesh.vertices[2].co.y > 0
    mesh.vertices[1].select = True
    assert bpy.ops.retopology.brush_pin(clear=True) == {'FINISHED'}
    assert rt._BRUSH_PIN not in mesh.attributes
    stroke = rt.RelaxStroke(mesh, chart)
    changed = {}
    assert stroke.dab(mesh, chart, center, 80, .7, changed)
    stroke.close()
    assert 1 in changed and original[1] != mesh.vertices[1].co

print("PASS: pin/unpin, Relax and Tweak, selection independence, BMesh write and .blend reload")
