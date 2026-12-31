# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Volume retention, surface relaxation, edit selection and masks for Volume Smooth."""

from math import cos, sin, sqrt, tau
from pathlib import Path
from random import Random
from tempfile import TemporaryDirectory

import bmesh
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree


def evaluated_mesh(obj):
    bpy.context.view_layer.update()
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def positions(mesh):
    return [v.co.copy() for v in mesh.vertices]


def surface_error(mesh, points):
    triangles = [f.vertices[:] for f in mesh.polygons]
    surface = BVHTree.FromPolygons(positions(mesh), triangles, all_triangles=True)
    return max(surface.find_nearest(p)[3] for p in points)


def test_volume():
    # Translate the mesh in local space to expose unintended scaling around the origin.
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=4)
    obj = bpy.context.object
    center = Vector((7, -12, 3))
    rng = Random(948)
    for v in obj.data.vertices:
        v.co = center + v.co * rng.uniform(0.95, 1.05)
    obj.data.update()

    def measure(mesh):
        bm = bmesh.new()
        bm.from_mesh(mesh)
        for v in bm.verts:
            v.co -= center
        volume = bm.calc_volume(signed=True)
        rms = sqrt(sum((v.co.length - 1.0) ** 2 for v in bm.verts) / len(bm.verts))
        bm.free()
        return volume, rms

    initial, noise = measure(obj.data)
    mod = obj.modifiers.new("Volume Smooth", 'VOLUME_SMOOTH')
    volume, filtered = measure(evaluated_mesh(obj))
    deviation = surface_error(obj.data, positions(evaluated_mesh(obj)))
    mod.preserve_volume = 0.0
    uncorrected, _ = measure(evaluated_mesh(obj))
    print(f"Volume Smooth: volume change {volume / initial - 1:+.6%}, "
          f"without preservation {uncorrected / initial - 1:+.6%}, RMS {noise:.6f} -> {filtered:.6f}")
    assert filtered < 0.7 * noise
    assert abs(volume / initial - 1) < 0.001
    assert abs(volume - initial) < abs(uncorrected - initial)

    # A mixed setting should retain volume and stay closer to the surface while smoothing.
    mod.preserve_volume = 1.0
    mod.preserve_shape = 0.5
    result = evaluated_mesh(obj)
    mixed_volume, mixed_noise = measure(result)
    assert abs(mixed_volume / initial - 1) < 0.001
    assert filtered < mixed_noise < noise
    assert 1e-4 < surface_error(obj.data, positions(result)) < deviation
    mod.preserve_shape = 0.0

    # Masking a single point should not turn off compensation for the rest of the shell.
    group = obj.vertex_groups.new(name="All but one")
    group.add(list(range(1, len(obj.data.vertices))), 1.0, 'REPLACE')
    mod.vertex_group = group.name
    result = evaluated_mesh(obj)
    assert result.vertices[0].co == obj.data.vertices[0].co
    volume, filtered = measure(result)
    assert abs(volume / initial - 1) < 0.001 and filtered < 0.7 * noise

    # A uniform mask should work like an equivalent reduction in strength.
    group.add(list(range(len(obj.data.vertices))), 0.5, 'REPLACE')
    partial = positions(evaluated_mesh(obj))
    mod.vertex_group = ""
    mod.strength *= 0.5
    assert max((p - q).length for p, q in zip(partial, positions(evaluated_mesh(obj)))) < 1e-5

    # Full surface retention takes priority even after closed-shell volume correction.
    mod.preserve_shape = 1.0
    combined = positions(evaluated_mesh(obj))
    assert combined != positions(obj.data)
    assert surface_error(obj.data, combined) < 1e-5


def grid(*, triangles=False):
    # One spike, one loose vertex and a planar open border.
    coords = [(x, y, 0) for y in range(5) for x in range(5)] + [(8, 8, 8)]
    coords[12] = (2.25, 1.75, 1)
    faces = [(i, i + 1, i + 6, i + 5) for i in range(20) if i % 5 != 4]
    if triangles:
        faces = [tri for a, b, c, d in faces for tri in ((a, b, c), (a, c, d))]
    mesh = bpy.data.meshes.new("Grid")
    mesh.from_pydata(coords, [], faces)
    mesh.update()
    obj = bpy.data.objects.new("Grid", mesh)
    bpy.context.collection.objects.link(obj)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    return obj


def test_relax_spacing():
    obj = grid()
    obj.data.vertices[12].co.z = 0
    obj.data.update()
    original = positions(obj.data)
    # The reference surface must include any upstream deformation.
    shift = obj.modifiers.new("Shift", 'DISPLACE')
    shift.direction = 'Z'
    shift.mid_level = 0.0
    shift.strength = 0.25
    mod = obj.modifiers.new("Relax", 'VOLUME_SMOOTH')
    mod.preserve_volume = 0.0
    mod.preserve_shape = 1.0
    relaxed = positions(evaluated_mesh(obj))

    def spacing_error(points):
        edges = (e.vertices for e in obj.data.edges)
        return sum(((points[a] - points[b]).length - 1) ** 2 for a, b in edges)

    ratio = spacing_error(relaxed) / spacing_error(original)
    print(f"Shape Relax: summed squared edge length error decreased by {1 - ratio:.2%}")
    assert ratio < 0.5
    assert all(p.z + 0.25 == q.z for p, q in zip(original, relaxed))


def test_shape_relax():
    bpy.ops.object.select_all(action='DESELECT')
    obj = grid(triangles=True)
    for v in obj.data.vertices[:25]:
        x, y, _ = v.co
        v.co.z = 0.2 * ((x - 2) ** 2 + (y - 2) ** 2)
    obj.data.update()
    original = positions(obj.data)
    mod = obj.modifiers.new("Relax", 'VOLUME_SMOOTH')
    assert mod.preserve_shape == 0.0 and mod.preserve_volume == 1.0
    mod.preserve_volume = 0.0
    errors = []
    for shape in (0.0, 0.5, 1.0):
        mod.preserve_shape = shape
        relaxed = positions(evaluated_mesh(obj))
        errors.append(surface_error(obj.data, relaxed[:25]))
    print(f"Shape Relax: maximum distance to input surface at 0%, 50%, 100%: {errors}")
    assert errors[0] > errors[1] > 1e-4 and errors[2] < 1e-5
    assert (relaxed[12] - original[12]).length > 0.01
    assert relaxed[-1] == original[-1]
    for i in range(25):
        if i % 5 in {0, 4} or i // 5 in {0, 4}:
            assert relaxed[i] == original[i]

    group = obj.vertex_groups.new(name="Center")
    group.add([12], 1.0, 'REPLACE')
    mod.vertex_group = group.name
    mod.use_x = False
    masked = positions(evaluated_mesh(obj))
    assert {i for i, p in enumerate(masked) if p != original[i]} == {12}
    assert masked[12].x == original[12].x
    assert surface_error(obj.data, masked[:25]) < 1e-5
    obj.modifiers.remove(mod)

    # Both edit entries must agree with the same modifier on the same input.
    for op, settings in ((bpy.ops.mesh.shape_relax, {}),
                         (bpy.ops.mesh.volume_smooth, dict(preserve_shape=1.0, preserve_volume=0.0))):
        for v, co in zip(obj.data.vertices, original):
            v.co = co
        obj.data.update()
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_all(action='SELECT')
        assert op(**settings) == {'FINISHED'}
        bpy.ops.object.mode_set(mode='OBJECT')
        assert max((p - q).length for p, q in zip(positions(obj.data), relaxed)) < 1e-5


def test_islands():
    # An asymmetric closed mesh exposes drift if repeated corrections scale around a fixed
    # point. The other cone has opposite winding. An open face must not affect either one.
    bpy.ops.object.select_all(action='DESELECT')
    verts = []
    faces = []
    for x, radius in ((-7, 1), (9, 0.5)):
        start = len(verts)
        verts.extend((x + radius * cos(i * tau / 8), radius * sin(i * tau / 8), -radius)
                     for i in range(8))
        verts.append((x, 0, radius))
        cone = [(start + i, start + (i + 1) % 8, start + 8) for i in range(8)]
        cone.append(tuple(reversed(range(start, start + 8))))
        faces.extend(face if x < 0 else face[::-1] for face in cone)
    verts.extend([(0, 0, 0), (1, 0, 0), (0, 1, 0)])
    faces.append((18, 19, 20))
    mesh = bpy.data.meshes.new("Islands")
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    obj = bpy.data.objects.new("Islands", mesh)
    bpy.context.collection.objects.link(obj)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    before = positions(mesh)
    mod = obj.modifiers.new("Volume Smooth", 'VOLUME_SMOOTH')
    mod.iterations = 100
    expected = positions(evaluated_mesh(obj))
    assert bpy.ops.object.modifier_apply(modifier=mod.name) == {'FINISHED'}
    after = positions(obj.data)
    assert after == expected and after[18:] == before[18:]

    def volume(points):
        return sum((points[i] - points[-1]).dot(
            (points[(i + 1) % 8] - points[-1]).cross(points[0] - points[-1])) for i in range(1, 7)) / 6

    for start in (0, 9):
        a = before[start:start + 9]
        b = after[start:start + 9]
        assert (sum(a, Vector()) - sum(b, Vector())).length < 1e-4
        assert abs(volume(b) / volume(a) - 1) < 1e-4
        assert 0.01 < max((p - q).length for p, q in zip(a, b)) < 2.0


def test_hidden_vertex():
    bpy.ops.mesh.primitive_cone_add(vertices=8)
    obj = bpy.context.object
    before = positions(obj.data)
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_mode(type='VERT')
    bpy.ops.mesh.select_all(action='DESELECT')
    bm = bmesh.from_edit_mesh(obj.data)
    bm.verts.ensure_lookup_table()
    bm.verts[0].hide_set(True)
    bmesh.update_edit_mesh(obj.data)
    bpy.ops.mesh.select_all(action='SELECT')
    assert bpy.ops.mesh.volume_smooth(iterations=100) == {'FINISHED'}
    bpy.ops.object.mode_set(mode='OBJECT')
    after = positions(obj.data)
    assert obj.data.vertices[0].hide and after[0] == before[0]
    assert (sum(after, Vector()) - sum(before, Vector())).length < 0.05
    assert 0.01 < max((p - q).length for p, q in zip(before, after)) < 2.0


def test_edit_selection(mode):
    bpy.ops.object.select_all(action='DESELECT')
    objects = [grid(), grid()]
    original = positions(objects[0].data)
    selected = {12} if mode == 'VERT' else set(objects[0].data.polygons[5].vertices)
    group = objects[0].vertex_groups.new(name="Selection")
    group.add(list(selected), 1.0, 'REPLACE')
    mod = objects[0].modifiers.new("Volume Smooth", 'VOLUME_SMOOTH')
    mod.vertex_group = group.name
    expected = positions(evaluated_mesh(objects[0]))
    objects[0].modifiers.remove(mod)

    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_mode(type=mode)
    bpy.ops.mesh.select_all(action='DESELECT')
    for obj in objects:
        bm = bmesh.from_edit_mesh(obj.data)
        elements = bm.verts if mode == 'VERT' else bm.faces
        elements.ensure_lookup_table()
        elements[12 if mode == 'VERT' else 5].select_set(True)
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data)
    assert bpy.ops.mesh.volume_smooth() == {'FINISHED'}
    bpy.ops.object.mode_set(mode='OBJECT')
    for obj in objects:
        result = positions(obj.data)
        assert result[12].z < original[12].z
        assert {v.index for v in obj.data.vertices if v.select} == selected
        assert {i for i, p in enumerate(result) if p != original[i]} == selected
        assert max((p - q).length for p, q in zip(result, expected)) < 1e-5


def test_modifier():
    obj = grid()
    original = positions(obj.data)
    mod = obj.modifiers.new("Volume Smooth", 'VOLUME_SMOOTH')
    mod.iterations = 1
    mod.strength = 0.0
    assert positions(evaluated_mesh(obj)) == original
    mod.strength = 0.75
    full = positions(evaluated_mesh(obj))
    assert full[12].z < original[12].z
    for i in range(25):
        if i % 5 in {0, 4} or i // 5 in {0, 4}:
            assert full[i] == original[i]
    mod.pin_boundary = False
    free = positions(evaluated_mesh(obj))
    assert free[0] != original[0] and free[-1] == original[-1]

    group = obj.vertex_groups.new(name="Mask")
    mod.vertex_group = group.name
    assert positions(evaluated_mesh(obj)) == original
    group.add([12], 0.5, 'REPLACE')
    partial = positions(evaluated_mesh(obj))
    assert {i for i, p in enumerate(partial) if p != original[i]} == {12}
    assert (partial[12] - original[12].lerp(free[12], 0.5)).length < 1e-6
    group.add([12], 1.0, 'REPLACE')
    mod.invert_vertex_group = True
    mod.use_x = mod.use_y = False
    mod.preserve_volume = 0.5
    mod.preserve_shape = 0.25
    inverted = positions(evaluated_mesh(obj))
    assert inverted[12] == original[12]
    assert all(p.xy == q.xy for p, q in zip(original, inverted))
    assert inverted != original

    with TemporaryDirectory() as directory:
        path = str(Path(directory) / "smooth.blend")
        name = obj.name
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.data.objects[name]
        mod = obj.modifiers[0]
        assert mod.type == 'VOLUME_SMOOTH' and mod.vertex_group == "Mask" and mod.invert_vertex_group
        assert not mod.pin_boundary and mod.preserve_volume == 0.5 and mod.preserve_shape == 0.25
        assert positions(evaluated_mesh(obj)) == inverted


bpy.ops.wm.read_factory_settings(use_empty=True)
test_volume()
test_islands()
test_hidden_vertex()
test_edit_selection('VERT')
test_edit_selection('FACE')
test_relax_spacing()
test_shape_relax()
test_modifier()
