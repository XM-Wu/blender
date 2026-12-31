# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise the Volume Smooth and Shape Relax Essentials brushes with actual sculpt strokes."""

import math
import os
from random import Random
import sys
import unittest

import bmesh
import bpy
from mathutils.bvhtree import BVHTree

sys.path.append(os.path.dirname(os.path.realpath(__file__)))
from modules.test_helpers import generate_stroke, set_view3d_context_override


BRUSHES = {"Volume Smooth": 'VOLUME', "Shape Relax": 'SHAPE_RELAX'}


def positions(mesh):
    return [v.co.copy() for v in mesh.vertices]


def uneven_grid(*, spike):
    # The center, a masked point and a point outside the radius all need relaxing.
    coords = []
    for y in range(-6, 7):
        for x in range(-6, 7):
            offset = y == 0 and x in {-2, 0, 5}
            height = 0.02 * x ** 2 + (0.12 if spike and offset else 0.0)
            coords.append((0.2 * x, 0.2 * y + (0.1 if offset else 0.0), height))
    faces = [(i, i + 1, i + 14, i + 13) for i in range(12 * 13) if i % 13 != 12]
    mesh = bpy.data.meshes.new("Curved Grid")
    mesh.from_pydata(coords, [], faces)
    mesh.update()
    obj = bpy.data.objects.new("Curved Grid", mesh)
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.collection.objects.link(obj)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    return obj


class SmoothBrushTest(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.ed.undo_push()

    def enter_sculpt(self):
        bpy.context.object.data.use_mirror_x = False
        override = bpy.context.copy()
        set_view3d_context_override(override)
        with bpy.context.temp_override(**override):
            bpy.ops.view3d.view_axis(type='TOP')
            bpy.ops.view3d.view_selected()
        bpy.ops.object.mode_set(mode='SCULPT')

    def activate(self, name):
        library = "volume_smooth" if name in BRUSHES else "essentials_brushes-mesh_sculpt"
        result = bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier=f"brushes/{library}.blend/Brush/{name}")
        self.assertEqual(result, {'FINISHED'})
        brush = bpy.context.tool_settings.sculpt.brush
        self.assertEqual(brush.name, name)
        self.assertEqual(brush.sculpt_brush_type, 'SMOOTH')
        self.assertEqual(brush.smooth_deform_type, BRUSHES.get(name, 'LAPLACIAN'))
        return brush

    def dab(self, name, radius, *, points=None, **options):
        # A scene-space dab at the origin makes the footprint independent of viewport resolution.
        brush = self.activate(name)
        brush.use_unified_size = False
        brush.use_unified_strength = False
        brush.use_locked_size = 'SCENE'
        brush.unprojected_size = 2 * radius
        brush.strength = 0.85
        brush.use_frontface = False
        brush.curve_distance_falloff_preset = 'CONSTANT'
        override = bpy.context.copy()
        set_view3d_context_override(override)
        region = override["region"]
        step = generate_stroke(override)[0]
        step["mouse_event"] = (region.width / 2, region.height / 2)
        stroke = [step] if points is None else [
            dict(step, location=point, is_start=i == 0) for i, point in enumerate(points)]
        with bpy.context.temp_override(**override):
            self.assertEqual(bpy.ops.sculpt.brush_stroke(stroke=stroke, **options), {'FINISHED'})

    def test_distinct_essentials(self):
        bpy.ops.mesh.primitive_cube_add()
        self.enter_sculpt()
        original = self.activate("Smooth")
        volume = self.activate("Volume Smooth")
        relax = self.activate("Shape Relax")
        self.assertEqual(volume.smooth_deform_type, 'VOLUME')
        self.assertEqual(original.smooth_deform_type, 'LAPLACIAN')
        self.assertEqual(self.activate("Volume Smooth"), volume)
        self.assertEqual(relax.smooth_deform_type, 'SHAPE_RELAX')
        self.assertEqual(self.activate("Smooth"), original)
        self.dab("Shape Relax", 0.75, brush_toggle='SMOOTH')
        self.assertEqual(bpy.context.tool_settings.sculpt.brush, relax)
        self.assertEqual(original.smooth_deform_type, 'LAPLACIAN')

    def test_relax_stroke_reference(self):
        # Multiple overlapping dabs must stay on the surface from before the entire stroke.
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=4)
        mesh = bpy.context.object.data
        rng = Random(236)
        for v in mesh.vertices:
            v.co *= rng.uniform(0.96, 1.04)
        mesh.update()
        before = positions(mesh)
        surface = BVHTree.FromPolygons(before, [f.vertices[:] for f in mesh.polygons], all_triangles=True)
        self.enter_sculpt()
        self.dab("Shape Relax", 0.45, points=[(i * 0.04, 0, 1) for i in range(-6, 7)])
        bpy.ops.object.mode_set(mode='OBJECT')
        moved = [v.co for v in mesh.vertices if (v.co - before[v.index]).length > 1e-5]
        self.assertTrue(moved)
        self.assertLess(max(surface.find_nearest(co)[3] for co in moved), 1e-5)

    def test_mask_radius_and_deformation(self):
        center = 6 * 13 + 6
        for name in BRUSHES:
            with self.subTest(name=name):
                mesh = uneven_grid(spike=name == "Volume Smooth").data
                mask = mesh.attributes.new(".sculpt_mask", 'FLOAT', 'POINT')
                mask.data[center - 2].value = 1.0
                before = positions(mesh)
                self.enter_sculpt()
                self.dab(name, 0.75)
                bpy.ops.object.mode_set(mode='OBJECT')
                after = positions(mesh)
                self.assertEqual(after[center - 2], before[center - 2])
                for p, q in zip(before, after):
                    if p.length > 0.75:
                        self.assertEqual(p, q)
                if name == "Volume Smooth":
                    self.assertLess(after[center].z, before[center].z)
                else:
                    # The grid is curved across X and straight along Y. The displaced
                    # vertex can return along Y without lifting off the surface.
                    self.assertLess(abs(after[center].y), 0.09)
                    self.assertAlmostEqual(after[center].z, 0.0, delta=0.002)

    def test_volume(self):
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=4)
        mesh = bpy.context.object.data
        rng = Random(948)
        for v in mesh.vertices:
            v.co *= rng.uniform(0.98, 1.02)
        mesh.update()

        def measure():
            bm = bmesh.new()
            bm.from_mesh(mesh)
            volume = bm.calc_volume()
            rms = math.sqrt(sum((v.co.length - 1.0) ** 2 for v in bm.verts) / len(bm.verts))
            bm.free()
            return volume, rms

        initial, noise = measure()
        self.enter_sculpt()
        self.dab("Volume Smooth", 1.5)
        bpy.ops.object.mode_set(mode='OBJECT')
        volume, filtered = measure()
        print(f"Volume Smooth brush: volume change {volume / initial - 1:+.6%}, "
              f"RMS {noise:.6f} -> {filtered:.6f}")
        self.assertLess(filtered, 0.95 * noise)
        self.assertLess(abs(volume / initial - 1), 0.003)

    def test_multires_and_dyntopo(self):
        for backend in ('MULTIRES', 'DYNTOPO'):
            for name in BRUSHES:
                with self.subTest(backend=backend, name=name):
                    obj = uneven_grid(spike=True)
                    if backend == 'MULTIRES':
                        mod = obj.modifiers.new("Multires", 'MULTIRES')
                        bpy.ops.object.multires_subdivide(modifier=mod.name)
                        mod.levels = mod.sculpt_levels = 1
                    before = positions(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data)
                    self.enter_sculpt()
                    if backend == 'DYNTOPO':
                        bpy.context.tool_settings.sculpt.detail_type_method = 'MANUAL'
                        self.assertEqual(bpy.ops.sculpt.dynamic_topology_toggle(), {'FINISHED'})
                    self.dab(name, 0.75)
                    if backend == 'DYNTOPO':
                        self.assertEqual(bpy.ops.sculpt.dynamic_topology_toggle(), {'FINISHED'})
                    bpy.ops.object.mode_set(mode='OBJECT')
                    if backend == 'MULTIRES':
                        self.assertEqual(bpy.ops.object.modifier_apply(modifier=mod.name), {'FINISHED'})
                    after = positions(obj.data)
                    self.assertEqual(len(before), len(after))
                    self.assertTrue(all(math.isfinite(p.length) for p in after))
                    # Dyntopo may reorder vertices when converting to and from BMesh.
                    self.assertNotEqual({tuple(p) for p in before}, {tuple(p) for p in after})


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
