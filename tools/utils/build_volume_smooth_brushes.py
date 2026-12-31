# SPDX-License-Identifier: GPL-2.0-or-later
"""Build both sculpt assets with this fork's Blender in background mode.

blender --background --factory-startup --python-exit-code 1 --python tools/utils/build_volume_smooth_brushes.py
"""

from math import cos, sin
from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
from mathutils import Vector, noise


BRUSHES = Path(__file__).resolve().parents[2] / "assets" / "brushes"
CENTER = Vector((-0.42, -0.50, 0))
RADIUS = 1.53


def material(name, color=None, emission=False):
    mat = bpy.data.materials.new(name)
    tree = mat.node_tree
    shader = tree.nodes.new("ShaderNodeEmission" if emission else "ShaderNodeBsdfPrincipled")
    if color:
        shader.inputs[0].default_value = (*color, 1)
    else:
        attribute = tree.nodes.new("ShaderNodeAttribute")
        attribute.attribute_name = "smoothness"
        tree.links.new(attribute.outputs["Fac"], shader.inputs[0])
    if not emission:
        shader.inputs["Roughness"].default_value = 0.39
    tree.links.new(shader.outputs[0], tree.nodes["Material Output"].inputs["Surface"])
    return mat


def arrow(angle, length, radius, mat):
    # A short curved arrow follows the silhouette when the radius is nonzero.
    def point(s, t):
        a = angle + s / radius if radius else angle
        direction = Vector((cos(a), sin(a), 0))
        base = CENTER + Vector((0, 0, 1.9))
        if radius:
            return base + direction * (radius + t)
        return base + direction * (1.42 + s) + Vector((-sin(a), cos(a), 0)) * t

    sign = 1 if length > 0 else -1
    neck = length - sign * 0.19
    outline = [(neck * i / 12, 0.039) for i in range(13)]
    outline += [(neck, 0.118), (length, 0), (neck, -0.118)]
    outline += [(neck * i / 12, -0.039) for i in range(12, -1, -1)]
    mesh = bpy.data.meshes.new("Arrow")
    mesh.from_pydata([point(*p) for p in outline], [], [range(len(outline))])
    mesh.materials.append(mat)
    obj = bpy.data.objects.new("Arrow", mesh)
    obj.visible_shadow = False
    obj.visible_diffuse = False
    bpy.context.collection.objects.link(obj)


def sculpt_example(relax):
    if relax:
        bpy.ops.mesh.primitive_uv_sphere_add(segments=34, ring_count=17, radius=RADIUS, location=CENTER)
        ball = bpy.context.object
        ball.rotation_euler = (1.32, -0.6, -0.13)
        ball.data.materials.append(material("Graphite", (0.09, 0.10, 0.11)))
        ball.data.materials.append(material("Quads", (0.79, 0.83, 0.86)))
        wire = ball.modifiers.new("Quads", 'WIREFRAME')
        wire.use_replace = False
        wire.thickness = 0.028
        wire.material_offset = 1
        mat = material("Slide", (0.16, 0.91, 0.84), True)
        for sign in (-1, 1):
            arrow(0.85 + sign * 0.03, sign * 0.60, 1.65, mat)
    else:
        bpy.ops.mesh.primitive_uv_sphere_add(segments=240, ring_count=140, radius=RADIUS, location=CENTER)
        ball = bpy.context.object
        smoothness = ball.data.attributes.new("smoothness", 'FLOAT', 'POINT')
        for vert in ball.data.vertices:
            co = vert.co
            amount = min(1.0, max(0.0, (1.36 - co.z - 0.18 * co.x - 0.22 * co.y) * 6.3))
            smoothness.data[vert.index].value = 0.87 - 0.69 * amount
            co *= 1 + amount * (0.039 - 0.108 * noise.voronoi(co * 4.5)[0][0] ** 2)
        ball.data.materials.append(material("Clay"))
        mat = material("Volume", (1, 0.26, 0.12), True)
        for angle in (0.515, 0.822, 1.129):
            arrow(angle, 0.395, 0, mat)
    ball.data.polygons.foreach_set("use_smooth", [True] * len(ball.data.polygons))


def preview(brush, path, relax):
    scene = bpy.context.scene
    for obj in scene.objects:
        obj.hide_render = True

    bpy.ops.object.camera_add(location=(0, 0, 5))
    scene.camera = bpy.context.object
    scene.camera.data.type = 'ORTHO'
    scene.camera.data.ortho_scale = 2.50
    bpy.ops.object.light_add(type='AREA', location=(1.6, 3, 4.5))
    key = bpy.context.object
    key.rotation_euler = (CENTER - key.location).to_track_quat('-Z', 'Y').to_euler()
    key.data.energy = 156
    key.data.size = 2.5
    sculpt_example(relax)

    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 96
    scene.cycles.adaptive_threshold = 0.003
    scene.cycles.max_bounces = 1
    scene.cycles.use_denoising = False
    scene.render.film_transparent = True
    scene.render.resolution_x = scene.render.resolution_y = 256
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = 'Standard'
    scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)
    with bpy.context.temp_override(id=brush):
        if bpy.ops.ed.lib_id_load_custom_preview(filepath=str(path)) != {'FINISHED'}:
            raise RuntimeError(f"Unable to set preview for {brush.name}")


def build():
    if not bpy.app.background or bpy.data.filepath:
        raise RuntimeError("Run in background with --factory-startup and no file open")
    source = BRUSHES / "essentials_brushes-mesh_sculpt.blend"
    with bpy.data.libraries.load(str(source), assets_only=True) as (_, data):
        data.brushes = ["Smooth"]
    smooth = data.brushes[0]
    modes = bpy.types.Brush.bl_rna.properties["smooth_deform_type"].enum_items
    brushes = set()
    with TemporaryDirectory() as temp:
        for name, mode in (("Volume Smooth", 'VOLUME'), ("Shape Relax", 'SHAPE_RELAX')):
            brush = smooth.copy()
            brush.name = name
            brush.smooth_deform_type = mode
            brush.asset_mark()
            brush.asset_data.catalog_id = smooth.asset_data.catalog_id
            brush.asset_data.description = modes[mode].description
            preview(brush, Path(temp) / (name + ".png"), mode == 'SHAPE_RELAX')
            brushes.add(brush)
    bpy.data.libraries.write(str(BRUSHES / "volume_smooth.blend"), brushes, fake_user=True, compress=True)


if __name__ == "__main__":
    build()
