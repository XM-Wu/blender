# SPDX-License-Identifier: GPL-2.0-or-later
"""Transfer evaluated target corner UVs in world space."""
import bpy
from bpy.types import Operator
from mathutils import Vector, geometry
from mathutils.bvhtree import BVHTree


class UVSource:
    def __init__(self, target):
        self.mesh = target.obj.data
        self.name = target.obj.name
        self.uv = self.mesh.uv_layers.active
        self.mesh.calc_loop_triangles()
        self.vertices = [target.world @ v.co for v in self.mesh.vertices]
        self.triangles = self.mesh.loop_triangles
        self.tree = BVHTree.FromPolygons(self.vertices, [t.vertices[:] for t in self.triangles], all_triangles=True)
        self.normal_sign = -1 if target.reflected else 1

    def footpoint(self, point, offset):
        hit, normal, index, distance = self.tree.find_nearest(point)
        if index is None:
            raise ValueError("Target has no usable surface: " + self.name)
        return point - normal * (self.normal_sign * offset) if offset else point

    def sample(self, point, inside):
        if self.uv is None:
            raise ValueError("Target has no active UV map: " + self.name)
        # At UV seams, choose a source triangle from just inside this face.
        # Sample at the true corner after the choice, so coordinates stay exact.
        _, _, index, _ = self.tree.find_nearest(inside)
        tri = self.triangles[index]
        a, b, c = (self.vertices[i] for i in tri.vertices)
        p = geometry.closest_point_on_tri(point, a, b, c)
        uv = [self.uv.uv[i].vector.to_3d() for i in tri.loops]
        return geometry.barycentric_transform(p, a, b, c, *uv).xy


def transfer(mesh, surface):
    sources = [UVSource(target) for target in surface.targets]
    if not sources or not mesh.polygons:
        raise ValueError("UV transfer requires target surfaces and retopology faces")
    coords = [surface.matrix @ v.co for v in mesh.vertices]
    values = [0.0] * (2 * len(mesh.loops))
    for face in mesh.polygons:
        center = surface.matrix @ face.center
        source = min(sources, key=lambda s: s.tree.find_nearest(center)[3])
        inner = source.footpoint(center, surface.offset)
        for i in face.loop_indices:
            p = source.footpoint(coords[mesh.loops[i].vertex_index], surface.offset)
            uv = source.sample(p, p.lerp(inner, .0001))
            values[2*i:2*i+2] = uv[:]
    # Finish all sampling before modifying an existing map.
    name = mesh.get("_retopo_target_uv", "")
    layer = mesh.uv_layers.get(name) if name else None
    if layer is None:
        layer = mesh.uv_layers.new(name="Retopo UV", do_init=False)
        if layer is None:
            raise ValueError("Cannot add another UV map")
    layer.uv.foreach_set("vector", values)
    mesh["_retopo_target_uv"] = layer.name
    mesh.uv_layers.active = layer
    layer.active_render = True
    mesh.update()
    return layer.name


class RETOPOLOGY_OT_transfer_uv(Operator):
    bl_idname = "retopology.transfer_uv"
    bl_label = "Transfer Target UVs"
    bl_description = "Sample the active UV maps of the target meshes onto the corners of the retopology faces"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, ctx):
        obj = ctx.active_object
        return bool(obj and obj.type == 'MESH' and obj.get("_is_retopo_mesh") and obj.data.is_editable
                    and obj.mode in {'OBJECT','RETOPOLOGY'} and len(obj.data.polygons))

    def execute(self, ctx):
        from .retopology import Surface
        try:
            name = transfer(ctx.object.data, Surface(ctx, owner=ctx.object))
        except (RuntimeError, ValueError) as err:
            self.report({'WARNING'}, str(err))
            return {'CANCELLED'}
        self.report({'INFO'}, name)
        return {'FINISHED'}
