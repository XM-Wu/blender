# SPDX-License-Identifier: GPL-2.0-or-later
"""Per-object retopology surface distance and viewport settings."""

import json

import bpy
import numpy as np
from .retopology_uv import RETOPOLOGY_OT_transfer_uv
from bpy.props import FloatProperty
from bpy.types import Operator, Panel
from mathutils import Vector


def draw_settings(layout, context):
    from . import retopology_mirror

    obj = context.object
    units = context.scene.unit_settings
    value = obj.retopology_surface_offset
    if units.system == 'NONE':
        distance = f"{value:.5g}"
    else:
        distance = bpy.utils.units.to_string(units.system, 'LENGTH', value * units.scale_length, precision=4)
    col = layout.column(align=True)
    col.label(text="Target Surface")
    row = col.row(align=True)
    row.operator_context = 'INVOKE_DEFAULT'
    row.operator("retopology.set_surface_offset", icon='MOD_SHRINKWRAP')
    row.label(text=distance)
    col.prop(obj, "retopology_overlay_bias", slider=True)
    col.operator("retopology.transfer_uv", icon='GROUP_UVS')
    layout.separator()
    retopology_mirror.draw_settings(layout, context)


class VIEW3D_PT_retopology_mesh_settings(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'HEADER'
    bl_label = "Retopo Mesh Settings"
    bl_ui_units_x = 20

    def draw(self, context):
        draw_settings(self.layout, context)


class DATA_PT_retopology_mesh_settings(Panel):
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = 'data'
    bl_label = "Retopo Mesh Settings"

    @classmethod
    def poll(cls, context):
        from .retopology import is_retopo
        return is_retopo(context.object) and context.object.mode in {'OBJECT', 'RETOPOLOGY'}

    def draw(self, context):
        draw_settings(self.layout, context)


def positions(collection):
    coords = np.empty((len(collection), 3), dtype=np.float32)
    collection.foreach_get("co", coords.ravel())
    return coords


class OffsetEdit:
    """Cache footpoints and world-unit normal directions once for a modal adjustment."""
    def __init__(self, context):
        from . import retopology_patch as patch
        from .retopology import Surface

        self.owner = context.active_object
        self.source_mesh = self.mesh = self.owner.data
        self.original = positions(self.mesh.vertices)
        self.distance = self.owner.retopology_surface_offset
        self.raw_draft = self.owner.retopo_patch_draft
        self.draft = json.loads(self.raw_draft) if self.raw_draft else None
        self.keys = {block.name: positions(block.data) for block in self.mesh.shape_keys.key_blocks} if self.mesh.shape_keys else {}
        self.changed = False
        self.copy = None
        self.surface = surface = Surface(context, self.owner)
        if (len(self.original) or self.draft) and not surface.targets:
            raise ValueError("Choose a visible target mesh before setting the surface offset")
        if abs(surface.matrix.to_3x3().determinant()) < 1e-18:
            raise ValueError("The Retopo Mesh needs a non-zero scale")

        inverse_linear = surface.inverse.to_3x3()

        def prepare(coords):
            bases = np.empty((len(coords), 3), dtype=np.float32)
            directions = np.empty_like(bases)
            for i, co in enumerate(coords):
                found = surface.nearest(Vector(co))
                if found is None:
                    raise ValueError("Could not find a surface on the assigned targets")
                p, normal = found[1]
                bases[i] = surface.inverse @ p
                directions[i] = inverse_linear @ normal.normalized()
            return bases, directions

        self.base, self.direction = prepare(self.original)
        self.line_samples = {}
        if self.draft:
            patch.refresh_geometry(self.mesh, self.draft["lines"])
            self.bindings = patch.bound_nodes(self.draft["lines"])
            for key, line in self.draft["lines"].items():
                if not line.get("verts"):
                    self.line_samples[key] = prepare(line["points"])

    def update(self, value):
        if self.owner.data != self.mesh or len(self.mesh.vertices) != len(self.original):
            raise ValueError("The Retopo Mesh changed during the offset adjustment")
        # If this object shares its data, localize only this object's result.
        if self.copy is None and self.mesh.users > 1 and len(self.original):
            self.copy = self.mesh.copy()
            self.owner.data = self.mesh = self.copy
        self.changed = True
        coords = self.base + self.direction * value
        clip = self.surface.mirror_clip
        if clip.planes:
            for i, co in enumerate(coords):
                coords[i] = clip.point(Vector(co), Vector(self.original[i]))
        self.mesh.vertices.foreach_set("co", coords.ravel())
        if self.keys:
            delta = coords - self.original
            for name, old in self.keys.items():
                self.mesh.shape_keys.key_blocks[name].data.foreach_set("co", (old + delta).ravel())
        if self.draft:
            for key, line in self.draft["lines"].items():
                if line.get("verts"):
                    line["points"] = coords[line["verts"]].tolist()
                else:
                    base, direction = self.line_samples[key]
                    points = base + direction * value
                    if clip.planes:
                        for i, point in enumerate(points):
                            points[i] = clip.point(Vector(point))
                    for idx in (0,-1):
                        vi = self.bindings.get(line["nodes"][idx])
                        if vi is not None:
                            points[idx] = coords[vi]
                    line["points"] = points.tolist()
            self.owner.retopo_patch_draft = json.dumps(self.draft, separators=(',', ':'))
        self.owner.retopology_surface_offset = value
        self.mesh.update()

    def restore(self):
        if not self.changed or self.owner.data != self.mesh or len(self.mesh.vertices) != len(self.original):
            return
        if self.copy is not None:
            self.owner.data = self.source_mesh
            if self.copy.users == 0:
                bpy.data.meshes.remove(self.copy)
        else:
            self.mesh.vertices.foreach_set("co", self.original.ravel())
            for name, old in self.keys.items():
                self.mesh.shape_keys.key_blocks[name].data.foreach_set("co", old.ravel())
            self.mesh.update()
        self.owner.retopo_patch_draft = self.raw_draft
        self.owner.retopology_surface_offset = self.distance
        self.changed = False


class RETOPOLOGY_OT_set_surface_offset(Operator):
    bl_idname = "retopology.set_surface_offset"
    bl_label = "Surface Offset"
    bl_description = "Place the whole mesh and patch draft at a signed distance along the nearest target normals"
    bl_options = {'REGISTER', 'UNDO'}

    distance: FloatProperty(name="Distance", subtype='DISTANCE', precision=5,
                            soft_min=-.1, soft_max=.1, step=.1,
                            description="World-space distance; positive follows the target normals")

    @classmethod
    def poll(cls, context):
        from .retopology import is_retopo
        obj = context.active_object
        return bool(is_retopo(obj) and obj.is_editable and obj.data.is_editable and obj.mode in {'OBJECT','RETOPOLOGY'})

    def invoke(self, context, event):
        try:
            self._edit = OffsetEdit(context)
        except (ValueError, RuntimeError) as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        self.distance = self._edit.distance
        self._previewed = None
        return context.window_manager.invoke_props_dialog(self, width=320)

    def draw(self, context):
        self.layout.prop(self, "distance")

    def check(self, context):
        edit = getattr(self, "_edit", None)
        if edit is not None and self.distance != self._previewed:
            if not edit.changed and self.distance == edit.distance:
                return False
            try:
                edit.update(self.distance)
            except (ValueError, RuntimeError) as error:
                self.cancel(context)
                self.report({'WARNING'}, str(error))
                return False
            self._previewed = self.distance
            return True
        return False

    def cancel(self, context):
        edit = getattr(self, "_edit", None)
        if edit is not None:
            edit.restore()
            self._edit = None

    def execute(self, context):
        try:
            edit = getattr(self, "_edit", None)
            if edit is None:
                self._edit = edit = OffsetEdit(context)
                self._previewed = None
            if self._previewed != self.distance:
                edit.update(self.distance)
        except (ValueError, RuntimeError) as error:
            self.cancel(context)
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        self._edit = None
        self._previewed = None
        return {'FINISHED'}


classes = (RETOPOLOGY_OT_transfer_uv, RETOPOLOGY_OT_set_surface_offset, VIEW3D_PT_retopology_mesh_settings, DATA_PT_retopology_mesh_settings)


def redraw_overlays(self, context):
    if context and context.window_manager:
        for win in context.window_manager.windows:
            for area in win.screen.areas:
                if area.type == 'VIEW_3D':
                    area.tag_redraw()


def register_props():
    bpy.types.Object.retopology_surface_offset = FloatProperty(
        name="Surface Offset", subtype='DISTANCE', options={'HIDDEN'})
    bpy.types.Object.retopology_overlay_bias = FloatProperty(
        name="Overlay Depth Bias", description="Lift the retopology overlay towards the viewer in depth-buffer space",
        default=1, min=0, soft_max=8, max=100, precision=2, update=redraw_overlays)


def unregister_props():
    del bpy.types.Object.retopology_overlay_bias
    del bpy.types.Object.retopology_surface_offset
