# SPDX-License-Identifier: GPL-2.0-or-later
"""FBX export of the generated XBiped skin hierarchy."""
from functools import partial

import bpy
import numpy as np
from bpy.props import BoolProperty, StringProperty
from bpy.types import Operator
from bpy_extras.io_utils import ExportHelper, axis_conversion
from bl_operators import skin_layers

from . import mesh_bindings, skin_names


def skin_weights(obj, rig, mesh):
    """Read the Armature modifier's composite channels on the final FBX vertex domain."""
    source = obj.get("_skin_source") or obj.get("_skin_deform_source")
    if (not source or source not in mesh.attributes or obj.get("_skin_armature") != rig or
            not any(m.use_vertex_groups and m.persistent_uid == obj.get("_skin_modifier")
                    for m in mesh_bindings.modifiers_for(obj, rig)) or skin_layers.topology_error(obj)):
        return None  # The armature uses native groups in these cases.

    weights = {}
    muted = skin_layers.muted_channels(obj)
    for group in obj.vertex_groups:
        channel = group.skin_channel
        if not channel or channel in muted:
            continue
        attribute = mesh.attributes.get(f"{source}_r{channel}")
        if attribute and attribute.domain == 'POINT' and attribute.data_type == 'FLOAT':
            values = skin_layers.read_values(mesh, attribute.name)
            indices = np.flatnonzero(values > 0)
            if indices.size:
                weights[group.name] = (indices.astype(np.int32), values[indices].astype(np.float64))
    return weights


class XBONE_OT_export_xbiped_fbx(Operator, ExportHelper):
    bl_idname = "xbone.export_xbiped_fbx"
    bl_label = "Export XBiped FBX"
    bl_description = "Export the XBiped deform skeleton and its skin weights"

    filename_ext = ".fbx"
    filter_glob: StringProperty(default="*.fbx", options={'HIDDEN'})
    include_meshes: BoolProperty(name="Include Bound Meshes", default=True,
                                 description="Export bound meshes with their active SkinTools or vertex group weights")
    apply_modifiers: BoolProperty(name="Apply Modifiers", default=True,
                                  description="Export viewport-enabled mesh modifiers and keep the armature as a skin binding")
    bake_anim: BoolProperty(name="Baked Animation", default=False,
                            description="Bake the evaluated pose on each frame of the scene range")

    @classmethod
    def poll(cls, context):
        if context.mode not in {'OBJECT', 'POSE'}:
            return False
        rig = mesh_bindings.current_rig(context)
        if not rig or rig.get("rigging_role") != "RIG":
            return False
        guide = rig.get("rigging_guide")
        return bool(rig.data.get(skin_names.SCHEME) or (guide and guide.get("xbiped")))

    def execute(self, context):
        from io_scene_fbx import export_fbx_bin

        rig = mesh_bindings.current_rig(context)
        weights = {}
        if self.include_meshes:
            weights = {obj: partial(skin_weights, obj, rig) for obj in mesh_bindings.bound_meshes(context.scene, rig)
                       if obj.name in context.view_layer.objects}

        scene = context.scene
        frame, subframe = scene.frame_current, scene.frame_subframe
        position = rig.data.pose_position
        active = context.view_layer.objects.active
        mode = active.mode if active else 'OBJECT'
        try:
            if mode != 'OBJECT':
                bpy.ops.object.mode_set(mode='OBJECT')
            rig.data.pose_position = 'POSE' if self.bake_anim else 'REST'
            context.view_layer.update()
            return export_fbx_bin.save_single(
                self, scene, context.evaluated_depsgraph_get(), filepath=self.filepath,
                context_objects=sorted([rig, *weights], key=lambda obj: obj.name),
                object_types={'ARMATURE', 'MESH'}, skin_weights=weights,
                global_matrix=axis_conversion(to_forward='-Z', to_up='Y').to_4x4(),
                axis_forward='-Z', axis_up='Y', apply_unit_scale=True,
                use_armature_deform_only=True, add_leaf_bones=False, use_mesh_modifiers=self.apply_modifiers,
                mesh_smooth_type='OFF', use_mesh_edges=False, use_tspace=False,
                bake_anim=self.bake_anim, bake_anim_use_nla_strips=False, bake_anim_use_all_actions=False,
                bake_anim_step=1.0, bake_anim_simplify_factor=0.0)
        finally:
            rig.data.pose_position = position
            if (scene.frame_current, scene.frame_subframe) != (frame, subframe):
                scene.frame_set(frame, subframe=subframe)
            context.view_layer.update()
            if mode != 'OBJECT' and active.mode != mode:
                bpy.ops.object.mode_set(mode=mode)


def menu_export(self, context):
    self.layout.operator(XBONE_OT_export_xbiped_fbx.bl_idname, text="XBiped (.fbx)")
