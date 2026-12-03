# SPDX-License-Identifier: GPL-2.0-or-later
"""Transient viewport brush settings shared by XM paint and retopology modes."""
from bpy.types import Panel


def brush_controls(context):
    """Resolve the same property owners used by each paint stroke."""
    if context.mode == 'RETOPOLOGY':
        return [(context.scene, "retopology_radius", "Radius")]
    if context.mode == 'PAINT_WEIGHT' and "_skin_source" in context.active_object:
        state = context.active_object.skin_layers
        return [(state, "radius", "Radius"), (state, "value", "Weight")]
    paint = context.tool_settings.weight_paint if context.mode == 'PAINT_WEIGHT' else context.tool_settings.sculpt
    brush = paint.brush
    if not brush:
        return []
    unified = paint.unified_paint_settings
    size = unified if brush.use_unified_size else brush
    controls = [(size, "unprojected_size" if size.use_locked_size == 'SCENE' else "size", "Radius")]
    if context.mode == 'PAINT_WEIGHT':
        controls.append((unified if brush.use_unified_weight else brush, "weight", "Weight"))
    elif brush.sculpt_capabilities.has_hardness:
        controls.append((brush, "hardness", "Hardness"))
    return controls


class VIEW3D_PT_held_brush_settings(Panel):
    bl_label = "Brush Settings"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'HEADER'
    bl_ui_units_x = 13

    @classmethod
    def poll(cls, context):
        return (context.area is not None and context.area.type == 'VIEW_3D' and
                context.mode in {'PAINT_WEIGHT', 'SCULPT', 'RETOPOLOGY'})

    def draw(self, context):
        col = self.layout.column(align=True)
        col.use_property_decorate = False
        controls = brush_controls(context)
        if not controls:
            col.label(text="Select a brush")
            return
        for owner, prop, label in controls:
            col.prop(owner, prop, text=label, slider=prop in {"weight", "value", "hardness"})
        if context.mode == 'SCULPT':
            brush = context.tool_settings.sculpt.brush
            col.label(text="Falloff")
            col.row(align=True).prop(brush, "curve_distance_falloff_preset", expand=True, icon_only=True)
            if brush.curve_distance_falloff_preset == 'CUSTOM' and brush.curve_distance_falloff:
                col.template_curve_mapping(brush, "curve_distance_falloff", brush=True, use_negative_slope=True)


classes = (VIEW3D_PT_held_brush_settings,)
