# SPDX-License-Identifier: GPL-2.0-or-later

"""Viewport weight control shared by native weight paint and Skin Tools."""

import bpy
from bpy.types import Gizmo, GizmoGroup


def weight_target(context):
    obj = context.active_object
    if obj and "_skin_source" in obj:
        return obj.skin_layers, "value"
    paint = context.tool_settings.weight_paint
    brush = paint.brush
    if brush is None:
        return None, "weight"
    return (paint.unified_paint_settings if brush.use_unified_weight else brush), "weight"


def slider_bounds(context):
    region = context.region
    scale = context.preferences.system.ui_scale
    right, top, bottom = region.width, region.height, 0
    for other in context.area.regions:
        if other.width <= 1 or other.height <= 1:
            continue
        if not (other.x < region.x + region.width and other.x + other.width > region.x and
                other.y < region.y + region.height and other.y + other.height > region.y):
            continue
        if other.alignment == 'RIGHT':
            right = min(right, other.x - region.x)
        elif other.alignment == 'TOP':
            top = min(top, other.y - region.y)
        elif other.alignment == 'BOTTOM':
            bottom = max(bottom, other.y + other.height - region.y)
    prefs = context.preferences.view
    axis = prefs.mini_axis_type
    if axis == 'GIZMO':
        nav_height = 2.2 * (10 + prefs.gizmo_size_navigate_v3d / 2)
    elif axis == 'MINIMAL':
        nav_height = 40 + 1.6 * prefs.mini_axis_size
    else:
        nav_height = 22
    if prefs.show_navigate_ui and context.space_data.show_gizmo_navigate:
        nav_height += 4 * 30
    bottom += 17 * scale
    top -= (nav_height + 4) * scale
    return right - 28 * scale, bottom, (bottom + top) / 2, scale


class VIEW3D_GT_paint_weight_slider(Gizmo):
    bl_idname = "VIEW3D_GT_paint_weight_slider"
    bl_label = "Paint Weight"
    __slots__ = ("initial_value",)

    def draw(self, context):
        import blf
        import gpu
        from gpu_extras.batch import batch_for_shader

        x, bottom, top, scale = slider_bounds(context)
        owner, prop = weight_target(context)
        if owner is None or top - bottom < 48 * scale:
            return
        value = getattr(owner, prop)
        y = bottom + value * (top - bottom)
        shader = gpu.shader.from_builtin('UNIFORM_COLOR')

        def rect(left, low, right, high, color):
            coords = ((left, low), (right, low), (right, high), (left, high))
            shader.bind()
            shader.uniform_float("color", color)
            batch_for_shader(shader, 'TRI_FAN', {"pos": coords}).draw(shader)

        blend = gpu.state.blend_get()
        try:
            gpu.state.blend_set('ALPHA')
            rect(x - 7 * scale, bottom - 2 * scale, x + 7 * scale, top + 2 * scale, (.08, .08, .08, .85))
            rect(x - 4 * scale, bottom, x + 4 * scale, top, (.37, .37, .37, .9))
            if value > 0:
                rect(x - 4 * scale, bottom, x + 4 * scale, y, (.23, .48, .82, 1))
            rect(x - 19 * scale, y - 8 * scale, x + 19 * scale, y + 8 * scale,
                 (.15, .32, .54, 1) if self.is_highlight or self.is_modal else (.16, .16, .16, 1))
            text = f"{value:.2f}"
            blf.size(0, 11 * scale)
            width, _ = blf.dimensions(0, text)
            blf.position(0, x - width / 2, y - 4 * scale, 0)
            blf.color(0, 1, 1, 1, 1)
            blf.draw(0, text)
        finally:
            gpu.state.blend_set(blend)

    def test_select(self, context, location):
        x, bottom, top, scale = slider_bounds(context)
        if (top - bottom >= 48 * scale and abs(location[0] - x) <= 19 * scale
                and bottom - 8 * scale <= location[1] <= top + 8 * scale):
            return 0
        return -1

    def set_from_mouse(self, context, event):
        _, bottom, top, _ = slider_bounds(context)
        owner, prop = weight_target(context)
        if owner is not None and top > bottom:
            setattr(owner, prop, min(1., max(0., (event.mouse_region_y - bottom) / (top - bottom))))
            context.area.tag_redraw()

    def invoke(self, context, event):
        owner, prop = weight_target(context)
        self.initial_value = getattr(owner, prop)
        self.set_from_mouse(context, event)
        return {'RUNNING_MODAL'}

    def modal(self, context, event, tweak):
        if event.type in {'MOUSEMOVE', 'INBETWEEN_MOUSEMOVE'}:
            self.set_from_mouse(context, event)
        return {'RUNNING_MODAL'}

    def exit(self, context, cancel):
        if cancel:
            owner, prop = weight_target(context)
            if owner is not None:
                setattr(owner, prop, self.initial_value)
        context.area.tag_redraw()


class VIEW3D_GGT_paint_weight_slider(GizmoGroup):
    bl_idname = "VIEW3D_GGT_paint_weight_slider"
    bl_label = "Paint Weight"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'WINDOW'
    bl_options = {'PERSISTENT', 'SHOW_MODAL_ALL'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'PAINT_WEIGHT' and weight_target(context)[0] is not None

    def setup(self, context):
        slider = self.gizmos.new(VIEW3D_GT_paint_weight_slider.bl_idname)
        slider.use_draw_modal = True
        slider.use_event_handle_all = True


classes = ()


def register():
    if not bpy.app.background:
        bpy.utils.register_class(VIEW3D_GT_paint_weight_slider)
        bpy.utils.register_class(VIEW3D_GGT_paint_weight_slider)


def unregister():
    if not bpy.app.background:
        bpy.utils.unregister_class(VIEW3D_GGT_paint_weight_slider)
        bpy.utils.unregister_class(VIEW3D_GT_paint_weight_slider)
