# SPDX-License-Identifier: GPL-2.0-or-later
"""Slide the selected cage along its adjacent edges, preserving mirror clipping."""
import bpy
from bpy.types import Operator
from mathutils import Vector
import retopology_geometry as topology


def slide_rails(bm, edge_mode):
    selected = [e for e in bm.edges if e.select and not e.hide]
    if not edge_mode or not selected:
        return {v.index: [e.other_vert(v).co.copy() for e in v.link_edges
                          if not e.hide and not e.other_vert(v).hide]
                for v in bm.verts if v.select and not v.hide}
    # Tag the two sides consistently along a path, including around bends.
    order, closed = topology.chain(selected)
    neighbors = {v: [[], []] for v in order}
    for a, b in zip(order, order[1:] + (order[:1] if closed else [])):
        edge = bm.edges.get((a, b))
        for loop in edge.link_loops:
            if loop.face.hide:
                continue
            left = int(loop.vert != a)
            for end, rail in ((loop.vert, loop.link_loop_prev.vert),
                              (loop.link_loop_next.vert, loop.link_loop_next.link_loop_next.vert)):
                if rail not in neighbors and not rail.hide:
                    neighbors[end][left].append(rail)
    return {v.index: [min(group, key=lambda w: (w.co - v.co).length_squared).co.copy() if group else None
                      for group in sides] for v, sides in neighbors.items()}


class RETOPOLOGY_OT_slide(Operator):
    bl_idname = "retopology.slide"
    bl_label = "Slide Vertices or Edges"
    bl_options = {'UNDO', 'BLOCKING'}

    @classmethod
    def poll(cls, context):
        return bool(context.mode == 'RETOPOLOGY' and context.region_data and context.object.data.is_editable)

    def invoke(self, context, event):
        from .retopology import Surface
        self.owner = context.object
        self.mesh = self.owner.data
        self.vertex_count = len(self.mesh.vertices)
        bm = topology.from_mesh(self.mesh)
        try:
            self.edge_mode = 'EDGE' in context.scene.retopology_select_mode and any(e.select for e in bm.edges)
            self.rails = slide_rails(bm, self.edge_mode)
        except ValueError as error:
            self.report({'INFO'}, str(error))
            return {'CANCELLED'}
        finally:
            bm.free()
        surface = Surface(context)
        self.start = Vector((event.mouse_region_x, event.mouse_region_y))
        self.original = {i: self.mesh.vertices[i].co.copy() for i in self.rails}
        self.axes = {}
        for i, rails in self.rails.items():
            origin = surface.screen(self.original[i])
            if origin is None:
                continue
            axes = {j: xy - origin for j, co in enumerate(rails) if co is not None
                    and (xy := surface.screen(co)) is not None and (xy - origin).length > .1}
            if axes:
                self.axes[i] = axes
        if not self.axes:
            self.report({'INFO'}, "Select vertices or one edge loop with adjacent geometry")
            return {'CANCELLED'}
        self.anchor = min(self.axes, key=lambda i: (surface.screen(self.original[i]) - self.start).length)
        context.workspace.status_text_set("Slide along adjacent edges    LMB / Enter: Confirm    Esc: Cancel")
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        from .retopology import Surface, _CACHE
        if len(self.mesh.vertices) != self.vertex_count:
            context.workspace.status_text_set(None)
            return {'CANCELLED'}
        cancel = event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or context.object != self.owner
        if cancel:
            for i, co in self.original.items():
                self.mesh.vertices[i].co = co
        elif event.type == 'MOUSEMOVE':
            delta = Vector((event.mouse_region_x, event.mouse_region_y)) - self.start
            anchor = self.axes[self.anchor]
            side = max(anchor, key=lambda j: delta.dot(anchor[j].normalized()))
            factor = max(0., min(1., delta.dot(anchor[side]) / anchor[side].length_squared))
            surface = Surface(context)
            for i, axes in self.axes.items():
                j = side if self.edge_mode else max(axes, key=lambda k: delta.dot(axes[k].normalized()))
                start = self.original[i]
                co = start.lerp(self.rails[i][j], factor) if j in axes and factor else start
                self.mesh.vertices[i].co = surface.mirror_clip.point(co, start)
        elif event.type not in {'RET', 'NUMPAD_ENTER', 'LEFTMOUSE'} or event.value != 'PRESS':
            return {'RUNNING_MODAL'}
        self.mesh.update()
        _CACHE.clear()
        context.area.tag_redraw()
        if event.type == 'MOUSEMOVE' and not cancel:
            return {'RUNNING_MODAL'}
        context.workspace.status_text_set(None)
        return {'CANCELLED'} if cancel else {'FINISHED'}
