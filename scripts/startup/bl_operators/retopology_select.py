# SPDX-License-Identifier: GPL-2.0-or-later
"""Brush and linked-island selection on the editable retopology cage."""
from math import ceil

import bpy
import numpy as np
from bpy.props import BoolProperty
from bpy.types import Operator
from mathutils import Vector

import retopology_geometry as topology
from . import retopology_pen as pen


def apply_hits(mesh, before, hits, subtract):
    if subtract:
        # toggle_selection also clears incident selected faces/edges, but only
        # feed it selected hits: brushing an unselected vertex must never add it.
        selected_hits = [hit & group for hit, group in zip(hits, before)]
        groups = pen.toggle_selection(mesh, before, selected_hits, toggle=True)
        after = pen.connected_selection(mesh, groups)
    else:
        after = [group | hit for group, hit in zip(before, pen.connected_selection(mesh, hits))]
    if before != after:
        pen.set_selection(mesh, before, after)
        mesh.update_gpu_tag()
    return after


def linked_hits(mesh, seed, modes):
    bm = topology.from_mesh(mesh)
    try:
        domain, index = seed
        seq = (bm.verts, bm.edges, bm.faces)[domain]
        seq.ensure_lookup_table()
        element = seq[index]
        if modes == {'FACE'}:
            faces = {element}
            stack = [element]
            while stack:
                face = stack.pop()
                for edge in face.edges:
                    if edge.hide or any(v.hide for v in edge.verts):
                        continue
                    for neighbor in edge.link_faces:
                        if not neighbor.hide and neighbor not in faces:
                            faces.add(neighbor)
                            stack.append(neighbor)
            return [set(), set(), {f.index for f in faces}]
        vertices = {element} if domain == 0 else set(element.verts)
        stack = list(vertices)
        edges = set()
        while stack:
            v = stack.pop()
            for edge in v.link_edges:
                neighbor = edge.other_vert(v)
                if edge.hide or neighbor.hide:
                    continue
                edges.add(edge)
                if neighbor not in vertices:
                    vertices.add(neighbor)
                    stack.append(neighbor)
        # A whole island is a mesh selection: its edges and faces remain
        # selected when switching domains or passing the selection to other tools.
        faces = {f for v in vertices for f in v.link_faces if not f.hide}
        return [
            {v.index for v in vertices} if 'VERT' in modes else set(),
            {e.index for e in edges},
            {f.index for f in faces if all(e in edges for e in f.edges)},
        ]
    finally:
        bm.free()


class ViewSelection:
    @classmethod
    def poll(cls, ctx):
        return bool(ctx.mode == 'RETOPOLOGY' and ctx.region_data and ctx.object.data.is_editable)


class RETOPOLOGY_OT_select_linked_pick(ViewSelection, Operator):
    bl_idname = "retopology.select_linked_pick"
    bl_label = "Select Linked Under Cursor"
    bl_options = {'UNDO'}
    deselect: BoolProperty(default=False, options={'SKIP_SAVE'})

    def invoke(self, ctx, event):
        from .retopology import Surface, _CACHE
        mesh = ctx.object.data
        surface = Surface(ctx)
        xy = Vector((event.mouse_region_x, event.mouse_region_y))
        if not mesh.vertices:
            return {'CANCELLED'}
        seed = pen.element_at(ctx, surface, xy)
        if seed is None:
            face = pen.face_at(ctx, mesh, surface, xy) if mesh.polygons else -1
            if face < 0:
                return {'CANCELLED'}
            seed = (2, face)
        hits = linked_hits(mesh, seed, ctx.scene.retopology_select_mode)
        before = pen.selection(mesh)
        after = apply_hits(mesh, before, hits, self.deselect)
        if before == after:
            return {'CANCELLED'}
        pen.clear_preceding_click()
        import bmesh
        anchor = seed if seed[1] in after[seed[0]] else (-1, -1)
        bmesh.utils._mesh_path_anchor(mesh, *anchor)
        _CACHE.clear()
        ctx.area.tag_redraw()
        return {'FINISHED'}


class RETOPOLOGY_OT_select_paint(ViewSelection, Operator):
    bl_idname = "retopology.select_paint"
    bl_label = "Paint Select"
    bl_options = {'UNDO', 'BLOCKING'}

    @classmethod
    def poll(cls, ctx):
        if not super().poll(ctx):
            return False
        tool = ctx.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        return bool(tool and tool.idname == 'builtin.retopo_select_paint')

    def invoke(self, ctx, event):
        from .retopology import Surface, project_brush_vertices
        self.owner = ctx.object
        self.mesh = ctx.object.data
        mesh = self.mesh
        self.counts = tuple(map(len, pen.elements(mesh)))
        self.original = self.current = pen.selection(mesh)
        self.modes = ctx.scene.retopology_select_mode
        self.radius = ctx.scene.retopology_radius
        self.last = Vector((event.mouse_region_x, event.mouse_region_y))
        surface = Surface(ctx)
        self.screen = project_brush_vertices(mesh, surface)
        # Precompute visible-domain geometry once per stroke. Selection is
        # the only mesh data this modal tool changes.
        hidden = np.empty(len(mesh.vertices), dtype=np.bool_)
        mesh.vertices.foreach_get("hide", hidden)
        self.vertex_ids = np.flatnonzero(~hidden)
        edge_verts = np.empty((len(mesh.edges), 2), dtype=np.int32)
        mesh.edges.foreach_get("vertices", edge_verts.ravel())
        hidden_edges = np.empty(len(mesh.edges), dtype=np.bool_)
        mesh.edges.foreach_get("hide", hidden_edges)
        self.edge_ids = np.flatnonzero(~hidden_edges & ~hidden[edge_verts].any(axis=1))
        self.ends = edge_verts[self.edge_ids]
        valid = np.isfinite(self.screen[self.ends]).all(axis=(1, 2))
        self.ends, self.edge_ids = self.ends[valid], self.edge_ids[valid]
        self.starts = self.screen[self.ends[:, 0]]
        self.axes = self.screen[self.ends[:, 1]] - self.starts
        self.denoms = np.maximum(np.einsum('ij,ij->i', self.axes, self.axes), 1e-12)
        self.adjacent = {}
        if 'FACE' in self.modes:
            for face in mesh.polygons:
                if not face.hide:
                    for i in face.loop_indices:
                        self.adjacent.setdefault(mesh.loops[i].edge_index, []).append(face.index)
        self.stroke_to(ctx, self.last, event.ctrl)
        ctx.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def dab(self, ctx, surface, xy, hits):
        radius_sq = self.radius ** 2
        if 'VERT' in self.modes:
            delta = self.screen[self.vertex_ids] - xy[:]
            for index in self.vertex_ids[np.einsum('ij,ij->i', delta, delta) <= radius_sq]:
                i = int(index)
                if i not in hits[0] and surface.visible(self.mesh.vertices[i].co):
                    hits[0].add(i)
        if 'EDGE' in self.modes or 'FACE' in self.modes:
            t = np.clip(np.einsum('ij,ij->i', xy[:] - self.starts, self.axes) / self.denoms, 0, 1)
            delta = self.starts + self.axes * t[:, None] - xy[:]
            for j in np.flatnonzero(np.einsum('ij,ij->i', delta, delta) <= radius_sq):
                i = int(self.edge_ids[j])
                a, b = self.ends[j]
                co = self.mesh.vertices[int(a)].co.lerp(self.mesh.vertices[int(b)].co, t[j])
                if surface.visible(surface.project(co)):
                    if 'EDGE' in self.modes:
                        hits[1].add(i)
                    if 'FACE' in self.modes:
                        for face in self.adjacent.get(i, ()):
                            # Test just inside that face to avoid painting the back
                            # face that shares a visible silhouette edge.
                            inside = co.lerp(self.mesh.polygons[face].center, .01)
                            p = surface.screen(inside)
                            if p is not None and pen.face_at(ctx, self.mesh, surface, p) == face:
                                hits[2].add(face)
        if 'FACE' in self.modes and self.mesh.polygons:
            i = pen.face_at(ctx, self.mesh, surface, xy)
            if i >= 0:
                hits[2].add(i)

    def stroke_to(self, ctx, xy, subtract):
        from .retopology import Surface, _CACHE, _TOOL_PREVIEWS
        hover = _TOOL_PREVIEWS.get(ctx.window.as_pointer())
        if hover and hover["region"] == ctx.region.as_pointer():
            hover["xy"] = xy
        hits = [set(), set(), set()]
        surface = Surface(ctx)
        count = max(1, ceil((xy-self.last).length / max(1, self.radius*.5)))
        for i in range(1, count+1):
            self.dab(ctx, surface, self.last.lerp(xy, i/count), hits)
        self.last = xy
        after = apply_hits(self.mesh, self.current, hits, subtract) if any(hits) else self.current
        if after != self.current:
            _CACHE.clear()
            self.current = after
        ctx.area.tag_redraw()

    def cancel(self, ctx):
        from .retopology import _CACHE
        if self.owner.data == self.mesh and self.counts == tuple(map(len, pen.elements(self.mesh))):
            pen.set_selection(self.mesh, self.current, self.original)
            self.mesh.update_gpu_tag()
        _CACHE.clear()
        ctx.area.tag_redraw()

    def modal(self, ctx, event):
        if (event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or ctx.object != self.owner
                or self.owner.data != self.mesh or self.counts != tuple(map(len, pen.elements(self.mesh)))
                or not self.poll(ctx)):
            self.cancel(ctx)
            return {'CANCELLED'}
        if event.type == 'MOUSEMOVE' or (event.type == 'LEFTMOUSE' and event.value == 'RELEASE'):
            self.stroke_to(ctx, Vector((event.mouse_region_x, event.mouse_region_y)), event.ctrl)
            if event.type == 'LEFTMOUSE':
                if self.current == self.original:
                    return {'CANCELLED'}
                pen.clear_preceding_click()
                return {'FINISHED'}
        return {'RUNNING_MODAL'}
