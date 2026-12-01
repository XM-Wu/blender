# SPDX-License-Identifier: GPL-2.0-or-later
"""Centered parallel loop cuts on the editable retopology cage."""
from dataclasses import dataclass

import bpy
import bmesh
import gpu
from bpy.props import IntProperty
from bpy.types import Operator
from gpu_extras.batch import batch_for_shader
from mathutils import Vector

import retopology_geometry as topology
from . import retopology_pen as pen


@dataclass
class Ring:
    edges: list  # (edge index, oriented start, end)
    faces: list  # (face index, first crossing, second crossing)


def trace(bm, edge, start):
    bm.faces.index_update()
    bm.edges.index_update()
    bm.verts.index_update()
    crossings = topology.loop_crossings(edge, start, .5, visible_only=True)
    edges = []
    faces = {}
    for i, (edge, a, _) in enumerate(crossings):
        edges.append((edge.index, a.index, edge.other_vert(a).index))
        for face in edge.link_faces:
            if not face.hide and len(face.verts) == 4:
                faces.setdefault(face.index, []).append(i)
    if any(len(indices) > 2 for indices in faces.values()):
        raise ValueError("The loop crosses the same face twice")
    return Ring(edges, [(index, *indices) for index, indices in faces.items() if len(indices) == 2])


def pick_ring(mesh, surface, xy, cache):
    _, index, _ = pen.pick(mesh, surface, xy)
    if index < 0:
        return None
    key = (mesh.session_uid, index)
    if cache.get("cut_ring_key") != key:
        bm = topology.from_mesh(mesh)
        try:
            bm.edges.ensure_lookup_table()
            edge = bm.edges[index]
            ring = trace(bm, edge, edge.verts[0])
        except ValueError:
            ring = None
        finally:
            bm.free()
        cache.update(cut_ring_key=key, cut_ring=ring)
    return cache["cut_ring"]


def drag_offset(delta, axis):
    return delta.dot(axis) / max(axis.length_squared, 1e-8) if delta.length > 2 else 0.0


def factors(count, offset):
    spacing = 1.0 / (count + 1)
    shift = min(spacing * .98, max(-spacing * .98, offset))
    return [i * spacing + shift for i in range(1, count + 1)]


def split(bm, ring, values, project):
    bm.edges.ensure_lookup_table()
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    faces = [(bm.faces[index], i, j) for index, i, j in ring.faces]
    rails = [(bm.edges[index], bm.verts[a], bm.verts[b]) for index, a, b in ring.edges]
    cuts = []
    for edge, start, end in rails:
        a, b = start.co.copy(), end.co.copy()
        row = []
        previous = 0.0
        for t in values:
            _, v = bmesh.utils.edge_split(edge, start, (t - previous) / (1 - previous))
            v.co = project(a.lerp(b, t))
            row.append(v)
            start, previous = v, t
            if t != values[-1]:
                edge = bm.edges.get((v, end))
        cuts.append(row)
    loop_edges = []
    for face, i, j in faces:
        for k, (v, w) in enumerate(zip(cuts[i], cuts[j])):
            other, _ = bmesh.utils.face_split(face, v, w)
            loop_edges.append(bm.edges.get((v, w)))
            if k + 1 < len(values) and cuts[i][k+1] not in face.verts[:]:
                face = other
    topology.select(bm, [])
    for row in cuts:
        for v in row:
            v.select = True
    for edge in loop_edges:
        edge.select_set(True)


def draw(surface, mesh, ring, values):
    if ring is None:
        return
    segments, dots = [], []
    for t in values:
        points = [surface.screen(surface.project(mesh.vertices[a].co.lerp(mesh.vertices[b].co, t)))
                  for _, a, b in ring.edges]
        for _, i, j in ring.faces:
            if points[i] is not None and points[j] is not None:
                segments.extend((points[i].to_3d(), points[j].to_3d()))
        if not ring.faces:
            dots.extend(p.to_3d() for p in points if p is not None)
    if segments:
        shader = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
        shader.bind()
        shader.uniform_float("color", (1, .71, .04, 1))
        shader.uniform_float("viewportSize", gpu.state.viewport_get()[2:])
        shader.uniform_float("lineWidth", 2)
        batch_for_shader(shader, 'LINES', {"pos": segments}).draw(shader)
    if dots:
        shader = gpu.shader.from_builtin('POINT_UNIFORM_COLOR')
        shader.bind()
        shader.uniform_float("color", (1, .71, .04, 1))
        shader.uniform_float("size", 6)
        gpu.state.program_point_size_set(True)
        try:
            batch_for_shader(shader, 'POINTS', {"pos": dots}).draw(shader)
        finally:
            gpu.state.program_point_size_set(False)


class LoopTool:
    @classmethod
    def poll(cls, ctx):
        if ctx.mode != 'RETOPOLOGY' or not ctx.region_data or not ctx.object.data.is_editable:
            return False
        tool = ctx.workspace.tools.from_space_view3d_mode('RETOPOLOGY')
        return bool(tool and tool.idname == 'builtin.retopo_loops')


class RETOPOLOGY_OT_loop_count(LoopTool, Operator):
    bl_idname = "retopology.loop_count"
    bl_label = "Adjust Number of Loop Cuts"
    bl_options = {'INTERNAL'}
    step: IntProperty(default=1)

    def execute(self, ctx):
        ctx.scene.retopology_loop_cuts += self.step
        ctx.area.tag_redraw()
        return {'FINISHED'}


class RETOPOLOGY_OT_loop_insert(LoopTool, Operator):
    bl_idname = "retopology.loop_insert"
    bl_label = "Insert Loop Cuts"
    bl_options = {'UNDO', 'BLOCKING'}

    def invoke(self, ctx, event):
        from . import retopology as rt
        self.owner = ctx.object
        self.mesh = self.owner.data
        self.start = Vector((event.mouse_region_x, event.mouse_region_y))
        surface = rt.Surface(ctx)
        if not surface.targets:
            self.report({'INFO'}, "Add a visible mesh in Retopology Targets")
            return {'CANCELLED'}
        self.ring = pick_ring(self.mesh, surface, self.start, rt._CACHE)
        if self.ring is None:
            return {'CANCELLED'}
        _, a, b = self.ring.edges[0]
        start, end = (surface.screen(self.mesh.vertices[i].co) for i in (a, b))
        if start is None or end is None:
            return {'CANCELLED'}
        self.axis = end - start
        self.count = ctx.scene.retopology_loop_cuts
        self.offset = 0.0
        self.sizes = (len(self.mesh.vertices), len(self.mesh.edges), len(self.mesh.polygons))
        self.preview = {"region": ctx.region.as_pointer(), "object": self.owner, "tool": "Loops",
                        "gesture": "LOOP_CUT", "path": [self.start], "result": None, "ring": self.ring,
                        "values": factors(self.count, 0)}
        rt._PREVIEW = self.preview
        ctx.area.tag_redraw()
        ctx.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def cancel(self, ctx):
        from . import retopology as rt
        if rt._PREVIEW is self.preview:
            rt._PREVIEW = None
        ctx.area.tag_redraw()

    def modal(self, ctx, event):
        from . import retopology as rt
        if (event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or ctx.object != self.owner
                or self.owner.data != self.mesh or not self.poll(ctx) or rt._PREVIEW is not self.preview
                or self.sizes != (len(self.mesh.vertices), len(self.mesh.edges), len(self.mesh.polygons))):
            self.cancel(ctx)
            return {'CANCELLED'}
        if event.ctrl and event.type in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE'} and event.value == 'PRESS':
            self.count = min(64, max(1, self.count + (1 if event.type == 'WHEELUPMOUSE' else -1)))
        release = event.type == 'LEFTMOUSE' and event.value == 'RELEASE'
        if release or event.type == 'MOUSEMOVE':
            delta = Vector((event.mouse_region_x, event.mouse_region_y)) - self.start
            self.offset = drag_offset(delta, self.axis)
        self.preview['values'] = factors(self.count, self.offset)
        ctx.area.tag_redraw()
        if not release:
            return {'RUNNING_MODAL'}
        bm = topology.from_mesh(self.mesh)
        try:
            split(bm, self.ring, self.preview['values'], rt.Surface(ctx).project)
            # Only the parallel cuts are selected, not the band between them.
            bm.normal_update()
            bm.to_mesh(self.mesh)
            self.mesh.update()
            ctx.scene.retopology_loop_cuts = self.count
            rt._CACHE.clear()
        except (ValueError, RuntimeError) as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        finally:
            bm.free()
            self.cancel(ctx)
        return {'FINISHED'}
