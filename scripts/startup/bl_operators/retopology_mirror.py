# SPDX-License-Identifier: GPL-2.0-or-later
"""Native Mirror modifier controls and mirrored wire display for Retopo Mesh objects."""

import json

import bpy
import gpu
import numpy as np
from bpy.app.handlers import persistent
from bpy.props import BoolProperty
from bpy.types import Operator
from gpu_extras.batch import batch_for_shader
from mathutils.bvhtree import BVHTree


_cache = {}


def _retopo(context):
    obj = context.active_object
    return obj if obj and obj.type == 'MESH' and obj.get("_is_retopo_mesh") else None


def modifier(owner):
    """Prefer the active Mirror when there is more than one in the stack."""
    active = owner.modifiers.active
    if active and active.type == 'MIRROR':
        return active
    return next((m for m in owner.modifiers if m.type == 'MIRROR'), None)


class ClipContext:
    def __init__(self, planes):
        self.planes = planes

    def point(self, co, original=None):
        """Clip in the modifier's frame, including scaled or rotated mirror objects."""
        for forward, inverse, axes, tolerance in self.planes:
            local = forward @ co if forward is not None else co
            previous = (forward @ original if forward is not None else original) if original is not None else None
            clamp = [i for i in axes if abs(local[i]) <= tolerance or
                     (previous is not None and (abs(previous[i]) <= tolerance or previous[i] * local[i] < 0))]
            if clamp:
                local = local.copy()
                for i in clamp:
                    local[i] = 0.0
                co = inverse @ local if inverse is not None else local
        return co


_NO_CLIP = ClipContext(())


def clip_context(owner):
    planes = []
    for m in owner.modifiers:
        if m.type != 'MIRROR' or not m.show_viewport or not m.use_clip:
            continue
        axes = tuple(i for i, enabled in enumerate(m.use_axis) if enabled)
        if not axes:
            continue
        forward = inverse = None
        if m.mirror_object:
            forward = m.mirror_object.matrix_world.inverted_safe() @ owner.matrix_world
            inverse = forward.inverted_safe()
        planes.append((forward, inverse, axes, m.merge_threshold))
    return ClipContext(planes) if planes else _NO_CLIP


def clip_movement(surface, co, original):
    clip = getattr(surface, "mirror_clip", None)
    return clip.point(co, original) if clip else co


class RETOPOLOGY_OT_mirror_add(Operator):
    bl_idname = "retopology.mirror_add"
    bl_label = "Add Retopology Mirror"
    bl_description = "Mirror this Retopo Mesh across its local X axis"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = _retopo(context)
        return bool(obj and obj.is_editable and obj.mode in {'OBJECT', 'RETOPOLOGY'} and not modifier(obj))

    def execute(self, context):
        obj = _retopo(context)
        m = obj.modifiers.new("Retopology Mirror", 'MIRROR')
        m.use_axis = (True, False, False)
        m.use_clip = True
        m.use_mirror_merge = True
        m.show_on_cage = True
        return {'FINISHED'}


def _check_bound_draft(obj, m, depsgraph):
    """Avoid silently attaching an existing Patch guide to a different mesh edge."""
    raw = getattr(obj, "retopo_patch_draft", "")
    if not raw:
        return
    draft = json.loads(raw)
    lines = draft.get('lines', {})
    bound = {i for line in lines.values() for i in (*line.get('verts', ()), *line.get('anchors', {}).values())}
    if not bound:
        return
    if any(other.show_viewport for other in list(obj.modifiers)[obj.modifiers.find(m.name) + 1:]):
        raise ValueError("Generate the mesh-bound Patch draft before applying this modifier stack")
    result = obj.evaluated_get(depsgraph).data
    for i in bound:
        if not 0 <= i < min(len(result.vertices), len(obj.data.vertices)) or (
                result.vertices[i].co - obj.data.vertices[i].co).length > 1e-6:
            raise ValueError("Applying Mirror would change vertices used by the Patch draft")
    from .retopology_patch import boundary_edges
    surviving = boundary_edges(result)
    if any(tuple(sorted((a, b))) not in surviving for line in lines.values()
           for a, b in zip(line.get('verts', ()), line.get('verts', ())[1:])):
        raise ValueError("Applying Mirror would close a boundary used by the Patch draft")


class RETOPOLOGY_OT_mirror_apply(Operator):
    bl_idname = "retopology.mirror_apply"
    bl_label = "Apply Retopology Mirror"
    bl_description = "Make the reflected geometry editable and remove its Mirror modifier"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = _retopo(context)
        return bool(obj and obj.is_editable and obj.data.is_editable and
                    obj.mode in {'OBJECT', 'RETOPOLOGY'} and modifier(obj))

    def execute(self, context):
        owner = _retopo(context)
        m = modifier(owner)
        if not m.show_viewport or not any(m.use_axis):
            self.report({'WARNING'}, "Enable the Mirror modifier and a mirror axis before applying")
            return {'CANCELLED'}
        try:
            _check_bound_draft(owner, m, context.evaluated_depsgraph_get())
            return bpy.ops.object.modifier_apply(modifier=m.name)
        except (RuntimeError, ValueError) as err:
            self.report({'WARNING'}, str(err))
            return {'CANCELLED'}


class RETOPOLOGY_OT_mirror_trim(Operator):
    bl_idname = "retopology.mirror_trim"
    bl_label = "Trim Mesh at Mirror Plane"
    bl_description = "Cut the editable mesh at the mirror planes and remove faces on the reflected side"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = _retopo(context)
        return bool(obj and obj.mode == 'RETOPOLOGY' and obj.data.is_editable and modifier(obj))

    def execute(self, context):
        import bmesh
        from retopology_patch_symmetry import from_draft
        from . import retopology_patch as patch
        obj = context.object
        mesh = obj.data
        if mesh.shape_keys:
            self.report({'INFO'}, "Use Mirror Bisect for a mesh with shape keys")
            return {'CANCELLED'}
        draft = patch.read_draft(obj)
        planes = from_draft(obj, draft).planes
        if not planes:
            self.report({'INFO'}, "Enable Mirror Clipping or Bisect on the axis to trim")
            return {'CANCELLED'}
        bm = bmesh.new()
        try:
            patch.refresh_geometry(mesh, draft['lines'])
            bm.from_mesh(mesh)
            bm.verts.ensure_lookup_table()
            bound = {i: bm.verts[i] for line in draft['lines'].values()
                     for i in (*line.get('verts', ()), *line.get('anchors', {}).values())}
            changed = False
            for plane in planes:
                if any(plane.distance(v.co) < -plane.tolerance for v in bm.verts):
                    bmesh.ops.bisect_plane(bm, geom=[*bm.verts, *bm.edges, *bm.faces],
                                           plane_co=plane.origin, plane_no=plane.normal,
                                           dist=plane.epsilon, clear_inner=True)
                    changed = True
                flat = [face for face in bm.faces if all(abs(plane.distance(v.co)) <= plane.tolerance
                                                        for v in face.verts)]
                if flat:
                    bmesh.ops.delete(bm, geom=flat, context='FACES')
                    changed = True
                for v in bm.verts:
                    distance = abs(plane.distance(v.co))
                    if 1e-8 < distance <= plane.tolerance:
                        v.co = plane.project(v.co)
                        changed = True
            if not changed:
                self.report({'INFO'}, "The editable mesh already ends at the mirror plane")
                return {'CANCELLED'}
            if any(not v.is_valid for v in bound.values()):
                raise ValueError("Remove the attached Patch line on the discarded side before trimming")
            bm.verts.index_update()
            for line in draft['lines'].values():
                indices = line.get('verts', [])
                for a, b in zip(indices, indices[1:]):
                    edge = bm.edges.get((bound[a], bound[b]))
                    if edge is None or len(edge.link_faces) > 1:
                        raise ValueError("Trimming would break an attached Patch boundary")
                if indices:
                    line['verts'] = [bound[i].index for i in indices]
                if line.get('anchors'):
                    line['anchors'] = {node: bound[i].index for node, i in line['anchors'].items()}
            bm.normal_update()
            bm.to_mesh(mesh)
            mesh.update()
        except (ValueError, RuntimeError) as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        finally:
            bm.free()
        patch._boundaries.clear()
        patch.refresh_geometry(mesh, draft['lines'])
        patch.persist(context, draft)
        _cache.clear()
        return {'FINISHED'}


def draw_settings(layout, context):
    obj = _retopo(context)
    if obj is None:
        return
    box = layout.box()
    header = box.row(align=True)
    header.label(text="Mirror", icon='MOD_MIRROR')
    m = modifier(obj)
    if not m:
        header.operator("retopology.mirror_add", text="Add Mirror", icon='ADD')
        return
    header.prop(m, "show_viewport", text="")
    col = box.column()
    for prop, label in (("use_axis", "Axis"), ("use_bisect_axis", "Bisect"), ("use_bisect_flip_axis", "Flip")):
        row = col.row(align=True)
        row.label(text=label)
        for i, axis in enumerate("XYZ"):
            cell = row.row(align=True)
            cell.enabled = prop == "use_axis" or (m.use_axis[i] and
                                                  (prop != "use_bisect_flip_axis" or m.use_bisect_axis[i]))
            cell.prop(m, prop, index=i, text=axis, toggle=True)
    col.prop(m, "mirror_object", text="Mirror Object")
    row = col.row(align=True)
    row.prop(m, "use_mirror_merge", text="Merge")
    row.prop(m, "use_clip", text="Clipping")
    distance = col.row()
    distance.enabled = m.use_mirror_merge or m.use_clip
    distance.prop(m, "merge_threshold", text="Merge Distance")
    if any(a and b for a, b in zip(m.use_axis, m.use_bisect_axis)):
        col.prop(m, "bisect_threshold", text="Bisect Distance")
    col.prop(obj, "retopology_mirror_wires")
    if obj.mode == 'RETOPOLOGY':
        col.operator("retopology.mirror_trim", icon='MOD_MIRROR')
    col.operator("retopology.mirror_apply", text="Apply Mirror", icon='CHECKMARK')


def bias_projection(context, owner, projection, wire_bias, *, draft=False):
    """Match the solid cage's depth and keep the wires just above that surface."""
    amount = owner.retopology_overlay_bias
    view = context.region_data
    if hasattr(view, "retopology_depth_bias") and len(owner.data.vertices):
        evaluated = owner.evaluated_get(context.evaluated_depsgraph_get())
        projection[2][3] -= view.retopology_depth_bias(evaluated)
        overlay = wire_bias * amount + (.000003 if draft else 0.)
    else:
        # An empty cage has no bounding box to measure; retain the draft lift.
        overlay = (.00015 if draft or wire_bias > .00001 else .00008) * amount + (.00003 if draft else 0.)
    projection[2] -= projection[3] * overlay


def draw_overlay(context):
    """Show evaluated edges, including native bisect/merge. Editable wires draw above this pass."""
    obj = _retopo(context)
    if not obj or obj.mode != 'RETOPOLOGY' or not obj.retopology_mirror_wires:
        return
    m = modifier(obj)
    if not m or not m.show_viewport or not any(m.use_axis) or not len(obj.data.edges):
        return
    evaluated = obj.evaluated_get(context.evaluated_depsgraph_get())
    mesh = evaluated.data
    key = (obj.session_uid, obj.data.session_uid, mesh.as_pointer())
    if _cache.get("wire_key") != key:
        from _bpy import retopology_buffers
        positions, edges, _tris, _face_ids = retopology_buffers(mesh)
        if not edges:
            return
        sh = gpu.shader.from_builtin('POLYLINE_UNIFORM_COLOR')
        batch = batch_for_shader(sh, 'LINES', {"pos": np.frombuffer(positions, np.float32).reshape(-1, 3)},
                                 indices=np.frombuffer(edges, np.int32).reshape(-1, 2))
        references = {item.mirror_object.session_uid for item in obj.modifiers
                      if item.type == 'MIRROR' and item.show_viewport and item.mirror_object}
        _cache.update(wire_key=key, wire_references=references, shader=sh, batch=batch)
    sh = _cache["shader"]
    depth, mask = gpu.state.depth_test_get(), gpu.state.depth_mask_get()
    try:
        gpu.state.depth_test_set('LESS_EQUAL')
        gpu.state.depth_mask_set(False)
        with gpu.matrix.push_pop(), gpu.matrix.push_pop_projection():
            gpu.matrix.multiply_matrix(evaluated.matrix_world)
            projection = gpu.matrix.get_projection_matrix()
            bias_projection(context, obj, projection, .000008)
            gpu.matrix.load_projection_matrix(projection)
            sh.bind()
            sh.uniform_float("viewportSize", gpu.state.viewport_get()[2:])
            sh.uniform_float("lineWidth", 1.4)
            sh.uniform_float("color", (.22, .61, .78, 1))
            _cache["batch"].draw(sh)
    finally:
        gpu.state.depth_mask_set(mask)
        gpu.state.depth_test_set(depth)


def base_face_at(obj, origin, direction):
    """Ray cast against editable topology when a modifier adds or reindexes faces."""
    mesh = obj.data
    if not len(mesh.polygons):
        return False, None, None, -1
    if _cache.get("pick_key") != mesh.session_uid:
        tree = BVHTree.FromPolygons([v.co.copy() for v in mesh.vertices], [p.vertices[:] for p in mesh.polygons])
        _cache.update(pick_key=mesh.session_uid, tree=tree)
    co, normal, index, _ = _cache["tree"].ray_cast(origin, direction)
    return co is not None, co, normal, -1 if index is None else index


@persistent
def invalidate(scene, depsgraph):
    if not _cache:
        return
    for update in depsgraph.updates:
        if not (update.is_updated_geometry or update.is_updated_transform):
            continue
        ident = update.id.original
        if (isinstance(ident, bpy.types.Object) and (ident.session_uid in _cache.get("wire_references", ()) or
                                                   (ident.type == 'MESH' and ident.get("_is_retopo_mesh")))):
            _cache.clear()
            return
        if isinstance(ident, bpy.types.Mesh) and (ident.session_uid == _cache.get("pick_key") or
                (_cache.get("wire_key") and ident.session_uid == _cache["wire_key"][1])):
            _cache.clear()
            return


@persistent
def reset(*args):
    _cache.clear()


classes = (RETOPOLOGY_OT_mirror_add, RETOPOLOGY_OT_mirror_trim, RETOPOLOGY_OT_mirror_apply)


def register_props():
    bpy.types.Object.retopology_mirror_wires = BoolProperty(name="Show Mirrored Edges", default=True)
    bpy.app.handlers.depsgraph_update_post.append(invalidate)
    for handlers in (bpy.app.handlers.undo_post, bpy.app.handlers.redo_post, bpy.app.handlers.load_post):
        handlers.append(reset)


def unregister_props():
    bpy.app.handlers.depsgraph_update_post.remove(invalidate)
    for handlers in (bpy.app.handlers.undo_post, bpy.app.handlers.redo_post, bpy.app.handlers.load_post):
        handlers.remove(reset)
    del bpy.types.Object.retopology_mirror_wires
    reset()
