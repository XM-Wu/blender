# SPDX-License-Identifier: GPL-2.0-or-later
"""Mesh Cleanup for the active Retopo Mesh."""

from math import cos, radians

import bmesh
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty
from bpy.types import Operator
import retopology_geometry as topology


def merge_vertices(bm, verts, linear, distance):
    # Find doubles in world units, including when the object has non-uniform scale.
    # Restore the exact original local coordinates before welding attributes.
    local = [v.co.copy() for v in verts]
    try:
        for v, co in zip(verts, local):
            v.co = linear @ co
        targets = bmesh.ops.find_doubles(bm, verts=verts, dist=distance)["targetmap"]
    finally:
        for v, co in zip(verts, local):
            v.co = co
    if targets:
        bmesh.ops.weld_verts(bm, targetmap=targets)


def triangulate_face(face, options, cos_limit):
    if len(face.verts) <= 3:
        return False
    if options.triangulate_ngons and len(face.verts) > 4:
        return True
    for loop in face.loops:
        co = loop.vert.co
        corner = (loop.link_loop_next.vert.co - co).cross(loop.link_loop_prev.vert.co - co)
        if corner.length_squared == 0:
            continue
        alignment = corner.normalized().dot(face.normal)
        if options.triangulate_concave and alignment < -1e-6:
            return True
        if options.triangulate_nonplanar and abs(alignment) < cos_limit - 1e-6:
            return True
    return False


def clean(bm, options, matrix, surface):
    verts = [v for v in bm.verts if not v.hide and (options.scope == 'ALL' or v.select)]
    eligible = set(verts)
    if not verts:
        raise ValueError("No visible vertices in the cleanup scope")

    def included(face):
        return not face.hide and all(v in eligible for v in face.verts)

    if options.snap:
        if surface is None or not surface.targets:
            raise ValueError("Choose a visible target mesh for surface snapping")
        if options.normal_offset:
            bm.normal_update()
            linear = matrix.to_3x3()
            inverse = linear.inverted()
            normal_matrix = inverse.transposed()
        for v in verts:
            co = v.co
            if options.normal_offset:
                co = co + inverse @ ((normal_matrix @ v.normal).normalized() * options.normal_offset)
            v.co = surface.project(co)
    if options.merge:
        merge_vertices(bm, verts, matrix.to_3x3(), options.merge_distance)

    if options.delete_interior:
        faces = [f for f in bm.faces if included(f) and all(len(e.link_faces) > 2 for e in f.edges)]
        if faces:
            bmesh.ops.delete(bm, geom=faces, context='FACES_ONLY')
    if options.fill_holes:
        edges = [e for e in bm.edges if e.is_boundary and not e.hide and all(v in eligible for v in e.verts)]
        if edges:
            bmesh.ops.holes_fill(bm, edges=edges, sides=options.hole_sides)
    if options.delete_ngons:
        faces = [f for f in bm.faces if included(f) and len(f.verts) > 4]
        if faces:
            bmesh.ops.delete(bm, geom=faces, context='FACES_ONLY')
    if options.delete_loose_edges:
        for e in [e for e in bm.edges if e.is_wire and not e.hide and all(v in eligible for v in e.verts)]:
            bm.edges.remove(e)
    if options.delete_loose_verts:
        for v in [v for v in bm.verts if v in eligible and not v.link_edges]:
            bm.verts.remove(v)

    if options.triangulate_concave or options.triangulate_nonplanar or options.triangulate_ngons:
        bm.normal_update()
        limit = cos(options.nonplanar_angle)
        faces = [f for f in bm.faces if included(f) and triangulate_face(f, options, limit)]
        if faces:
            bmesh.ops.triangulate(bm, faces=faces, quad_method='BEAUTY', ngon_method='BEAUTY')
    if options.recalc_normals or options.flip_normals:
        faces = [f for f in bm.faces if included(f)]
        if faces and options.recalc_normals:
            bmesh.ops.recalc_face_normals(bm, faces=faces)
        if faces and options.flip_normals:
            bmesh.ops.reverse_faces(bm, faces=faces, flip_multires=True)


class RETOPOLOGY_OT_cleanup(Operator):
    bl_idname = "retopology.cleanup"
    bl_label = "Mesh Cleanup"
    bl_description = "Clean all or selected Retopo Mesh vertices and snap them to the target surfaces"
    bl_options = {'REGISTER', 'UNDO', 'PRESET'}

    scope: EnumProperty(name="Scope", items=(
        ('ALL', "All Vertices", "Process visible vertices on the active Retopo Mesh"),
        ('SELECTED', "Selected Vertices", "Process selected visible vertices and fully selected faces"),
    ))
    snap: BoolProperty(name="Snap to Targets", default=True)
    normal_offset: FloatProperty(name="Pre-Snap Normal Offset", subtype='DISTANCE',
                                 description="Offset along vertex normals in world units before finding the nearest target")
    merge: BoolProperty(name="Merge by Distance", default=True)
    merge_distance: FloatProperty(name="Merge Distance", default=0.0001, min=0, precision=6, subtype='DISTANCE')
    recalc_normals: BoolProperty(name="Recalculate Normals", default=True)
    flip_normals: BoolProperty(name="Flip Normals")
    fill_holes: BoolProperty(name="Fill Holes")
    hole_sides: IntProperty(name="Maximum Sides", default=4, min=0,
                            description="Maximum number of boundary edges to fill, or zero for unlimited")
    delete_loose_verts: BoolProperty(name="Isolated Vertices")
    delete_loose_edges: BoolProperty(name="Faceless Edges")
    delete_interior: BoolProperty(name="Interior Faces", description="Delete faces whose edges all have more than two incident faces")
    delete_ngons: BoolProperty(name="N-gons", description="Delete faces with more than four corners")
    triangulate_concave: BoolProperty(name="Concave Faces")
    triangulate_nonplanar: BoolProperty(name="Non-Planar Faces")
    nonplanar_angle: FloatProperty(name="Angle Threshold", subtype='ANGLE', default=radians(5),
                                  min=0.0, max=radians(90), description="Maximum deviation of a corner normal from the face plane")
    triangulate_ngons: BoolProperty(name="N-gons", description="Triangulate faces with more than four corners")

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.mode == 'RETOPOLOGY' and obj.data.is_editable and len(obj.data.vertices))

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self, width=400)

    def draw(self, context):
        col = self.layout.column()
        col.prop(self, "scope", expand=True)
        for toggle, value in (("snap","normal_offset"), ("merge","merge_distance"), ("fill_holes","hole_sides")):
            row = col.row(align=True)
            row.prop(self, toggle)
            settings = row.row()
            settings.enabled = getattr(self, toggle)
            settings.prop(self, value)
        row = col.row()
        row.prop(self, "recalc_normals")
        row.prop(self, "flip_normals")
        col.separator()
        col.label(text="Delete")
        grid = col.grid_flow(columns=2, align=True)
        for prop in ("delete_loose_verts", "delete_loose_edges", "delete_interior", "delete_ngons"):
            grid.prop(self, prop)
        col.separator()
        col.label(text="Triangulate")
        row = col.row()
        row.prop(self, "triangulate_concave")
        row.prop(self, "triangulate_ngons")
        row = col.row()
        row.prop(self, "triangulate_nonplanar")
        settings = row.row()
        settings.enabled = self.triangulate_nonplanar
        settings.prop(self, "nonplanar_angle")

    def execute(self, context):
        from . import retopology
        obj = context.active_object
        if not any((self.snap, self.merge, self.flip_normals, self.recalc_normals, self.fill_holes,
                    self.delete_loose_edges, self.delete_loose_verts, self.delete_interior, self.delete_ngons,
                    self.triangulate_concave, self.triangulate_nonplanar, self.triangulate_ngons)):
            self.report({'INFO'}, "Choose at least one cleanup operation")
            return {'CANCELLED'}
        surface = retopology.Surface(context) if self.snap else None
        bm = topology.from_mesh(obj.data)
        try:
            clean(bm, self, obj.matrix_world, surface)
            # Cleanup does not change selection mode. Keep the existing per-domain
            # flags instead of promoting every fully selected boundary to a selected face.
            bm.normal_update()
            bm.to_mesh(obj.data)
            obj.data.update()
        except (RuntimeError, ValueError) as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        finally:
            bm.free()
        retopology.clear_knife_anchor(context.workspace)
        retopology.reset_cache()
        return {'FINISHED'}
