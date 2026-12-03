# SPDX-License-Identifier: GPL-2.0-or-later
"""Modal bevel of the retopology cage. Preview only a detached native BMesh."""
import blf
import bpy
import bmesh
from bpy.props import BoolProperty, FloatProperty, IntProperty, EnumProperty
from bpy.types import Operator
from bpy_extras.view3d_utils import region_2d_to_location_3d
from mathutils import Vector
import retopology_geometry as topology
from . import retopology_patch as patch


def bevel_mesh(bm, width, segments, profile, clamp_overlap, affect, offset_type="OFFSET"):
    if affect == 'EDGES':
        edges = [e for e in bm.edges if e.select and not e.hide]
        geom = [*{v for e in edges for v in e.verts}, *edges]
    else:
        geom = [v for v in bm.verts if v.select and not v.hide]
    if not geom:
        raise ValueError("Select mesh elements to bevel")
    result = bmesh.ops.bevel(bm, geom=geom, offset=width, offset_type=offset_type, segments=segments,
                             profile=profile, affect=affect, clamp_overlap=clamp_overlap,
                             loop_slide=True, material=-1)
    if not result['faces'] and not result['verts']:
        raise ValueError("No bevelable geometry in the selection")
    topology.select(bm, [])
    for f in result['faces']:
        f.select_set(True)
    bm.normal_update()


class RETOPOLOGY_OT_bevel(Operator):
    bl_idname = "retopology.bevel"
    bl_label = "Retopology Bevel"
    bl_description = "Bevel the selection with a live retopology preview"
    bl_options = {'REGISTER', 'UNDO', 'BLOCKING'}

    offset_type: EnumProperty(name="Width Type", items=(
        ('PERCENT', "Percent", "Width as a percentage of adjacent edge length"),
        ('OFFSET', "Offset", "Distance from the original edge")), default='PERCENT', options={'SKIP_SAVE'})
    offset_pct: FloatProperty(name="Width Percent", min=0., max=100., default=10., subtype='PERCENTAGE')
    offset: FloatProperty(name="Width", min=0., default=.05, subtype='DISTANCE', precision=4)
    segments: IntProperty(name="Segments", min=1, max=1000, default=1)
    profile: FloatProperty(name="Profile", min=0., max=1., default=.5)
    clamp_overlap: BoolProperty(name="Clamp Overlap", default=False)
    affect: EnumProperty(name="Affect", items=(('EDGES', "Edges", ""), ('VERTICES', "Vertices", "")),
                         default='EDGES')

    @classmethod
    def poll(cls, context):
        ob = context.active_object
        return bool(ob and ob.mode == 'RETOPOLOGY' and ob.data.is_editable)

    @property
    def amount(self):
        return self.offset_pct if self.offset_type == 'PERCENT' else self.offset

    def set_amount(self, value):
        if self.offset_type == 'PERCENT':
            self.offset_pct = value
        else:
            self.offset = value

    def draw(self, context):
        col = self.layout.column()
        col.prop(self, "offset_type")
        col.prop(self, "offset_pct" if self.offset_type == 'PERCENT' else "offset")
        for prop in ("segments", "profile", "clamp_overlap", "affect"):
            col.prop(self, prop)

    def build(self, owner, base):
        bm = base.copy()
        try:
            bindings = patch.bevel_bindings(owner, bm)
            bevel_mesh(bm, self.amount, self.segments, self.profile, self.clamp_overlap, self.affect, self.offset_type)
            return bm, bindings
        except Exception:
            bm.free()
            raise

    def commit(self, owner, bm, bindings):
        from . import retopology as rt
        pending = patch.remapped_bevel_drafts(owner.data, bm, bindings)
        bm.to_mesh(owner.data)
        owner.data.update()
        for obj, raw in pending:
            obj.retopo_patch_draft = raw
        patch._cache.clear()
        patch._boundaries.clear()
        rt._CACHE.clear()

    def execute(self, context):
        if (self.properties.is_property_set("offset") and not self.properties.is_property_set("offset_type")
                and not self.properties.is_property_set("offset_pct")):
            self.offset_type = 'OFFSET'  # Preserve explicit distance calls from older scripts.
        if self.amount <= 0:
            return {'CANCELLED'}
        owner = context.object
        base = topology.from_mesh(owner.data)
        try:
            bm, bindings = self.build(owner, base)
            try:
                self.commit(owner, bm, bindings)
            finally:
                bm.free()
        except (RuntimeError, ValueError) as err:
            self.report({'INFO'}, str(err))
            return {'CANCELLED'}
        finally:
            base.free()
        return {'FINISHED'}

    def invoke(self, context, event):
        from . import retopology as rt
        if rt._PREVIEW or not context.region_data:
            return {'CANCELLED'}
        self.owner = context.object
        self.mesh = self.owner.data
        self.base = topology.from_mesh(self.mesh)
        verts = [v for v in self.base.verts if v.select and not v.hide]
        edges = [e for e in self.base.edges if e.select and not e.hide]
        if not self.properties.is_property_set('affect'):
            self.affect = 'EDGES' if edges else 'VERTICES'
        if not verts or (self.affect == 'EDGES' and not edges):
            self.base.free()
            self.report({'INFO'}, "Select mesh elements to bevel")
            return {'CANCELLED'}
        self.xy = Vector((event.mouse_region_x, event.mouse_region_y))
        self.start = self.xy.copy()
        matrix = self.owner.matrix_world
        center = matrix @ (sum((v.co for v in verts), Vector()) / len(verts))
        def unproject(p): return region_2d_to_location_3d(context.region, context.region_data, p, center)
        self.units = (unproject(self.xy + Vector((1, 0))) - unproject(self.xy)
                      ).length / max(1e-12, max(matrix.to_scale()))
        if self.offset_type == 'PERCENT':
            self.units = 100. / (96 * context.preferences.system.ui_scale)
        self.set_amount(0.)
        self.last_distance = 0.
        self.typed = ''
        self.result = None
        self.viewport_mesh = None
        self.sizes = (len(self.mesh.vertices), len(self.mesh.edges), len(self.mesh.polygons))
        self.preview = dict(object=self.owner, region=context.region.as_pointer(), tool='Bevel',
                            gesture='BEVEL', path=[self.xy], result=None, faces=set(), valid=True,
                            width=0., segments=self.segments, percent=self.offset_type == 'PERCENT')
        rt._PREVIEW = self.preview
        self.workspace = context.workspace
        self.workspace.status_text_set(bpy.app.translations.pgettext_iface(
            "Drag or type width    Wheel: Segments    LMB / Enter: Confirm    Esc: Cancel"))
        context.window_manager.modal_handler_add(self)
        context.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def refresh(self):
        from . import retopology as rt
        if self.result is not None:
            self.result.free()
            self.result = None
        self.preview.update(result=None, faces=set(), width=self.amount, segments=self.segments)
        if self.amount > 0:
            self.result, self.bindings = self.build(self.owner, self.base)
            self.result.faces.index_update()
            self.preview['faces'] = {f.index for f in self.result.faces if f.select}
            self.preview['result'] = topology.unpack(self.result)
            # Concave faces left beside the bevel need the same tessellation as the solid.
            self.preview['triangles'] = [(tuple(loop.vert.index for loop in tri), tri[0].face.index)
                                         for tri in self.result.calc_loop_triangles()]
            self.viewport_mesh = bmesh._retopology_preview(self.owner, self.result)
        else:
            self.viewport_mesh = None
            bmesh._retopology_preview(self.owner, None)
        rt._CACHE.clear()

    def cancel(self, context):
        from . import retopology as rt
        if rt._PREVIEW is self.preview:
            rt._PREVIEW = None
        if self.result is not None:
            self.result.free()
            self.result = None
        if self.viewport_mesh is not None:
            self.viewport_mesh = None
            if self.owner:
                bmesh._retopology_preview(self.owner, None)
        self.base.free()
        self.workspace.status_text_set(None)
        rt._CACHE.clear()
        if context.area:
            context.area.tag_redraw()

    def modal(self, context, event):
        from . import retopology as rt
        if (event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or context.object != self.owner
                or self.owner.mode != 'RETOPOLOGY' or self.owner.data != self.mesh
                or rt._PREVIEW is not self.preview or not self.preview['valid']
                or self.sizes != (len(self.mesh.vertices), len(self.mesh.edges), len(self.mesh.polygons))):
            self.cancel(context)
            return {'CANCELLED'}
        try:
            if event.value == 'PRESS' and event.type in {'LEFTMOUSE', 'RET', 'NUMPAD_ENTER'}:
                if self.result is None:
                    self.cancel(context)
                    return {'CANCELLED'}
                self.commit(self.owner, self.result, self.bindings)
                self.cancel(context)
                return {'FINISHED'}
            if event.type == 'MOUSEMOVE':
                self.xy = Vector((event.mouse_region_x, event.mouse_region_y))
                distance = (self.xy - self.start).length
                if not self.typed:
                    self.set_amount(max(0., self.amount + (distance-self.last_distance)
                                        * self.units * (.1 if event.shift else 1.)))
                self.last_distance = distance
                self.preview['path'] = [self.xy]
            elif event.value == 'PRESS' and event.type in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE'}:
                self.segments = min(1000, max(1, self.segments + (1 if event.type == 'WHEELUPMOUSE' else -1)))
            elif event.value == 'PRESS' and (event.type == 'BACK_SPACE' or event.ascii in tuple('0123456789.')):
                if event.type == 'BACK_SPACE':
                    self.typed = self.typed[:-1]
                elif event.ascii != '.' or '.' not in self.typed:
                    self.typed += event.ascii
                self.set_amount(float(self.typed) if self.typed not in {'', '.'} else 0.)
            else:
                return {'RUNNING_MODAL'}
            if (self.amount, self.segments) != (self.preview['width'], self.preview['segments']):
                self.refresh()
            context.area.tag_redraw()
        except (RuntimeError, ValueError) as err:
            self.report({'INFO'}, str(err))
            self.cancel(context)
            return {'CANCELLED'}
        return {'RUNNING_MODAL'}


def draw_feedback(context, preview):
    from bpy.app.translations import pgettext_iface as tr
    p = preview['path'][-1]
    units = context.scene.unit_settings
    width = (bpy.utils.units.to_string(units.system, 'LENGTH', preview['width'] * units.scale_length)
             if units.system != 'NONE' else f"{preview['width']:.4g}")
    if preview['percent']:
        width = f"{preview['width']:.2f}%"
    scale = context.preferences.system.ui_scale
    blf.size(0, 13 * scale)
    label = f"{tr('Width')}  {width}    {tr('Segments')}  {preview['segments']}"
    w, h = blf.dimensions(0, label)
    margin = 6 * scale
    x = max(margin, min(p.x + 14 * scale, context.region.width - w - margin))
    y = max(margin, min(p.y + 14 * scale, context.region.height - h - margin))
    blf.position(0, x, y, 0)
    blf.color(0, 1, .85, .25, 1)
    blf.draw(0, label)
