# SPDX-License-Identifier: GPL-2.0-or-later
"""XBone collision overlays and the temporary viewport capsule editor."""

import math

import bpy
import numpy as np
from bpy.props import FloatProperty
from mathutils import Vector

import _xbone_collision as geometry
from _xblender_live import redraw_preview_controls

_editor = None
_handler = None
_wire_gpu = None
_INSTANCE_COUNT = 128


def _wire_template():
    # xyz is the unit cap surface; w selects the first or second cap center.
    vertices, edges = [], []

    def strip(points):
        first = len(vertices)
        vertices.extend(points)
        edges.extend((i - 1, i) for i in range(first + 1, len(vertices)))

    for end in (0, 1):
        strip([(math.cos(t), math.sin(t), 0., end) for t in np.linspace(0, math.tau, 25)])
    for t in (0., math.pi / 2, math.pi, 3 * math.pi / 2):
        x, y = math.cos(t), math.sin(t)
        strip([(x * math.cos(a), y * math.cos(a), math.sin(a), end)
               for end, angles in ((0, np.linspace(-math.pi / 2, 0., 9)), (1, np.linspace(0., math.pi / 2, 9)))
               for a in angles])
    return np.array(vertices), np.array(edges, dtype=np.int32)


_vertices, _edges = _wire_template()


def wire_vertices(shapes):
    """Build all wire capsules in one array for a single viewport draw."""
    start = np.array([tuple(s[0]) for s in shapes])
    segment = np.array([tuple(s[1]) for s in shapes]) - start
    radius = np.array([s[2] for s in shapes])[:, None]
    length = np.linalg.norm(segment, axis=1)
    z = segment / np.maximum(length, 1e-12)[:, None]
    z[length < 1e-12] = (0, 0, 1)
    ref = np.zeros_like(z)
    ref[np.arange(len(z)), np.argmin(np.abs(z), axis=1)] = 1
    x = np.cross(ref, z)
    x /= np.linalg.norm(x, axis=1)[:, None]
    basis = np.stack((radius * x, radius * np.cross(z, x), radius * z, segment), axis=1)
    return np.asarray(_vertices @ basis + start[:, None, :], dtype=np.float32)


def bone_shapes(rig, evaluated, session=None):
    import xbone_dynamics as dynamics
    bones = rig.data.edit_bones if rig.mode == 'EDIT' else evaluated.pose.bones
    world = evaluated.matrix_world
    children = {}
    if not session:
        for bone in bones:
            if bone.parent:
                children.setdefault(bone.parent.name, []).append(bone.name)
    shapes = []
    for i, cfg in enumerate(rig.xbone_dynamics.chains):
        try:
            state = session.chains[i] if session else dynamics.chain_state(rig, cfg, bones, children)
        except ValueError:
            continue  # Incomplete root/tip settings on another chain.
        values = state.segment_values(cfg, rig)
        points = [world @ bones[name].head for name in state.names]
        shapes.extend((points[parent], points[j], values[j][4])
                      for j, parent in enumerate(state.parents[1:], 1) if values[j][4] > 0)
    return shapes


def _draw_wires(shapes, color):
    """Reuse one line mesh; each instance uploads only its cap centers and radius."""
    global _wire_gpu
    import gpu
    from gpu_extras.batch import batch_for_shader
    if _wire_gpu is None:
        info = gpu.types.GPUShaderCreateInfo()
        info.vertex_in(0, 'VEC4', "cap")
        info.typedef_source("struct XBoneCapsules { vec4 ends[%d]; };" % (2 * _INSTANCE_COUNT))
        info.uniform_buf(0, "XBoneCapsules", "capsules")
        info.push_constant('MAT4', "mvp")
        info.push_constant('VEC4', "color")
        info.fragment_out(0, 'VEC4', "fragColor")
        info.vertex_source("""
            void main() {
              vec4 a = capsules.ends[2 * gl_InstanceID];
              vec3 segment = capsules.ends[2 * gl_InstanceID + 1].xyz - a.xyz;
              float len = length(segment);
              vec3 z = len > 1e-12 ? segment / len : vec3(0, 0, 1);
              vec3 az = abs(z);
              vec3 ref = az.x <= az.y && az.x <= az.z ? vec3(1, 0, 0) :
                         az.y <= az.z ? vec3(0, 1, 0) : vec3(0, 0, 1);
              vec3 x = normalize(cross(ref, z));
              vec3 offset = x * cap.x + cross(z, x) * cap.y + z * cap.z;
              gl_Position = mvp * vec4(a.xyz + segment * cap.w + a.w * offset, 1);
            }""")
        info.fragment_source("void main() { fragColor = color; }")
        shader = gpu.shader.create_from_info(info)
        batch = batch_for_shader(shader, 'LINES', {"cap": _vertices.astype(np.float32)}, indices=_edges)
        data = np.zeros((_INSTANCE_COUNT, 8), dtype=np.float32)
        _wire_gpu = shader, batch, gpu.types.GPUUniformBuf(data), data
    shader, batch, buffer, data = _wire_gpu
    shader.bind()
    shader.uniform_float("mvp", gpu.matrix.get_projection_matrix() @ gpu.matrix.get_model_view_matrix())
    shader.uniform_float("color", color)
    for start in range(0, len(shapes), _INSTANCE_COUNT):
        group = shapes[start:start + _INSTANCE_COUNT]
        data[:len(group)] = [(*a, r, *b, 0.) for a, b, r in group]
        buffer.update(data)
        shader.uniform_block("capsules", buffer)
        batch.draw_instanced(shader, instance_count=len(group))


def lateral_lines(rig, evaluated, live):
    import xbone_dynamics as dynamics
    import _xbone_lateral as lateral
    cfg = rig.xbone_dynamics
    if live:
        return [line for key, links in live.lateral_networks if cfg.groups[key].show_lateral
                for line in links.lines([live.chains[i].positions for i in links.members])]
    bones = rig.data.edit_bones if rig.mode == 'EDIT' else evaluated.pose.bones
    children = {}
    for b in bones:
        if b.parent:
            children.setdefault(b.parent.name, []).append(b.name)
    try:
        states = [dynamics.chain_state(rig, c, bones, children) for c in cfg.chains]
        moving, depths, parents = lateral.dependencies(states, bones)
        if rig.mode != 'EDIT':
            depths, _ = dynamics.position_follow.simulation_depths(states, bones, moving, parents, depths)
    except ValueError:
        return []
    rest = rig.data.edit_bones if rig.mode == 'EDIT' else rig.data.bones
    nets = lateral.networks(cfg, states, depths, rest)
    world = evaluated.matrix_world
    return [line for key, links in nets if cfg.groups[key].show_lateral
            for line in links.lines([[world @ bones[n].head for n in states[i].names] for i in links.members])]


def draw_overlay():
    import xbone_dynamics as dynamics
    import gpu
    context = bpy.context
    if not context.space_data.overlay.show_overlays:
        return
    session = dynamics._session
    links, attached, active, horizontal = [], [], [], []
    for rig in context.visible_objects:
        if not dynamics.is_xbone(rig) or not rig.xbone_dynamics.enabled:
            continue
        cfg = rig.xbone_dynamics
        show_horizontal = any(g.lateral_mode != 'NONE' and g.show_lateral for g in cfg.groups)
        if not (cfg.show_bone_colliders or cfg.show_colliders or show_horizontal) or not rig.visible_get(viewport=context.space_data):
            continue
        evaluated = rig.evaluated_get(context.evaluated_depsgraph_get())
        live = session if session and session.rig == rig and session.layer == context.view_layer else None
        if show_horizontal:
            horizontal.extend(lateral_lines(rig, evaluated, live))
        if cfg.show_bone_colliders:
            links.extend(live.overlay_links if live and hasattr(live, "overlay_links") else bone_shapes(rig, evaluated))
        if cfg.show_colliders:
            for i, col in enumerate(cfg.colliders):
                if _editor and _editor.rig == rig and _editor.collider == col:
                    continue  # The scene helper draws the working copy.
                shape = geometry.capsule(rig if rig.mode == 'EDIT' else evaluated, col)
                if shape:
                    (active if rig == context.object and i == cfg.collider_index else attached).append(shape)
    if not (links or attached or active or horizontal):
        return
    batches = ((links, (.16, .72, .95, .32)), (attached, (.95, .55, .12, .70)), (active, (1., .8, .17, .95)))
    blend, depth = gpu.state.blend_get(), gpu.state.depth_test_get()
    try:
        gpu.state.blend_set('ALPHA')
        gpu.state.depth_test_set('NONE')
        for shapes, color in batches:
            if shapes:
                _draw_wires(shapes, color)
        if horizontal:
            from gpu_extras.batch import batch_for_shader
            shader = gpu.shader.from_builtin('UNIFORM_COLOR')
            batch = batch_for_shader(shader, 'LINES', {"pos": np.asarray(horizontal, dtype=np.float32).reshape(-1, 3)})
            shader.bind()
            shader.uniform_float("color", (.35, 1., .35, .85))
            batch.draw(shader)
    finally:
        gpu.state.depth_test_set(depth)
        gpu.state.blend_set(blend)


class CapsuleEdit:
    def __init__(self, context, rig, col):
        self.rig, self.collider = rig, col
        self.window, self.workspace = context.window, context.workspace
        self.a, self.b, self.radius = geometry.capsule(rig, col)
        self.original_height = (self.b - self.a).length
        self.axis = ((self.b - self.a).normalized() if self.original_height > 1e-8
                     else geometry.attachment(rig, col)[1])
        self.mesh = bpy.data.meshes.new(".XBone Capsule Edit")
        self.obj = bpy.data.objects.new(".XBone Capsule Edit", self.mesh)
        self.obj.hide_render = self.obj.hide_select = self.obj.show_in_front = True
        self.obj.display_type = 'WIRE'
        self.obj.color = (1., .75, .08, 1.)
        context.scene.collection.objects.link(self.obj)
        verts = wire_vertices([(self.a, self.b, self.radius)])[0]
        self.mesh.from_pydata(verts.tolist(), _edges.tolist(), [])
        self.mesh.update()
        self.spaces = []
        for area in context.screen.areas:
            if area.type == 'VIEW_3D':
                space = area.spaces.active
                self.spaces.append((space, space.show_gizmo))
                space.show_gizmo = True
                if space.local_view:
                    self.obj.local_view_set(space, True)

    def refresh(self):
        delta = self.b - self.a
        if delta.length > 1e-8:
            self.axis = delta.normalized()
        verts = wire_vertices([(self.a, self.b, self.radius)])[0]
        self.mesh.vertices.foreach_set('co', verts.ravel())
        self.mesh.update()
        redraw_preview_controls()

    def set_height(self, value):
        self.b = self.a + self.axis * max(0., value)
        self.refresh()

    def set_radius(self, value):
        self.radius = max(.0001, value)
        self.refresh()


def editing():
    return _editor


def finish_editor():
    global _editor
    ed, _editor = _editor, None
    if ed is None:
        return
    for space, visible in ed.spaces:
        try:
            space.show_gizmo = visible
        except ReferenceError:
            pass
    try:
        ed.workspace.status_text_set(None)
    except ReferenceError:
        pass
    try:
        bpy.data.objects.remove(ed.obj, do_unlink=True)
    except ReferenceError:
        pass
    try:
        if not ed.mesh.users:
            bpy.data.meshes.remove(ed.mesh)
    except ReferenceError:
        pass
    redraw_preview_controls()


class XBD_CapsuleDraft(bpy.types.PropertyGroup):
    height: FloatProperty(name="Cylinder Height", subtype='DISTANCE', min=0.,
                          get=lambda self: (_editor.b - _editor.a).length if _editor else 0.,
                          set=lambda self, v: _editor.set_height(v) if _editor else None)
    radius: FloatProperty(name="Radius", subtype='DISTANCE', min=.0001,
                          get=lambda self: _editor.radius if _editor else .0001,
                          set=lambda self, v: _editor.set_radius(v) if _editor else None)


class XBD_OT_adjust_capsule(bpy.types.Operator):
    bl_idname = "xbone.dynamics_adjust_capsule"
    bl_label = "Adjust Capsule"
    bl_options = {'UNDO', 'INTERNAL'}

    @classmethod
    def poll(cls, context):
        import xbone_dynamics as dynamics
        rig = context.object
        if _editor or dynamics._session or not dynamics.is_xbone(rig) or not rig.is_editable:
            return False
        cfg = rig.xbone_dynamics
        if not cfg.enabled or cfg.collider_index >= len(cfg.colliders):
            return False
        col = cfg.colliders[cfg.collider_index]
        return col.shape == 'CAPSULE' and geometry.attachment(rig, col) is not None

    def invoke(self, context, event):
        global _editor
        if not any(a.type == 'VIEW_3D' for a in context.screen.areas):
            self.report({'WARNING'}, "Open a 3D Viewport to adjust the capsule")
            return {'CANCELLED'}
        rig = context.object
        cfg = rig.xbone_dynamics
        self.session = _editor = CapsuleEdit(context, rig, cfg.colliders[cfg.collider_index])
        context.workspace.status_text_set(bpy.app.translations.pgettext_iface(
            "Capsule: center moves, end aims and changes height, side sets radius | RMB: Confirm | Esc: Cancel"))
        context.window_manager.gizmo_group_type_ensure(XBD_GGT_capsule.bl_idname)
        context.window_manager.modal_handler_add(self)
        redraw_preview_controls()
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if _editor is not self.session:
            return {'CANCELLED'}
        try:
            valid = (context.workspace == _editor.workspace and _editor.obj.name in context.scene.objects
                     and _editor.rig == context.object and geometry.attachment(_editor.rig, _editor.collider))
        except ReferenceError:
            valid = False
        if not valid:
            finish_editor()
            return {'CANCELLED'}
        if event.value == 'PRESS' and event.type in {'RIGHTMOUSE', 'RET', 'NUMPAD_ENTER', 'ESC'}:
            confirm = event.type != 'ESC'
            if confirm:
                ed = _editor
                geometry.store_capsule(ed.rig, ed.collider, ed.a, ed.b, ed.radius, ed.original_height)
            finish_editor()
            return {'FINISHED'} if confirm else {'CANCELLED'}
        return {'PASS_THROUGH'}

    def cancel(self, context):
        if _editor is self.session:
            finish_editor()


class XBD_GGT_capsule(bpy.types.GizmoGroup):
    bl_idname = "VIEW3D_GGT_xbone_capsule"
    bl_label = "Adjust Capsule"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'WINDOW'
    bl_options = {'3D'}

    @classmethod
    def poll(cls, context):
        if _editor is None:
            context.window_manager.gizmo_group_type_unlink_delayed(cls.bl_idname)
            return False
        return context.window == _editor.window

    def setup(self, context):
        self.radial = Vector((1, 0, 0))
        for kind, color in (('center', (1., .74, .16)), ('end', (.22, .82, 1.)), ('radius', (.35, 1., .4))):
            gz = self.gizmos.new("GIZMO_GT_move_3d")
            gz.draw_style = 'RING_2D'
            gz.draw_options = {'FILL_SELECT'}
            gz.scale_basis = .12
            gz.use_draw_modal = True
            gz.color, gz.color_highlight = color, (1., 1., 1.)
            gz.alpha, gz.alpha_highlight = .85, 1.
            gz.target_set_handler("offset", get=lambda k=kind: self.position(k),
                                  set=lambda value, k=kind: self.move(k, Vector(value)))

    def position(self, kind):
        if not _editor:
            return (0., 0., 0.)
        center = (_editor.a + _editor.b) * .5
        if kind == 'end':
            return _editor.b
        return center if kind == 'center' else center + self.radial * _editor.radius

    def move(self, kind, point):
        ed = _editor
        if not ed:
            return
        center = (ed.a + ed.b) * .5
        if kind == 'center':
            delta = point - center
            ed.a += delta
            ed.b += delta
        elif kind == 'end':
            ed.b = point
        else:
            ed.radius = max(.0001, (point - center).dot(self.radial))
        ed.refresh()

    def draw_prepare(self, context):
        if _editor is None:
            return
        view = context.region_data.view_rotation
        normal = view @ Vector((0, 0, 1))
        radial = normal.cross(_editor.axis)
        self.radial = radial.normalized() if radial.length > 1e-4 else view @ Vector((1, 0, 0))
        for gz in self.gizmos:
            gz.matrix_basis = view.to_matrix().to_4x4()


classes = (XBD_CapsuleDraft, XBD_OT_adjust_capsule, XBD_GGT_capsule)


def register():
    global _handler
    bpy.types.WindowManager.xbone_capsule_draft = bpy.props.PointerProperty(type=XBD_CapsuleDraft)
    if not bpy.app.background:
        _handler = bpy.types.SpaceView3D.draw_handler_add(draw_overlay, (), 'WINDOW', 'POST_VIEW')


def unregister():
    global _handler, _wire_gpu
    finish_editor()
    if _handler is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_handler, 'WINDOW')
        _handler = None
    _wire_gpu = None
    del bpy.types.WindowManager.xbone_capsule_draft
