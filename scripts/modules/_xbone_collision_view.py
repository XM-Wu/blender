# SPDX-License-Identifier: GPL-2.0-or-later
"""XBone collision overlays and the temporary viewport capsule editor."""

import math
from typing import NamedTuple

import bpy
import numpy as np
from bpy.props import BoolProperty, EnumProperty, FloatProperty, FloatVectorProperty, IntProperty
from bpy_extras.view3d_utils import location_3d_to_region_2d, region_2d_to_location_3d
from mathutils import Euler, Matrix, Quaternion, Vector

import _xbone_collision as geometry
from _xblender_live import redraw_preview_controls

_editor = None
_handler = None
_leader_handler = None
_capsule_gpu = None
_INSTANCE_COUNT = 128


def _capsule_template():
    # xyz is the unit cap surface; w selects the first or second cap center.
    sides, steps = 32, 8
    vertices, edges, faces = [], [], []
    for end in (0, 1):
        for j in range(steps + 1):
            angle = (end - 1 + j / steps) * math.pi / 2
            ring = len(vertices)
            for i in range(sides):
                theta = math.tau * i / sides
                vertices.append((math.cos(theta) * math.cos(angle), math.sin(theta) * math.cos(angle),
                                 math.sin(angle), end))
                here, nxt = ring + i, ring + (i + 1) % sides
                if (end == 0 and j == steps) or (end == 1 and j == 0):
                    edges.append((here, nxt))
                if ring:
                    faces.extend(((here - sides, nxt - sides, here), (nxt - sides, nxt, here)))
                    if i % (sides // 4) == 0:
                        edges.append((here - sides, here))
    return np.asarray(vertices, dtype=np.float32), np.asarray(edges, dtype=np.int32), np.asarray(faces, dtype=np.int32)


def bone_shapes(rig, evaluated, session=None):
    import xbone_dynamics as dynamics
    bones = rig.data.edit_bones if rig.mode == 'EDIT' else evaluated.pose.bones
    world = evaluated.matrix_world
    children = None if session else dynamics.bone_children(bones)
    shapes = []
    settings = session.chain_settings if session else [c for c in rig.xbone_dynamics.chains if dynamics.chain_enabled(c)]
    for i, cfg in enumerate(settings):
        try:
            state = session.chains[i] if session else dynamics.chain_state(rig, cfg, bones, children)
        except ValueError:
            continue  # Incomplete root/tip settings on another chain.
        values = state.segment_values(cfg, rig)
        points = [world @ bones[name].head for name in state.names]
        shapes.extend((points[parent], points[j], values[j][4])
                      for j, parent in enumerate(state.parents[1:], 1) if values[j][4] > 0)
    return shapes


def _draw_capsules(shapes, color, *, filled=False):
    """Wire and surface batches share the same instanced capsule geometry and taper."""
    global _capsule_gpu
    import gpu
    from gpu_extras.batch import batch_for_shader
    if _capsule_gpu is None:
        info = gpu.types.GPUShaderCreateInfo()
        info.vertex_in(0, 'VEC4', "cap")
        info.typedef_source("struct XBoneCapsules { vec4 ends[%d]; };" % (2 * _INSTANCE_COUNT))
        info.uniform_buf(0, "XBoneCapsules", "capsules")
        info.push_constant('MAT4', "mvp")
        info.push_constant('VEC4', "color")
        info.push_constant('INT', "filled")
        info.fragment_out(0, 'VEC4', "fragColor")
        info.vertex_source("""
            void main() {
              vec4 a = capsules.ends[2 * gl_InstanceID];
              vec4 b = capsules.ends[2 * gl_InstanceID + 1];
              vec3 segment = b.xyz - a.xyz;
              float len = length(segment);
              vec3 z = len > 1e-12 ? segment / len : vec3(0, 0, 1);
              vec3 az = abs(z);
              vec3 ref = az.x <= az.y && az.x <= az.z ? vec3(1, 0, 0) :
                         az.y <= az.z ? vec3(0, 1, 0) : vec3(0, 0, 1);
              vec3 x = normalize(cross(ref, z));
              vec3 normal = cap.xyz;
              float r = mix(a.w, b.w, cap.w);
              vec3 center = a.xyz + segment * cap.w;
              if (abs(b.w - a.w) >= len) {
                center = a.w >= b.w ? a.xyz : b.xyz;
                r = max(a.w, b.w);
              } else if (a.w != b.w) {
                // Join the two spherical caps at their common external tangent.
                float seam = asin(clamp((a.w - b.w) / len, -1.0, 1.0));
                float angle = asin(clamp(cap.z, -1.0, 1.0));
                angle += seam * (1.0 - abs(angle) / 1.570796327);
                normal.xy = length(cap.xy) > 1e-6 ? normalize(cap.xy) * cos(angle) : vec2(0);
                normal.z = sin(angle);
              }
              vec3 offset = x * normal.x + cross(z, x) * normal.y + z * normal.z;
              gl_Position = mvp * vec4(center + r * offset, 1);
            }""")
        info.fragment_source("""
            void main() {
              if (filled != 0 && !gl_FrontFacing) { discard; }
              fragColor = color;
            }""")
        shader = gpu.shader.create_from_info(info)
        vertices, edges, faces = _capsule_template()
        wire = batch_for_shader(shader, 'LINES', {"cap": vertices}, indices=edges)
        surface = batch_for_shader(shader, 'TRIS', {"cap": vertices}, indices=faces)
        data = np.zeros((_INSTANCE_COUNT, 8), dtype=np.float32)
        _capsule_gpu = shader, wire, surface, gpu.types.GPUUniformBuf(data), data
    shader, wire, surface, buffer, data = _capsule_gpu
    batch = surface if filled else wire
    shader.bind()
    shader.uniform_float("mvp", gpu.matrix.get_projection_matrix() @ gpu.matrix.get_model_view_matrix())
    shader.uniform_float("color", color)
    shader.uniform_int("filled", int(filled))
    for start in range(0, len(shapes), _INSTANCE_COUNT):
        group = shapes[start:start + _INSTANCE_COUNT]
        data[:len(group)] = [(*shape[0], shape[2], *shape[1], shape[-1]) for shape in group]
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
    children = dynamics.bone_children(bones)
    try:
        settings = [c for c in cfg.chains if dynamics.chain_enabled(c)]
        states = [dynamics.chain_state(rig, c, bones, children) for c in settings]
        moving, depths, parents = lateral.dependencies(states, bones)
        if rig.mode != 'EDIT':
            depths, _ = dynamics.position_follow.simulation_depths(states, bones, moving, parents, depths)
    except ValueError:
        return []
    rest = rig.data.edit_bones if rig.mode == 'EDIT' else rig.data.bones
    nets = lateral.networks(cfg, states, depths, rest, settings)
    world = evaluated.matrix_world
    return [line for key, links in nets if cfg.groups[key].show_lateral
            for line in links.lines([[world @ bones[n].head for n in states[i].names] for i in links.members])]


def draw_overlay():
    import xbone_dynamics as dynamics
    import gpu
    context = bpy.context
    overlays = context.space_data.overlay.show_overlays
    draft = _editor if editor_in_view(context) else None
    if not overlays and not draft:
        return
    session = dynamics._session
    links, attached, active, horizontal = [], [], [], []
    fills = {}
    for rig in context.visible_objects if overlays else ():
        if rig.type == 'MESH':
            legacy = geometry.CLOTH_CAPSULE in rig
            if (legacy or ("_xblender_proxy_cloth" not in rig and rig.proxy_cloth_capsules and
                           rig.proxy_cloth.enabled and rig.proxy_cloth.show_capsules)) and rig.visible_get(viewport=context.space_data):
                ev = rig.evaluated_get(context.evaluated_depsgraph_get())
                for i, col in enumerate((ev.proxy_cloth_capsule,) if legacy else ev.proxy_cloth_capsules):
                    if draft and draft.rig == rig and draft.collider.collider_id == col.collider_id:
                        continue
                    shape = geometry.capsule(ev, col)
                    if shape:
                        selected = rig == context.object and (legacy or i == rig.proxy_cloth.capsule_index)
                        (active if selected else attached).append(shape)
                        if col.fill_color[3] > 0.:
                            fills.setdefault(tuple(col.fill_color), []).append(shape)
            continue
        if not dynamics.is_xbone(rig) or not rig.xbone_dynamics.enabled:
            continue
        cfg = rig.xbone_dynamics
        show_horizontal = any(g.lateral_mode != 'NONE' and g.show_lateral for g in cfg.groups)
        if not (cfg.show_bone_colliders or cfg.show_colliders or show_horizontal) or not rig.visible_get(viewport=context.space_data):
            continue
        evaluated = rig.evaluated_get(context.evaluated_depsgraph_get())
        live = session if session and session.rig == rig and session.layer == context.view_layer else None
        if not live:
            live = dynamics.mesh_player.overlay_solver(context.window, rig)
        if show_horizontal:
            horizontal.extend(lateral_lines(rig, evaluated, live))
        if cfg.show_bone_colliders:
            links.extend(live.overlay_links if live and hasattr(live, "overlay_links") else bone_shapes(rig, evaluated, live))
        if cfg.show_colliders:
            indices = dynamics.selected_collider_indices(cfg) if cfg.filter_colliders_by_selection else range(len(cfg.colliders))
            for i in indices:
                col = cfg.colliders[i]
                if draft and draft.rig == rig and draft.collider == col:
                    continue
                shape = geometry.capsule(rig if rig.mode == 'EDIT' else evaluated, col)
                if shape:
                    (active if rig == context.object and i == cfg.collider_index else attached).append(shape)
                    if col.shape == 'CAPSULE' and col.fill_color[3] > 0.:
                        fills.setdefault(tuple(col.fill_color), []).append(shape)
    if draft:
        active.append((draft.a, draft.b, draft.radius, draft.end_radius if draft.separate else draft.radius))
        if not draft.sphere and draft.color[3] > 0.:
            fills.setdefault(draft.color, []).append(active[-1])
    if not (links or attached or active or horizontal):
        return
    batches = ((links, (.16, .72, .95, .32)), (attached, (.95, .55, .12, .70)), (active, (1., .8, .17, .95)))
    blend, depth, write_depth = gpu.state.blend_get(), gpu.state.depth_test_get(), gpu.state.depth_mask_get()
    try:
        gpu.state.blend_set('ALPHA')
        gpu.state.depth_test_set('NONE')
        gpu.state.depth_mask_set(False)
        for color, shapes in fills.items():
            _draw_capsules(shapes, color, filled=True)
        for shapes, color in batches:
            if shapes:
                _draw_capsules(shapes, color)
        if horizontal:
            from gpu_extras.batch import batch_for_shader
            shader = gpu.shader.from_builtin('UNIFORM_COLOR')
            batch = batch_for_shader(shader, 'LINES', {"pos": np.asarray(horizontal, dtype=np.float32).reshape(-1, 3)})
            shader.bind()
            shader.uniform_float("color", (.35, 1., .35, .85))
            batch.draw(shader)
    finally:
        gpu.state.depth_mask_set(write_depth)
        gpu.state.depth_test_set(depth)
        gpu.state.blend_set(blend)


class CapsuleState(NamedTuple):
    a: Vector
    b: Vector
    axis: Vector
    radius: float
    end_radius: float
    separate: bool
    rotation: Euler
    color: tuple


def _undo_step():
    stack = bpy.context.window_manager.undo_stack
    return stack.active.as_pointer() if stack and stack.active else None


class CapsuleEdit:
    def __init__(self, context, rig, col):
        self.rig, self.collider = rig, col
        self.window, self.workspace = context.window, context.workspace
        self.a, self.b, self.radius = geometry.capsule(rig, col)[:3]
        self.sphere = col.shape == 'SPHERE'
        self.separate = not self.sphere and col.separate_radii
        self.end_radius = col.end_radius
        self.history, self.future = [], []
        self.field_drag = None
        self.field_before = None
        self.traversing_history = False
        self.scene_step = None
        self.checkpoint_mode = rig.mode
        self.target = 'WHOLE'
        self.feedback = None
        self.native_before = None
        self.previous_tool = None
        self.b = self.b.copy()
        self.original_height = (self.b - self.a).length
        self.original_radius = self.radius
        self.original_end_radius = self.end_radius if self.separate else self.radius
        self.auto_height = "cylinder_height" not in col
        matrix, axis, _ = geometry.attachment(rig, col)
        basis = matrix.to_quaternion()
        rotation = basis
        if not self.sphere:
            reference = geometry.capsule_reference_rotation(basis, axis)
            rotation = basis @ Quaternion(col.axis_rotation).normalized() @ reference
        self.rotation = rotation.to_euler()
        self.axis = ((self.b - self.a).normalized() if self.original_height > 1e-8
                     else rotation @ Vector((0, 1, 0)))
        self.color = tuple(col.fill_color)
        self.spaces = []
        for area in context.screen.areas:
            if area.type == 'VIEW_3D':
                space = area.spaces.active
                self.spaces.append((space, space.show_gizmo, space.show_gizmo_tool))
                space.show_gizmo = space.show_gizmo_tool = True

    def refresh(self):
        delta = self.b - self.a
        if not self.sphere:
            if delta.length > 1e-8:
                self.axis = delta.normalized()
            rotation = self.world_rotation()
            old_axis = rotation @ Vector((0, 1, 0))
            if (old_axis - self.axis).length > 1e-6:
                self.rotation = (old_axis.rotation_difference(self.axis) @ rotation).to_euler('XYZ', self.rotation)
        redraw_preview_controls()

    def snapshot(self):
        return CapsuleState(self.a.copy(), self.b.copy(), self.axis.copy(), self.radius,
                            self.end_radius, self.separate, self.rotation.copy(), self.color)

    def restore(self, state, *, redraw=True):
        self.a, self.b, self.axis = state.a.copy(), state.b.copy(), state.axis.copy()
        self.radius, self.end_radius, self.separate = state.radius, state.end_radius, state.separate
        self.rotation, self.color = state.rotation.copy(), state.color
        if redraw:
            redraw_preview_controls()

    def checkpoint(self):
        try:
            mode = self.rig.mode
        except ReferenceError:
            return None, None
        if not bpy.ops.ed.undo_push.poll():
            return None, None
        previous = _undo_step()
        bpy.ops.ed.undo_push(message=bpy.app.translations.pgettext_iface("Adjust Collider"), use_id_changes=True)
        current = _undo_step()
        self.scene_step = current
        self.checkpoint_mode = mode
        return (previous, current) if current != previous else (None, None)

    def ensure_undo_base(self):
        # Capture the current collider before the first write, including a change of mode.
        if self.scene_step is None or self.rig.mode != self.checkpoint_mode or self.scene_step != _undo_step():
            self.checkpoint()

    def record(self, before):
        state = self.snapshot()
        if state != before:
            self.ensure_undo_base()
            self.write(state)
            self.history.append((before, self.checkpoint()))
            self.future.clear()

    def finish_field(self):
        before, self.field_before = self.field_before, None
        self.field_drag = None
        if before is not None and before != self.snapshot():
            # Slider updates already wrote the value. Only the final value needs an undo step.
            self.history.append((before, self.checkpoint()))
            self.future.clear()

    def undo(self, redo=False):
        self.finish_field()
        source, destination = (self.future, self.history) if redo else (self.history, self.future)
        if not source:
            return
        state, steps = source.pop()
        current = self.snapshot()
        expected, target = steps if redo else steps[::-1]
        op = bpy.ops.ed.redo if redo else bpy.ops.ed.undo
        stack = bpy.context.window_manager.undo_stack
        traversed = False
        if expected and target and _undo_step() == expected and op.poll():
            direction = 1 if redo else -1
            adjacent = range(stack.active_index + direction, len(stack.steps) if redo else -1, direction)
            neighbor = next((stack.steps[i] for i in adjacent if not stack.steps[i].is_substep), None)
        else:
            neighbor = None
        if neighbor and neighbor.as_pointer() == target:
            # Blender can replace the Object and all its PropertyGroups when traversing undo.
            rig_id = self.rig.session_uid
            cloth = self.rig.type == 'MESH'
            index = None if cloth else self.rig.xbone_dynamics.collider_index
            self.traversing_history = True
            try:
                traversed = op() == {'FINISHED'} and _undo_step() == target
            finally:
                self.traversing_history = False
            rig = bpy.context.object
            if not rig or rig.session_uid != rig_id or (not cloth and index >= len(rig.xbone_dynamics.colliders)):
                finish_editor()
                return
            self.rig = rig
            self.collider = geometry.cloth_selection(rig) if cloth else rig.xbone_dynamics.colliders[index]
            if self.collider is None:
                finish_editor(checkpoint=False)
                return
            self.scene_step = _undo_step()
            self.checkpoint_mode = rig.mode
        self.feedback = None
        self.restore(state)
        if not traversed:
            # A different operator may own the current scene undo step, or undo may be disabled.
            # Restore only this collider in that case.
            self.write(state)
            pushed = self.checkpoint()
            steps = pushed if redo else pushed[::-1]
        destination.append((current, steps))

    def write(self, state):
        col = self.collider
        geometry.store_capsule(self.rig, col, state.a, state.b, state.radius, self.original_height,
                               rotation=state.rotation.to_quaternion())
        if "cylinder_height" in col and abs((state.b - state.a).length - self.original_height) <= 1e-6 * max(1., self.original_height):
            if self.auto_height:
                del col["cylinder_height"]
            else:
                col["cylinder_height"] = self.original_height
        if not self.sphere:
            col.fill_color = state.color
            col.separate_radii = state.separate
            if state.separate or "radius_b" in col:
                col.end_radius = state.end_radius
        self.rig.update_tag()
        if geometry.CLOTH_CAPSULE in self.rig:
            from _xcloth_capsule import sync_shape
            sync_shape(self.rig)

    def world_rotation(self):
        return self.rotation.to_quaternion()

    def set_rotation(self, value):
        before = self.snapshot()
        self.rotation = Euler(value, 'XYZ')
        self.axis = self.world_rotation() @ Vector((0, 1, 0))
        center = (self.a + self.b) * .5
        half = self.axis * ((self.b - self.a).length * .5)
        self.a, self.b = center - half, center + half
        self.feedback = None
        self.refresh()
        self.record_field('rotation', before)

    def native_frame(self):
        frame = self.world_rotation().to_matrix().to_4x4()
        frame.translation = (self.a + self.b) * .5
        return tuple(value for column in frame.col for value in column)

    def move_target(self, context):
        if self.target != 'WHOLE' and not self.sphere:
            tool = context.workspace.tools.from_space_view3d_mode(context.mode, create=False)
            if tool and tool.idname == 'builtin.move':
                return self.target
            self.target = 'WHOLE'
        return 'WHOLE'

    def select_target(self, context, target):
        if self.sphere and target != 'WHOLE':
            return
        tool = context.workspace.tools.from_space_view3d_mode(context.mode, create=False)
        if not tool or tool.idname != 'builtin.move':
            bpy.ops.wm.tool_set_by_id(name='builtin.move', space_type='VIEW_3D')
        self.target = target
        self.feedback = None
        redraw_preview_controls()

    def position(self, target):
        if target == 'START':
            return self.a
        if target == 'END':
            return self.b
        return (self.a + self.b) * .5

    def shape_scale(self):
        if not self.sphere and self.original_height > 1e-8:
            yield "Cylinder Height", (self.b - self.a).length / self.original_height
        yield "Start Radius" if self.separate else "Radius", self.radius / self.original_radius
        if self.separate:
            yield "End Radius", self.end_radius / self.original_end_radius

    def set_position(self, context, value):
        target = self.move_target(context)
        before = self.snapshot()
        delta = Vector(value) - self.position(target)
        self.move('MOVE' if target == 'WHOLE' else target, delta, None)
        self.feedback = (target, tuple(delta))
        self.record_field('position', before)

    def native_points(self):
        # Unit reference vectors let the native transform scale circular caps as well as the shaft.
        u = self.world_rotation() @ Vector((1, 0, 0))
        v = self.axis.cross(u).normalized()
        return tuple(value for p in (self.a, self.b, self.a + u, self.a + v, self.a + self.axis)
                     for value in p)

    def apply_native_points(self, coords):
        if self.native_before is None:
            return
        a, b, u, v, w = (Vector(coords[i:i + 3]) for i in range(0, 15, 3))
        before = self.native_before
        start, end, axis = before.a, before.b, before.axis
        radius, end_radius = before.radius, before.end_radius
        self.rotation = before.rotation.copy()
        kind = self.feedback[0] if self.feedback else 'WHOLE'
        if kind == 'WHOLE':
            delta = (a + b - (start + end)) * .5
            self.a, self.b = start + delta, end + delta
            self.radius, self.end_radius = radius, end_radius
            self.axis = axis.copy()
            self.refresh()
            return
        if kind in {'START', 'END'}:
            self.a = a if kind == 'START' else start.copy()
            self.b = b if kind == 'END' else end.copy()
            self.radius, self.end_radius = radius, end_radius
            self.refresh()
            return
        if self.native_target != 'WHOLE' and kind in {'ROTATE', 'TRACKBALL', 'SCALE'}:
            # G can switch to R/S during a gesture. Whole-shape transforms keep the original center.
            correction = ((start + end) - (a + b)) * .5
            a, b, u, v, w = (p + correction for p in (a, b, u, v, w))
        self.a, self.b = a, b
        if kind in {'ROTATE', 'TRACKBALL'} and not self.sphere:
            basis = Matrix(((u - a).normalized(), (w - a).normalized(), (a - v).normalized())).transposed()
            self.rotation = basis.to_euler('XYZ', before.rotation)
        # Axis scale can make a circular section elliptical. Preserve its area (volume for spheres).
        normal = (u - a).cross(v - a)
        if self.sphere:
            factor = abs(normal.dot(w - a)) ** (1 / 3)
        else:
            along = w - a
            self.axis = along.normalized() if along.length > 1e-8 else axis.copy()
            factor = math.sqrt(abs(normal.dot(self.axis)))
        if abs(factor - 1.) < 1e-6:
            factor = 1.
        self.radius = max(.0001, radius * factor)
        self.end_radius = max(.0001, end_radius * factor) if self.separate else self.radius
        self.refresh()

    def native_gesture(self, phase):
        if phase == 1:
            self.finish_field()
            self.native_before = self.snapshot()
            self.native_target = self.move_target(bpy.context)
            self.previous_feedback = self.feedback
        elif self.native_before is not None:
            if phase == 2:
                self.record(self.native_before)
            else:
                self.restore(self.native_before)
                self.feedback = self.previous_feedback
            self.native_before = None

    def native_feedback(self, values):
        if self.native_before is not None:
            kind = ('', self.native_target, 'ROTATE', 'SCALE', 'TRACKBALL')[int(values[0])]
            self.feedback = (kind, tuple(values[1:])) if kind else None

    def move(self, part, delta, radial):
        if part in {'RADIUS', 'END_RADIUS'}:
            value = (self.end_radius if part == 'END_RADIUS' else self.radius) + delta.dot(radial)
            self.set_radius(value, end=part == 'END_RADIUS')
            return
        if part in {'START', 'MOVE'}:
            self.a += delta
        if part in {'END', 'MOVE'}:
            self.b += delta
        self.refresh()

    def set_height(self, value):
        center = self.position('WHOLE')
        half = self.axis * (.5 * max(0., value))
        self.a, self.b = center - half, center + half
        self.refresh()

    def set_radius(self, value, end=False):
        if end:
            self.end_radius = max(.0001, value)
        else:
            self.radius = max(.0001, value)
            if not self.separate:
                self.end_radius = self.radius
        self.refresh()

    def set_field(self, field, value):
        before = self.snapshot()
        self.feedback = None
        if field == 'height':
            self.set_height(value)
        elif field == 'separate':
            self.separate = value
            self.refresh()
        elif field == 'color':
            self.color = tuple(value)
            self.refresh()
        else:
            self.set_radius(value, end=field == 'end_radius')
        self.record_field(field, before)

    def record_field(self, field, before):
        if self.field_drag is None:
            self.record(before)
        elif before != self.snapshot():
            if self.field_before is None:
                self.ensure_undo_base()
                self.field_before = before
            self.write(self.snapshot())
            self.future.clear()


def editing():
    return _editor


def editor_in_view(context):
    return (_editor is not None and context.window == _editor.window and context.workspace == _editor.workspace
            and context.area and context.area.type == 'VIEW_3D' and context.object == _editor.rig
            and _editor.rig.visible_get(viewport=context.space_data))


def finish_editor(*, checkpoint=True):
    global _editor
    ed = _editor
    if ed is None:
        return
    if checkpoint and ed.field_before is not None:
        ed.finish_field()
    _editor = None
    wm = bpy.context.window_manager
    if "_xbone_collider_edit" in wm:
        del wm["_xbone_collider_edit"]
    try:
        if ed.previous_tool and ed.window.workspace == ed.workspace and ed.window.view_layer.objects.active == ed.rig:
            with bpy.context.temp_override(window=ed.window):
                bpy.ops.wm.tool_set_by_id(name=ed.previous_tool, space_type='VIEW_3D')
    except ReferenceError:
        pass
    for space, visible, tool_visible in ed.spaces:
        try:
            space.show_gizmo = visible
            space.show_gizmo_tool = tool_visible
        except ReferenceError:
            pass
    try:
        ed.workspace.status_text_set(None)
    except ReferenceError:
        pass
    redraw_preview_controls()


class XBD_CapsuleDraft(bpy.types.PropertyGroup):
    move_position: FloatVectorProperty(name="World Position", subtype='TRANSLATION', unit='LENGTH', precision=5,
                                       get=lambda self: _editor.position(_editor.move_target(bpy.context)) if _editor else (0.,) * 3,
                                       set=lambda self, v: _editor.set_position(bpy.context, v) if _editor else None)
    world_rotation: FloatVectorProperty(name="World Rotation", subtype='EULER', precision=3,
                                        get=lambda self: _editor.rotation if _editor else (0.,) * 3,
                                        set=lambda self, v: _editor.set_rotation(v) if _editor else None)
    fill_color: FloatVectorProperty(name="Fill Color", subtype='COLOR_GAMMA', size=4, min=0., max=1.,
                                   get=lambda self: _editor.color if _editor else (0.,) * 4,
                                   set=lambda self, v: _editor.set_field('color', v) if _editor else None)
    height: FloatProperty(name="Cylinder Height", subtype='DISTANCE', min=0.,
                          get=lambda self: (_editor.b - _editor.a).length if _editor else 0.,
                          set=lambda self, v: _editor.set_field('height', v) if _editor else None)
    radius: FloatProperty(name="Radius", subtype='DISTANCE', min=.0001,
                          get=lambda self: _editor.radius if _editor else .0001,
                          set=lambda self, v: _editor.set_field('radius', v) if _editor else None)
    end_radius: FloatProperty(name="End Radius", subtype='DISTANCE', min=.0001,
                              get=lambda self: _editor.end_radius if _editor else .0001,
                              set=lambda self, v: _editor.set_field('end_radius', v) if _editor else None)
    separate: BoolProperty(name="Separate End Radii", get=lambda self: bool(_editor and _editor.separate),
                           set=lambda self, v: _editor.set_field('separate', v) if _editor else None)
    native_active: BoolProperty(get=lambda self: bool(editor_in_view(bpy.context)), options={'HIDDEN', 'SKIP_SAVE'})
    native_frame: FloatVectorProperty(size=16, options={'HIDDEN', 'SKIP_SAVE'},
                                      get=lambda self: _editor.native_frame() if _editor else (0.,) * 16)
    native_points: FloatVectorProperty(size=15, options={'HIDDEN', 'SKIP_SAVE'},
                                       get=lambda self: _editor.native_points() if _editor else (0.,) * 15,
                                       set=lambda self, v: _editor.apply_native_points(v) if _editor else None)
    native_feedback: FloatVectorProperty(size=4, options={'HIDDEN', 'SKIP_SAVE'}, get=lambda self: (0.,) * 4,
                                         set=lambda self, v: _editor.native_feedback(v) if _editor else None)
    native_gesture: IntProperty(options={'HIDDEN', 'SKIP_SAVE'}, get=lambda self: 0,
                                set=lambda self, v: _editor.native_gesture(v) if _editor else None)


class XBD_OT_adjust_capsule(bpy.types.Operator):
    bl_idname = "xbone.dynamics_adjust_capsule"
    bl_label = "Adjust Capsule"
    bl_options = {'INTERNAL'}

    @classmethod
    def poll(cls, context):
        import xbone_dynamics as dynamics
        rig = context.object
        if _editor or dynamics._session or not rig or not rig.is_editable:
            return False
        if rig.type == 'MESH':
            col = geometry.cloth_selection(rig)
            visible = geometry.CLOTH_CAPSULE in rig or rig.proxy_cloth.show_capsules
            return visible and col is not None and rig.mode == 'OBJECT' and geometry.attachment(rig, col) is not None
        if not dynamics.is_xbone(rig):
            return False
        cfg = rig.xbone_dynamics
        if not cfg.enabled or not dynamics.collider_in_list(cfg, cfg.collider_index):
            return False
        col = cfg.colliders[cfg.collider_index]
        return geometry.attachment(rig, col) is not None

    def invoke(self, context, event):
        global _editor
        if not any(a.type == 'VIEW_3D' for a in context.screen.areas):
            self.report({'WARNING'}, "Open a 3D Viewport to adjust the collider")
            return {'CANCELLED'}
        rig = context.object
        col = (geometry.cloth_selection(rig) if rig.type == 'MESH'
               else rig.xbone_dynamics.colliders[rig.xbone_dynamics.collider_index])
        self.session = _editor = CapsuleEdit(context, rig, col)
        context.window_manager["_xbone_collider_edit"] = True
        tool = context.workspace.tools.from_space_view3d_mode(context.mode, create=False)
        if not tool or tool.idname not in {'builtin.move', 'builtin.rotate', 'builtin.scale', 'builtin.transform'}:
            _editor.previous_tool = tool.idname if tool else None
            bpy.ops.wm.tool_set_by_id(name='builtin.move', space_type='VIEW_3D')
        hint = ("Use Move, Rotate or Scale for the whole collider. Drag colored handles to edit its shape"
                if _editor.sphere else "Click A or B for its move gizmo. Click the center to move the whole collider")
        translate = bpy.app.translations.pgettext_iface
        hints = [hint]
        if not _editor.sphere:
            hints.append("Ctrl-drag an endpoint to snap to a bone")
        hints.append("Changes are saved automatically   |   Esc to exit")
        context.workspace.status_text_set("   |   ".join(translate(s) for s in hints))
        context.window_manager.gizmo_group_type_ensure(XBD_GGT_capsule.bl_idname)
        context.window_manager.modal_handler_add(self)
        redraw_preview_controls()
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if _editor is not self.session:
            return {'CANCELLED'}
        try:
            valid = (context.workspace == _editor.workspace and _editor.rig == context.object
                     and geometry.attachment(_editor.rig, _editor.collider))
        except ReferenceError:
            valid = False
        if not valid:
            finish_editor()
            return {'FINISHED'}
        if _editor.native_before is not None:
            return {'PASS_THROUGH'}
        if event.type == 'LEFTMOUSE':
            # Blender numeric fields can publish many updates during one drag.
            _editor.finish_field()
            if event.value == 'PRESS':
                _editor.field_drag = True
        elif _editor.field_before is not None and event.value == 'PRESS':
            _editor.finish_field()
        if (event.ctrl or event.oskey) and event.type in {'Z', 'Y'}:
            if event.value == 'PRESS':
                _editor.undo(redo=event.shift or event.type == 'Y')
            return {'RUNNING_MODAL'}
        if event.value == 'PRESS' and event.type in {'RIGHTMOUSE', 'RET', 'NUMPAD_ENTER', 'ESC'}:
            # Properties owns the number entry and color picker. Confirming a field there must
            # leave the collider editor open so the next component can be entered.
            if any(area.type == 'PROPERTIES' and area.x <= event.mouse_x < area.x + area.width
                   and area.y <= event.mouse_y < area.y + area.height for area in context.screen.areas):
                return {'PASS_THROUGH'}
            finish_editor()
            return {'FINISHED'}
        return {'PASS_THROUGH'}

    def cancel(self, context):
        if _editor is self.session:
            finish_editor()


class XBD_OT_finish_collider(bpy.types.Operator):
    bl_idname = "xbone.dynamics_finish_collider"
    bl_label = "Finish Collider Adjustment"
    bl_options = {'INTERNAL'}

    # Kept for callers of the former confirmation dialog. Both values now exit with edits saved.
    apply: BoolProperty(default=True, options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return _editor is not None and context.window == _editor.window and context.object == _editor.rig

    def execute(self, context):
        finish_editor()
        return {'FINISHED'}


# Each handle has a constant screen-space hit area. Short capsules and end-on views
# spread the handles apart while retaining the actual world-space pivot for dragging.
_HANDLE_RADIUS = 13
MOVE_TARGETS = (('WHOLE', "Whole Collider", "Move both ends together"),
                ('START', "A", "Place the move gizmo at endpoint A"),
                ('END', "B", "Place the move gizmo at endpoint B"))
_HANDLES = (
    ('START', 'EVENT_A', (.18, .55, .92), "Click for the move gizmo or drag endpoint A freely"),
    ('END', 'EVENT_B', (.15, .70, .58), "Click for the move gizmo or drag endpoint B freely"),
    ('HEIGHT', 'EVENT_H', (.95, .64, .12), "Drag to change cylinder height about the center"),
    ('RADIUS', 'DRIVER_DISTANCE', (.62, .36, .85), "Drag outward or inward to change the radius"),
    ('END_RADIUS', 'DRIVER_DISTANCE', (.70, .40, .77), "Change the radius at the end"),
    ('MOVE', 'PIVOT_MEDIAN', (.88, .51, .12), "Move both ends together"),
)


class XBD_OT_collider_move_target(bpy.types.Operator):
    bl_idname = "xbone.dynamics_collider_move_target"
    bl_label = "Select Move Target"
    bl_options = {'INTERNAL'}
    target: EnumProperty(items=MOVE_TARGETS)

    @classmethod
    def poll(cls, context):
        return (_editor is not None and _editor.window == context.window and _editor.rig == context.object
                and _editor.native_before is None and not _editor.sphere)

    @classmethod
    def description(cls, context, properties):
        return next(tip for part, _, tip in MOVE_TARGETS if part == properties.target)

    def execute(self, context):
        _editor.select_target(context, self.target)
        return {'FINISHED'}


def feedback_display(scene, feedback):
    """Share the signed native gesture values between the viewport and properties."""
    kind, values = feedback
    tr = bpy.app.translations.pgettext_iface
    units = scene.unit_settings
    if kind in {'ROTATE', 'TRACKBALL'}:
        def angle(v):
            return f"{v:.5f} rad" if units.system_rotation == 'RADIANS' else f"{math.degrees(v):.3f}°"
        if kind == 'ROTATE':
            return tr("Rotation"), [angle(values[0])]
        return tr("Trackball"), [f"{axis} {angle(v)}" for axis, v in zip("XY", values)]
    if kind == 'SCALE':
        return tr("Scale"), [f"{axis} {v:.5f}" for axis, v in zip("XYZ", values)]

    def distance(v):
        if units.system == 'NONE':
            return f"{v:.5f}"
        return bpy.utils.units.to_string(units.system, 'LENGTH', v * units.scale_length, precision=5)

    dimensions = {'HEIGHT': "Cylinder Height", 'RADIUS': "Radius", 'END_RADIUS': "End Radius"}
    if kind in dimensions:
        return tr(dimensions[kind]), [distance(values[0])]
    label = {'START': "A", 'END': "B", 'WHOLE': tr("Whole Collider")}[kind]
    return label, [f"Δ{axis} {distance(v)}" for axis, v in zip("XYZ", values)]


def projected_height_axis(context, ed):
    """Screen direction and pixels per world unit of travel at cap B."""
    region = context.region
    projection = context.region_data.perspective_matrix
    point = projection @ ed.b.to_4d()
    tangent = projection @ Vector((*ed.axis, 0.))
    # Differentiate the perspective divide at the dragged end, so zoom and camera angle
    # affect drag sensitivity in the same way they affect the displayed capsule.
    screen = Vector(((tangent.x - point.x / point.w * tangent.w) * region.width,
                     (tangent.y - point.y / point.w * tangent.w) * region.height)) * (.5 / point.w)
    across = projection[0].xyz.length * region.width * .5 / point.w
    if screen.length < across * .02:
        return Vector((0., across))  # End-on view: dragging upward increases the height.
    return screen.normalized() * max(screen.length, across * .2)


def handle_layout(context, ed):
    region, view = context.region, context.region_data
    center = (ed.a + ed.b) * .5
    rotation = view.view_rotation
    right = rotation @ Vector((1, 0, 0))
    radial = (rotation @ Vector((0, 0, 1))).cross(ed.axis)
    if ed.sphere or radial.length < 1e-4:
        radial = right
    else:
        radial.normalize()
        if radial.dot(right) < 0:
            radial.negate()
    points = {'MOVE': center, 'RADIUS': center + radial * ed.radius}
    if not ed.sphere:
        points.update(START=ed.a, END=ed.b)
    if ed.separate:
        points.update(RADIUS=ed.a + radial * ed.radius, END_RADIUS=ed.b + radial * ed.end_radius)
    anchors = {k: location_3d_to_region_2d(region, view, p) for k, p in points.items()}
    if any(p is None for p in anchors.values()):
        return {}, {}, radial
    origin = anchors['MOVE']
    spacing = (2 * _HANDLE_RADIUS + 5) * context.preferences.system.ui_scale
    positions = anchors.copy()
    outward = anchors['RADIUS'] - origin
    outward = outward.normalized() if outward.length > 1e-5 else Vector((1, 0))
    positions['RADIUS'] = origin + outward * max(spacing, (anchors['RADIUS'] - origin).length)
    if not ed.sphere:
        along = projected_height_axis(context, ed).normalized()
        for part, sign in (('START', -1), ('END', 1)):
            if (anchors[part] - origin).length < spacing:
                positions[part] = origin + along * sign * spacing
        anchors['HEIGHT'] = anchors['END']
        positions['HEIGHT'] = positions['END'] + along * spacing
        # Perspective can project a radius handle onto an endpoint near the edge of the view.
        if min((positions['RADIUS'] - positions[k]).length for k in ('START', 'END', 'HEIGHT')) < spacing:
            side = Vector((along.y, -along.x))
            positions['RADIUS'] = origin + side * (spacing if side.dot(outward) >= 0 else -spacing)
        if ed.separate:
            side = Vector((along.y, -along.x))
            if side.dot(outward) < 0:
                side.negate()
            for part, endpoint in (('RADIUS', 'START'), ('END_RADIUS', 'END')):
                reach = max(spacing, (anchors[part] - anchors[endpoint]).length)
                positions[part] = positions[endpoint] + side * reach
    return anchors, positions, radial


def draw_handle_leaders():
    import gpu
    from gpu_extras.batch import batch_for_shader
    context = bpy.context
    if not editor_in_view(context) or not context.space_data.show_gizmo:
        return
    anchors, positions, _ = handle_layout(context, _editor)
    vertices = []
    for part, point in positions.items():
        offset = point - anchors[part]
        radius = _HANDLE_RADIUS * context.preferences.system.ui_scale
        if offset.length > radius:
            vertices.extend((anchors[part], point - offset.normalized() * radius))
    if vertices:
        shader = gpu.shader.from_builtin('UNIFORM_COLOR')
        batch = batch_for_shader(shader, 'LINES', {"pos": [(p.x, p.y, 0.) for p in vertices]})
        shader.bind()
        shader.uniform_float("color", (1., .78, .25, 1.))
        batch.draw(shader)
    if _editor.feedback:
        import blf
        label, components = feedback_display(context.scene, _editor.feedback)
        caption = "    ".join((label, *components))
        scale = context.preferences.system.ui_scale
        blf.size(0, round(14 * scale))
        width = blf.dimensions(0, caption)[0]
        blf.position(0, max(8 * scale, (context.region.width - width) * .5), 26 * scale, 0)
        blf.color(0, 1., 1., 1., 1.)
        blf.enable(0, blf.SHADOW)
        blf.shadow(0, 5, 0., 0., 0., 1.)
        blf.shadow_offset(0, 1, -1)
        blf.draw(0, caption)
        blf.disable(0, blf.SHADOW)


def projected_bones(context, rig):
    """Cache visible bone segments in this drag's viewport, including perspective depth."""
    if rig.type == 'MESH':
        rig = rig.proxy_cloth.capsule_armature
        if not rig:
            return []
    edit = rig.mode == 'EDIT'
    rig = rig if edit else rig.evaluated_get(context.evaluated_depsgraph_get())
    world = rig.matrix_world
    projection = context.region_data.perspective_matrix
    result = []
    for joint in rig.data.edit_bones if edit else rig.pose.bones:
        bone = joint if edit else joint.bone
        if joint.hide or (bone.collections and not any(c.is_visible_effectively for c in bone.collections)):
            continue
        ends = []
        for point in (joint.head, joint.tail):
            pos = world @ point
            screen = location_3d_to_region_2d(context.region, context.region_data, pos)
            if screen is not None:
                ends.append((pos, screen, (projection @ pos.to_4d()).w))
        if len(ends) == 2:
            result.append(ends)
    return result


def snap_to_bone(segments, mouse, tolerance):
    best, target = (2, tolerance * tolerance, float('inf')), None
    for (a, pa, wa), (b, pb, wb) in segments:
        span = pb - pa
        along = max(0., min(1., (mouse - pa).dot(span) / span.length_squared)) if span.length_squared else 0.
        for priority, t in ((0, 0.), (0, 1.), (1, along)):
            distance = (mouse - pa.lerp(pb, t)).length_squared
            fraction = t * wa / ((1. - t) * wb + t * wa)
            key = priority, distance, wa + fraction * (wb - wa)
            if distance <= tolerance * tolerance and key < best:
                best, target = key, a.lerp(b, fraction)
    return target


class XBD_OT_drag_collider(bpy.types.Operator):
    bl_idname = "xbone.dynamics_drag_collider"
    bl_label = "Drag Collider Handle"
    bl_options = {'INTERNAL'}

    part: EnumProperty(items=[(k, k.title(), tip) for k, _, _, tip in _HANDLES if k != 'MOVE'])

    @classmethod
    def description(cls, context, properties):
        return next(tip for k, _, _, tip in _HANDLES if k == properties.part)

    def invoke(self, context, event):
        if not editor_in_view(context):
            return {'CANCELLED'}
        self.session = ed = _editor
        ed.finish_field()
        if self.part in {'START', 'END'}:
            ed.select_target(context, self.part)
        self.previous_feedback = ed.feedback
        self.saved = ed.snapshot()
        _, positions, self.radial = handle_layout(context, ed)
        if self.part not in positions:
            return {'CANCELLED'}
        if self.part == 'HEIGHT':
            projected = projected_height_axis(context, ed)
            # B travels half the total height change because A travels equally far the other way.
            self.height_per_pixel = projected * (2. / projected.length_squared)
            self.height = (ed.b - ed.a).length
        self.depth = (ed.b if self.part == 'END' else ed.a).copy()
        if self.part in {'RADIUS', 'END_RADIUS'}:
            base = (ed.b if self.part == 'END_RADIUS' else ed.a) if ed.separate else (ed.a + ed.b) * .5
            self.depth = base + self.radial * (ed.end_radius if self.part == 'END_RADIUS' else ed.radius)
        self.mouse = Vector((event.mouse_region_x, event.mouse_region_y))
        self.offset = Vector((0., 0., 0.))
        self.segments = None
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if self.session is not _editor:
            return {'CANCELLED'}
        if (event.ctrl or event.oskey) and event.type in {'Z', 'Y'}:
            self.cancel(context)
            return {'CANCELLED'}
        if event.type in {'ESC', 'RIGHTMOUSE'}:
            self.cancel(context)
            return {'CANCELLED'}
        if event.type == 'LEFTMOUSE' and event.value == 'RELEASE':
            _editor.record(self.saved)
            return {'FINISHED'}
        if event.type in {'MOUSEMOVE', 'LEFT_CTRL', 'RIGHT_CTRL'}:
            mouse = Vector((event.mouse_region_x, event.mouse_region_y))
            precision = .1 if event.shift else 1.
            if self.part == 'HEIGHT':
                self.height = max(0., self.height + (mouse - self.mouse).dot(self.height_per_pixel) * precision)
                _editor.restore(self.saved, redraw=False)
                _editor.set_height(self.height)
                _editor.feedback = ('HEIGHT', (self.height,))
                self.mouse = mouse
                return {'RUNNING_MODAL'}
            args = context.region, context.region_data
            delta = (region_2d_to_location_3d(*args, mouse, self.depth) -
                     region_2d_to_location_3d(*args, self.mouse, self.depth))
            self.offset += delta * precision
            offset = self.offset
            if event.ctrl and self.part in {'START', 'END'}:
                if self.segments is None:
                    self.segments = projected_bones(context, _editor.rig)
                point = snap_to_bone(self.segments, mouse, 14 * context.preferences.system.ui_scale)
                if point is not None:
                    offset = point - self.depth
            _editor.restore(self.saved, redraw=False)
            _editor.move(self.part, offset, self.radial)
            if self.part in {'START', 'END'}:
                _editor.feedback = (self.part, tuple(offset))
            else:
                radius = _editor.end_radius if self.part == 'END_RADIUS' else _editor.radius
                _editor.feedback = (self.part, (radius,))
            self.mouse = mouse
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        if self.session is _editor:
            _editor.feedback = self.previous_feedback
            _editor.restore(self.saved)


class XBD_GGT_capsule(bpy.types.GizmoGroup):
    bl_idname = "VIEW3D_GGT_xbone_capsule"
    bl_label = "Adjust Capsule"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'WINDOW'
    bl_options = {'SCALE', 'SHOW_MODAL_ALL'}

    @classmethod
    def poll(cls, context):
        if _editor is None:
            context.window_manager.gizmo_group_type_unlink_delayed(cls.bl_idname)
            return False
        return editor_in_view(context)

    def setup(self, context):
        for part, icon, color, _ in _HANDLES:
            gz = self.gizmos.new("GIZMO_GT_button_2d")
            if part == 'MOVE':
                gz.target_set_operator(XBD_OT_collider_move_target.bl_idname).target = 'WHOLE'
            else:
                gz.target_set_operator(XBD_OT_drag_collider.bl_idname).part = part
            gz.icon = icon
            gz.draw_options = {'BACKDROP', 'OUTLINE'}
            gz.scale_basis = _HANDLE_RADIUS
            gz.backdrop_fill_alpha = .9
            gz.show_drag = part != 'MOVE'
            gz.use_tooltip = True
            gz.use_draw_modal = True
            gz.color, gz.color_highlight = color, (1., 1., 1.)
            gz.alpha, gz.alpha_highlight = .95, 1.

    def draw_prepare(self, context):
        if _editor is None:
            return
        _, positions, _ = handle_layout(context, _editor)
        target = _editor.move_target(context)
        for gz, (part, _, _, _) in zip(self.gizmos, _HANDLES):
            gz.hide = part not in positions or (part == 'MOVE' and target == 'WHOLE')
            if not gz.hide:
                point = positions[part]
                gz.matrix_basis.translation = (point.x, point.y, 0.)


class XBD_OT_collider_history(bpy.types.Operator):
    bl_idname = "xbone.dynamics_collider_history"
    bl_label = "Collider Edit History"
    bl_options = {'INTERNAL'}
    redo: BoolProperty()

    def execute(self, context):
        if not _editor:
            return {'CANCELLED'}
        _editor.undo(self.redo)
        return {'FINISHED'}


classes = (XBD_CapsuleDraft, XBD_OT_adjust_capsule, XBD_OT_finish_collider, XBD_OT_drag_collider,
           XBD_OT_collider_move_target, XBD_OT_collider_history, XBD_GGT_capsule)


def register():
    global _handler, _leader_handler
    bpy.types.WindowManager.xbone_capsule_draft = bpy.props.PointerProperty(type=XBD_CapsuleDraft)
    if not bpy.app.background:
        _handler = bpy.types.SpaceView3D.draw_handler_add(draw_overlay, (), 'WINDOW', 'POST_VIEW')
        _leader_handler = bpy.types.SpaceView3D.draw_handler_add(draw_handle_leaders, (), 'WINDOW', 'POST_PIXEL')


def unregister():
    global _handler, _leader_handler, _capsule_gpu
    finish_editor()
    if _handler is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_handler, 'WINDOW')
        _handler = None
    if _leader_handler is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_leader_handler, 'WINDOW')
        _leader_handler = None
    _capsule_gpu = None
    del bpy.types.WindowManager.xbone_capsule_draft
