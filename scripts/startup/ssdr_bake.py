# SPDX-License-Identifier: GPL-2.0-or-later
"""Bake an evaluated, constant-topology mesh to a separate animated armature."""

import bpy
import numpy as np
import time
from bpy.app.handlers import persistent
from bpy.props import (BoolProperty, CollectionProperty, EnumProperty, FloatProperty, IntProperty,
                       PointerProperty, StringProperty)
from bpy_extras.anim_utils import action_ensure_channelbag_for_slot
from mathutils import Matrix

from _ssdr_fit import finish_steps, fit_steps
import _ssdr_library as library


def _indices(collection, prop, width):
    values = np.empty(len(collection) * width, dtype=np.int32)
    collection.foreach_get(prop, values)
    return values


def sample_steps(context, source, frames):
    """Sample in world space; retain UVs and material slots on the rest mesh."""
    scene = context.scene
    original_frame, original_subframe = scene.frame_current, scene.frame_subframe
    rest = None
    positions = []
    complete = False
    try:
        # Unbaked cloth needs consecutive updates from the beginning of its cache,
        # even when only a later section is going into the action.
        first = frames[0]
        for mod in source.modifiers:
            if mod.type == 'CLOTH' and mod.show_viewport and not mod.point_cache.is_baked:
                first = min(first, mod.point_cache.frame_start)
        for frame in range(first, frames[-1] + 1):
            scene.frame_set(frame)
            if frame not in frames:
                yield "Advancing simulation", (frame - first + 1) / (frames[-1] - first + 1)
                continue
            graph = context.evaluated_depsgraph_get()
            ev = source.evaluated_get(graph)
            mesh = ev.data
            topology = (_indices(mesh.edges, 'vertices', 2),
                        _indices(mesh.loops, 'vertex_index', 1),
                        _indices(mesh.polygons, 'loop_start', 1))
            if rest is None:
                rest = bpy.data.meshes.new_from_object(ev, preserve_all_data_layers=True, depsgraph=graph)
                rest.transform(ev.matrix_world)
                initial = topology
            elif len(mesh.vertices) != len(rest.vertices) or not all(
                    np.array_equal(a, b) for a, b in zip(initial, topology)):
                raise ValueError(f"Mesh topology changed at frame {frame}")
            coords = np.empty((len(mesh.vertices), 3), dtype=np.float32)
            mesh.vertices.foreach_get('co', coords.ravel())
            matrix = np.asarray(ev.matrix_world)
            positions.append(coords @ matrix[:3, :3].T + matrix[:3, 3])
            yield "Sampling mesh", len(positions) / len(frames)
        points = np.asarray(positions)
        complete = True
        return rest, points, initial[0].reshape(-1, 2)
    finally:
        if rest is not None and not complete:
            bpy.data.meshes.remove(rest)
        scene.frame_set(original_frame, subframe=original_subframe)


def sample_mesh(context, source, frames):
    return finish_steps(sample_steps(context, source, frames))


def build_rig(context, name, rest, frames, solution, *, cyclic=False):
    """Create ordinary Blender deform bones, vertex groups and linear action keys."""
    pivots, weights, rotations, translations = solution
    arm = bpy.data.armatures.new(name + " SSDR")
    rig = bpy.data.objects.new(arm.name, arm)
    skin = bpy.data.objects.new(name + " SSDR Skin", rest)
    coll = context.scene.collection
    coll.objects.link(rig)
    coll.objects.link(skin)
    action = None
    active = context.view_layer.objects.active
    try:
        context.view_layer.objects.active = rig
        bpy.ops.object.mode_set(mode='EDIT')
        names = []
        length = max(np.linalg.norm(np.ptp(pivots, axis=0)) * .025, .004)
        for i, pivot in enumerate(pivots):
            bone = arm.edit_bones.new(f"Cloth.{i+1:03d}")
            bone.head = pivot
            bone.tail = pivot + [0, length, 0]
            names.append(bone.name)
        bpy.ops.object.mode_set(mode='OBJECT')
        arm.display_type = 'STICK'
        skin.vertex_groups.clear()
        for b, bone_name in enumerate(names):
            group = skin.vertex_groups.new(name=bone_name)
            for v in np.flatnonzero(weights[:, b] > 0):
                group.add([int(v)], float(weights[v, b]), 'REPLACE')
        skin.parent = rig
        skin.modifiers.new("SSDR Skin", 'ARMATURE').object = rig
        anim = rig.animation_data_create()
        action = bpy.data.actions.new(name + " SSDR Bake")
        if cyclic:
            action.use_frame_range = True
            action.frame_start, action.frame_end = frames[0], frames[-1]
            action.use_cyclic = True
        slot = action.slots.new(rig.id_type, rig.name)
        anim.action, anim.action_slot = action, slot
        bag = action_ensure_channelbag_for_slot(action, slot)
        linear = bpy.types.Keyframe.bl_rna.properties['interpolation'].enum_items['LINEAR'].value
        interpolation = np.full(len(frames), linear, dtype=np.int32)
        for b, bone_name in enumerate(names):
            pb = rig.pose.bones[bone_name]
            quat = np.array([tuple(Matrix(r).to_quaternion()) for r in rotations[:, b]])
            for i in range(1, len(quat)):
                if quat[i-1] @ quat[i] < 0:
                    quat[i] *= -1
            loc = rotations[:, b] @ pivots[b] + translations[:, b] - pivots[b]
            for prop, values in (('location', loc), ('rotation_quaternion', quat)):
                for axis, channel in enumerate(values.T):
                    curve = bag.fcurves.new(pb.path_from_id(prop), index=axis)
                    keys = curve.keyframe_points
                    keys.add(len(frames))
                    keys.foreach_set('co', np.column_stack((frames, channel)).astype('f').ravel())
                    keys.foreach_set('interpolation', interpolation)
                    curve.update()
                    if cyclic:
                        curve.modifiers.new('CYCLES')
        context.view_layer.update()
        return rig, skin
    except Exception:
        if rig.mode == 'EDIT':
            bpy.ops.object.mode_set(mode='OBJECT')
        bpy.data.objects.remove(skin, do_unlink=True)
        bpy.data.objects.remove(rig, do_unlink=True)
        bpy.data.armatures.remove(arm)
        if action:
            bpy.data.actions.remove(action)
        raise
    finally:
        context.view_layer.objects.active = active


class SSDR_Result(bpy.types.PropertyGroup):
    source: PointerProperty(type=bpy.types.Object)
    reference: PointerProperty(type=bpy.types.Object)
    rig: PointerProperty(type=bpy.types.Object)
    skin: PointerProperty(type=bpy.types.Object)
    action: PointerProperty(type=bpy.types.Action)
    written_action: PointerProperty(type=bpy.types.Action)
    written_slot: IntProperty()
    take_slot: IntProperty()
    first: IntProperty()
    last: IntProperty()
    vertices: IntProperty()
    bones: IntProperty()
    iterations: IntProperty()
    rms: FloatProperty()
    p95: FloatProperty()
    peak: FloatProperty()
    peak_frame: IntProperty()
    measured: BoolProperty()
    edit_bone: StringProperty(name="Bone")
    warmup_laps: IntProperty()
    phase_rms: FloatProperty()
    seam_rms: FloatProperty()
    loop_tolerance: FloatProperty()
    source_was_hidden: BoolProperty()
    source_was_render_hidden: BoolProperty()


class SSDR_Settings(bpy.types.PropertyGroup):
    page: EnumProperty(items=(('LIBRARY', "Actions", "Shared SSDR bones for every body action"),
                              ('FIT', "Bake", ""), ('TAKES', "Takes", ""), ('KEYS', "Keyframes", "")),
                       default='LIBRARY', options=set())
    sets: CollectionProperty(type=library.SSDR_ClothSet)
    set_index: IntProperty(min=0)
    source: PointerProperty(name="Source Mesh", type=bpy.types.Object, poll=lambda self, obj: obj.type == 'MESH')
    destination: PointerProperty(name="Target Action", type=bpy.types.Action)
    scene_range: BoolProperty(name="Use Scene Range", default=True)
    first: IntProperty(name="Start", default=1)
    last: IntProperty(name="End", default=72)
    bones: IntProperty(name="Bones", default=128, min=1, max=1024)
    iterations: IntProperty(name="Fit Iterations", default=18, min=1, max=100)
    keep_reference: BoolProperty(name="Keep Sampled Reference", default=True,
                                 description="Store the sampled surfaces in this file for repeatable comparison")
    loop: BoolProperty(name="Loop Bake", description="Use a closed frame range; the end frame repeats the start")
    warmup: IntProperty(name="Minimum Warm-up Laps", min=1, max=64, default=3)
    tolerance: FloatProperty(name="Loop Tolerance", subtype='DISTANCE', precision=5, min=.000001,
                             default=.002, description="Maximum phase and seam RMS displacement before baking")
    results: CollectionProperty(type=SSDR_Result)
    index: IntProperty(min=0)


def show_result(context, result, view='BAKE'):
    """Switch one source and its takes without disturbing other animated meshes."""
    def visible(obj, show):
        if obj and context.view_layer.objects.get(obj.name) == obj:
            obj.hide_set(not show, view_layer=context.view_layer)
            obj.hide_render = not show

    visible(result.source, view == 'SOURCE')
    for item in context.scene.ssdr.results:
        if item.source == result.source:
            visible(item.skin, item == result and view == 'BAKE')
            visible(item.rig, item == result and view == 'BAKE')
            visible(item.reference, item == result and view == 'REFERENCE')


def record_error(item, distances, first):
    item.rms = float(np.sqrt(np.mean(distances ** 2)))
    item.p95, item.peak = float(np.percentile(distances, 95)), float(distances.max())
    item.peak_frame = first + int(distances.argmax()) // distances.shape[1]
    item.measured = True


def make_reference(context, source, rest, frames, positions):
    """Embed the sampled world-space mesh as absolute shape keys in the blend."""
    mesh = rest.copy()
    ref = bpy.data.objects.new(source.name + " SSDR Reference", mesh)
    context.scene.collection.objects.link(ref)
    complete = False
    try:
        basis = ref.shape_key_add(name="Basis")
        keys = mesh.shape_keys
        keys.use_relative = False
        for i, frame in enumerate(frames):
            key = basis if i == 0 else ref.shape_key_add(name=str(frame), from_mix=False)
            key.data.foreach_set("co", np.asarray(positions[i], dtype=np.float32).ravel())
            key.interpolation = 'KEY_LINEAR'
            if i == 0 or i == len(frames) - 1:
                keys.eval_time = key.frame
                keys.keyframe_insert(data_path="eval_time", frame=frame)
            yield "Storing reference", (i + 1) / len(frames)
        anim = keys.animation_data
        curve = anim.action.layers[0].strips[0].channelbag(anim.action_slot).fcurves[0]
        for point in curve.keyframe_points:
            point.interpolation = 'LINEAR'
        curve.update()
        ref.hide_set(True)
        ref.hide_render = True
        complete = True
        return ref
    finally:
        if not complete:
            discard_reference(ref)


def discard_reference(ref):
    mesh = ref.data
    anim = mesh.shape_keys.animation_data if mesh.shape_keys else None
    action = anim.action if anim else None
    bpy.data.objects.remove(ref, do_unlink=True)
    bpy.data.meshes.remove(mesh)
    if action and not action.users:
        bpy.data.actions.remove(action)


def bake_steps(context, source, frames, bones, iterations, hide_source, keep_reference=False,
               *, loop=False, warmup=3, tolerance=.002):
    if len(frames) < 2:
        raise ValueError("Set a range of at least two frames")
    layer = context.view_layer
    if layer.objects.get(source.name) != source or source.hide_viewport:
        raise ValueError("Enable the source mesh in the current view layer")
    hidden = source.hide_get(view_layer=layer)
    rest = None
    reference = None
    rig = None
    try:
        if hidden:
            source.hide_set(False, view_layer=layer)
        if not source.visible_get(view_layer=layer):
            raise ValueError("Enable the source collection in the current view layer")
        if loop:
            from _ssdr_loop import loop_samples
            rest, positions, edges, stats = yield from loop_samples(context, source, frames, warmup, tolerance)
        else:
            rest, positions, edges = yield from sample_steps(context, source, frames)
        solution, distances = yield from fit_steps(positions, edges, bones, iterations)
        if loop:
            _, weights, rotations, translations = solution
            rotations[-1] = rotations[0]
            translations[-1] = translations[0]
            # Report the error of the actual closed action against the raw final lap.
            endpoint = np.zeros_like(positions[0])
            for b in range(weights.shape[1]):
                verts = np.flatnonzero(weights[:, b])
                endpoint[verts] += (positions[0, verts] @ rotations[0, b].T +
                                    translations[0, b]) * weights[verts, b, None]
            distances[-1] = np.linalg.norm(endpoint - positions[-1], axis=1)
        if keep_reference:
            reference = yield from make_reference(context, source, rest, frames, positions)
        yield "Writing bone animation", 0.
        cfg = context.scene.ssdr
        rig, skin = build_rig(context, source.name, rest, frames, solution, cyclic=loop)
    finally:
        if reference is not None and rig is None:
            discard_reference(reference)
        if hidden:
            source.hide_set(True, view_layer=layer)
        if rest is not None and not rest.users:
            bpy.data.meshes.remove(rest)
    previous_take = next((t for t in cfg.results if t.source == source and t.iterations > 0), None)
    source_visibility = ((previous_take.source_was_hidden, previous_take.source_was_render_hidden)
                         if previous_take else (hidden, source.hide_render))
    item = cfg.results.add()
    item.source_was_hidden, item.source_was_render_hidden = source_visibility
    item.name = rig.animation_data.action.name
    item.source, item.rig, item.skin, item.action = source, rig, skin, rig.animation_data.action
    item.reference = reference
    item.first, item.last = frames[0], frames[-1]
    item.vertices, item.bones, item.iterations = positions.shape[1], bones, iterations
    if loop:
        item.warmup_laps, item.phase_rms, item.seam_rms = stats['warmup'], stats['drift'], stats['seam']
        item.loop_tolerance = tolerance
    record_error(item, distances, frames[0])
    item.edit_bone = rig.pose.bones[0].name
    cfg.source, cfg.index = source, len(cfg.results) - 1
    cfg.page = 'TAKES'
    if hide_source:
        show_result(context, item)
    for selected in context.selected_objects:
        selected.select_set(False)
    rig.select_set(True)
    layer.objects.active = rig
    return item


_job = None


class OBJECT_OT_bake_ssdr(bpy.types.Operator):
    """Fit rigid bones and sparse skin weights to the evaluated mesh over the scene frame range"""
    bl_idname = "object.bake_ssdr"
    bl_label = "Bake Mesh Animation to Bones (SSDR)"
    bl_options = {'REGISTER', 'UNDO'}

    bones: IntProperty(name="Bones", default=128, min=1, max=1024)
    iterations: IntProperty(name="Fit Iterations", default=18, min=1, max=100)
    hide_source: BoolProperty(name="Hide Source After Bake", default=True)
    loop: BoolProperty(name="Loop Bake", default=False)
    warmup: IntProperty(name="Minimum Warm-up Laps", min=1, max=64, default=3)
    tolerance: FloatProperty(name="Loop Tolerance", subtype='DISTANCE', precision=5, min=.000001, default=.002)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj and obj.type == 'MESH' and context.mode == 'OBJECT' and _job is None

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self)

    def draw(self, context):
        for key in ('bones', 'iterations', 'hide_source', 'loop'):
            self.layout.prop(self, key)
        if self.loop:
            self.layout.prop(self, 'warmup')
            self.layout.prop(self, 'tolerance')

    def execute(self, context):
        obj, scene = context.active_object, context.scene
        first, last = bake_range(scene, self.loop)
        frames = range(first, last + 1)
        try:
            item = finish_steps(bake_steps(context, obj, frames, self.bones, self.iterations, self.hide_source,
                                           loop=self.loop, warmup=self.warmup, tolerance=self.tolerance))
        except (ValueError, RuntimeError, MemoryError, np.linalg.LinAlgError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        self.report({'INFO'}, f"Baked {len(frames)} frames to {item.bones} bones on {item.skin.name}")
        return {'FINISHED'}


def draw_bake(self, context):
    self.layout.operator(OBJECT_OT_bake_ssdr.bl_idname)


def bake_range(scene, loop):
    if loop and scene.use_preview_range:
        return scene.frame_preview_start, scene.frame_preview_end
    return scene.frame_start, scene.frame_end


def selected_result(context):
    cfg = context.scene.ssdr
    return cfg.results[cfg.index] if cfg.index < len(cfg.results) else None


class SSDRJob:
    bl_options = {'UNDO', 'BLOCKING'}

    def execute(self, context):
        try:
            finish_steps(self.steps(context))
        except (RuntimeError, ValueError, MemoryError, np.linalg.LinAlgError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}

    def invoke(self, context, event):
        global _job
        if context.screen.is_animation_playing:
            bpy.ops.screen.animation_cancel(restore_frame=False)
        self._steps = self.steps(context)
        self._stage, self._fraction = "Sampling mesh", 0.
        self._wm = context.window_manager
        self._timer = self._wm.event_timer_add(.025, window=context.window)
        self._scene, self._layer = context.scene, context.view_layer
        _job = self
        self._wm.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        global _job
        if _job is self:
            try:
                self._steps.close()
            finally:
                self._wm.event_timer_remove(self._timer)
                _job = None
                if context.area:
                    context.area.tag_redraw()

    def modal(self, context, event):
        if (_job is not self or event.type == 'ESC' or context.scene != self._scene or
                context.view_layer != self._layer):
            self.cancel(context)
            return {'CANCELLED'}
        if event.type != 'TIMER':
            return {'RUNNING_MODAL'}
        try:
            end = time.perf_counter() + .035
            while time.perf_counter() < end:
                self._stage, self._fraction = next(self._steps)
        except StopIteration:
            self.cancel(context)
            self.report({'INFO'}, self.bl_label)
            return {'FINISHED'}
        except Exception as error:
            self.cancel(context)
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        context.area.tag_redraw()
        return {'RUNNING_MODAL'}


class SSDR_OT_bake(SSDRJob, bpy.types.Operator):
    """Sample the source and create a new editable take. Press Esc to cancel"""
    bl_idname = "ssdr.bake"
    bl_label = "Bake to Animation"

    @classmethod
    def poll(cls, context):
        return _job is None and context.mode == 'OBJECT' and context.scene.ssdr.source is not None

    def steps(self, context):
        s = context.scene
        cfg = s.ssdr
        first, last = bake_range(s, cfg.loop) if cfg.scene_range else (cfg.first, cfg.last)
        return bake_steps(context, cfg.source, range(first, last + 1), cfg.bones, cfg.iterations,
                          True, cfg.keep_reference, loop=cfg.loop, warmup=cfg.warmup, tolerance=cfg.tolerance)


class SSDR_OT_measure(SSDRJob, bpy.types.Operator):
    """Compare the evaluated skin with a fresh sample of the source over this take"""
    bl_idname = "ssdr.measure"
    bl_label = "Measure Current Animation"

    @classmethod
    def poll(cls, context):
        item = selected_result(context)
        return bool(_job is None and context.mode == 'OBJECT' and item and item.source and item.skin)

    def steps(self, context):
        item = selected_result(context)
        source, skin = item.reference or item.source, item.skin
        scene, layer = context.scene, context.view_layer
        for obj in (source, skin):
            if layer.objects.get(obj.name) != obj or obj.hide_viewport:
                raise ValueError("Enable the source and result in the current view layer")
        hidden = [obj for obj in (source, skin) if obj.hide_get(view_layer=layer)]
        frame, subframe = scene.frame_current, scene.frame_subframe
        frames = range(item.first, item.last + 1)
        rest = None
        try:
            for obj in hidden:
                obj.hide_set(False, view_layer=layer)
            if item.warmup_laps and not item.reference:
                from _ssdr_loop import loop_samples
                rest, reference, edges, _ = yield from loop_samples(
                    context, source, frames, item.warmup_laps, item.loop_tolerance)
            else:
                rest, reference, edges = yield from sample_steps(context, source, frames)
            errors = np.empty(reference.shape[:2])
            for i, current in enumerate(frames):
                scene.frame_set(current)
                ev = skin.evaluated_get(context.evaluated_depsgraph_get())
                if (len(ev.data.vertices) != reference.shape[1] or
                        not np.array_equal(_indices(ev.data.edges, 'vertices', 2), edges.ravel())):
                    raise ValueError(f"Source and result topology differ at frame {current}")
                coords = np.empty((reference.shape[1], 3), dtype=np.float32)
                ev.data.vertices.foreach_get('co', coords.ravel())
                world = np.asarray(ev.matrix_world)
                errors[i] = np.linalg.norm(coords @ world[:3, :3].T + world[:3, 3] - reference[i], axis=1)
                yield "Measuring animation", (i + 1) / len(frames)
            record_error(item, errors, item.first)
        finally:
            if rest is not None:
                bpy.data.meshes.remove(rest)
            for obj in hidden:
                obj.hide_set(True, view_layer=layer)
            scene.frame_set(frame, subframe=subframe)


class SSDR_OT_link_take(bpy.types.Operator):
    """Add the active baked skin or its armature to the take list"""
    bl_idname = "ssdr.link_take"
    bl_label = "Link Existing Bake"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return bool(_job is None and context.active_object and context.mode == 'OBJECT')

    def execute(self, context):
        cfg = context.scene.ssdr
        obj = context.active_object
        rig = (obj if obj and obj.type == 'ARMATURE' else
               obj.find_armature() if obj and obj.type == 'MESH' else None)
        if not rig or not rig.animation_data or not rig.animation_data.action:
            self.report({'ERROR'}, "Select a baked skin or an animated armature")
            return {'CANCELLED'}
        skins = [ob for ob in context.scene.objects if ob.type == 'MESH' and ob.find_armature() == rig]
        skin = obj if obj in skins else skins[0] if len(skins) == 1 else None
        source = cfg.source or context.scene.objects.get(rig.get("source_object", ""))
        if not skin or not source or source.type != 'MESH' or source == skin:
            self.report({'ERROR'}, "Choose the source mesh and select its baked skin")
            return {'CANCELLED'}
        for index, existing in enumerate(cfg.results):
            if existing.skin == skin and existing.rig == rig:
                cfg.index = index
                return {'FINISHED'}
        action = rig.animation_data.action
        item = cfg.results.add()
        item.source, item.rig, item.skin, item.action = source, rig, skin, action
        item.name = action.name
        item.first, item.last = int(np.floor(action.frame_range[0])), int(np.ceil(action.frame_range[1]))
        item.bones, item.vertices = len(rig.data.bones), len(skin.data.vertices)
        item.edit_bone = rig.pose.bones[0].name if rig.pose.bones else ""
        cfg.index, cfg.source = len(cfg.results) - 1, source
        return {'FINISHED'}


def clear_written_action(item):
    action = item.written_action
    slot = next((s for s in action.slots if s.handle == item.written_slot), None) if action else None
    if slot:
        if not action.is_editable or any(user != item.rig for user in slot.users()):
            raise ValueError("The SSDR slot is linked or is being used by another object")
        ad = item.rig.animation_data if item.rig else None
        if ad and ad.action == action and ad.action_slot == slot:
            ad.action = item.action
            if item.action:
                ad.action_slot = next((s for s in item.action.slots if s.handle == item.take_slot), None)
        action.slots.remove(slot)
    item.written_action = None
    item.written_slot = 0


class SSDR_OT_write_action(bpy.types.Operator):
    """Write this take's bone curves into a separate slot of the target action"""
    bl_idname = "ssdr.write_action"
    bl_label = "Write to Target Action"
    bl_options = {'UNDO'}
    remove: BoolProperty(default=False, options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        item = selected_result(context)
        return bool(_job is None and item and item.rig and item.action and context.mode == 'OBJECT')

    def execute(self, context):
        cfg, item = context.scene.ssdr, selected_result(context)
        if self.remove:
            try:
                clear_written_action(item)
            except ValueError as exc:
                self.report({'ERROR'}, str(exc))
                return {'CANCELLED'}
            return {'FINISHED'}
        target, ad = cfg.destination, item.rig.animation_data
        if not target or not target.is_editable or target == item.action or item.written_action:
            self.report({'ERROR'}, "Choose another editable target action or clear the previous slot")
            return {'CANCELLED'}
        if not ad or ad.action != item.action or not ad.action_slot:
            self.report({'ERROR'}, "The selected take must be active on its armature")
            return {'CANCELLED'}
        bags = [bag for layer in ad.action.layers for strip in layer.strips
                if (bag := strip.channelbag(ad.action_slot)) and len(bag.fcurves)]
        if len(bags) != 1:
            self.report({'ERROR'}, "Expected a baked take with one keyframe channelbag")
            return {'CANCELLED'}
        previous_slot = ad.action_slot
        slot = target.slots.new('OBJECT', item.rig.name)
        try:
            dest = action_ensure_channelbag_for_slot(target, slot)
            for curve in bags[0].fcurves:
                dest.fcurves.new_from_fcurve(curve)
            item.take_slot = previous_slot.handle
            ad.action, ad.action_slot = target, slot
            item.written_action, item.written_slot = target, slot.handle
        except Exception:
            ad.action, ad.action_slot = item.action, previous_slot
            target.slots.remove(slot)
            raise
        return {'FINISHED'}


class SSDR_OT_clear(bpy.types.Operator):
    """Clear the selected bake and restore its source; linked takes are only unlisted"""
    bl_idname = "ssdr.clear"
    bl_label = "Clear Bake"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return _job is None and context.mode == 'OBJECT' and selected_result(context) is not None

    def invoke(self, context, event):
        return context.window_manager.invoke_confirm(self, event)

    def execute(self, context):
        cfg = context.scene.ssdr
        item = cfg.results[cfg.index]
        if item.written_action:
            try:
                clear_written_action(item)
            except ValueError as exc:
                self.report({'ERROR'}, str(exc))
                return {'CANCELLED'}
        source, action = item.source, item.action
        generated = item.iterations > 0
        hidden, render_hidden = item.source_was_hidden, item.source_was_render_hidden
        objects = {o for o in (item.skin, item.rig, item.reference) if o}
        data = {o.data for o in objects}
        actions = {action} if action else set()
        if item.reference:
            keys = item.reference.data.shape_keys
            if keys and keys.animation_data and keys.animation_data.action:
                actions.add(keys.animation_data.action)
        cfg.results.remove(cfg.index)
        cfg.index = min(cfg.index, max(0, len(cfg.results)-1))
        if not generated:
            return {'FINISHED'}
        shared = {obj for scene in bpy.data.scenes for take in scene.ssdr.results
                  for obj in (take.source, take.skin, take.rig, take.reference) if obj in objects}
        # Keep external relationships, including a rig used by another skinned mesh.
        users = bpy.data.user_map(subset=objects)
        for ob in objects:
            if len(ob.users_scene) > 1 or ob.use_fake_user or any(
                    u not in objects and not isinstance(u, (bpy.types.Collection, bpy.types.Scene))
                    for u in users.get(ob, ())):
                shared.add(ob)
        for ob in list(shared):
            shared.update(candidate for candidate in objects if ob in users.get(candidate, ()))
        for ob in objects - shared:
            bpy.data.objects.remove(ob, do_unlink=True)
        for block in data:
            if not block.users:
                collection = bpy.data.meshes if isinstance(block, bpy.types.Mesh) else bpy.data.armatures
                collection.remove(block)
        for act in actions:
            if not act.users:
                bpy.data.actions.remove(act)
        if source and context.view_layer.objects.get(source.name) == source:
            other = next((i for i,take in enumerate(cfg.results) if take.source == source and take.skin and take.rig), None)
            if other is not None:
                cfg.index = other
                show_result(context, cfg.results[other])
                active = cfg.results[other].rig
            else:
                source.hide_set(hidden)
                source.hide_render = render_hidden
                active = source
            if not active.hide_get():
                active.select_set(True)
                context.view_layer.objects.active = active
        return {'FINISHED'}


@persistent
def _cancel_before_load(_):
    if _job is not None:
        _job.cancel(bpy.context)


class SSDR_OT_preview(bpy.types.Operator):
    """Show the source simulation or this take in the scene"""
    bl_idname = "ssdr.preview"
    bl_label = "Switch Preview"
    bl_options = {'UNDO'}

    view: EnumProperty(items=(('SOURCE', "Source", ""), ('REFERENCE', "Sampled Reference", ""),
                              ('BAKE', "Bone Animation", "")))

    @classmethod
    def poll(cls, context):
        item = selected_result(context)
        return bool(_job is None and item and item.source and item.skin and item.rig and context.mode == 'OBJECT')

    def execute(self, context):
        result = selected_result(context)
        if self.view == 'REFERENCE' and not result.reference:
            self.report({'ERROR'}, "This take has no sampled reference")
            return {'CANCELLED'}
        show_result(context, result, self.view)
        return {'FINISHED'}


class SSDR_OT_key_bone(bpy.types.Operator):
    """Edit location and rotation keys for this bone at the current frame"""
    bl_idname = "ssdr.key_bone"
    bl_label = "Key Bone Transform"
    bl_options = {'UNDO'}
    remove: BoolProperty(default=False, options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        item = selected_result(context)
        return bool(_job is None and item and item.rig and item.rig.animation_data and
                    item.action and (item.rig.animation_data.action == item.action or
                    (item.written_action and item.rig.animation_data.action == item.written_action and
                     item.rig.animation_data.action_slot_handle == item.written_slot)) and
                    item.edit_bone in item.rig.pose.bones)

    def execute(self, context):
        item = selected_result(context)
        pb = item.rig.pose.bones[item.edit_bone]
        rotation = rotation_property(pb)
        if self.remove:
            removed = False
            for prop in ("location", rotation):
                removed |= pb.keyframe_delete(data_path=prop)
            if not removed:
                self.report({'INFO'}, "No transform keys at this frame")
                return {'CANCELLED'}
        else:
            pb.keyframe_insert(data_path="location", group=pb.name)
            pb.keyframe_insert(data_path=rotation, group=pb.name)
        return {'FINISHED'}


def rotation_property(pb):
    if pb.rotation_mode == 'QUATERNION':
        return "rotation_quaternion"
    if pb.rotation_mode == 'AXIS_ANGLE':
        return "rotation_axis_angle"
    return "rotation_euler"


class SSDR_OT_frame(bpy.types.Operator):
    bl_idname = "ssdr.set_frame"
    bl_label = "Go to Frame"

    frame: IntProperty()

    def execute(self, context):
        context.scene.frame_set(self.frame)
        return {'FINISHED'}


class SSDR_HT_header(bpy.types.Header):
    bl_space_type = 'SSDR'

    def draw(self, context):
        layout = self.layout
        layout.template_header()
        layout.label(text="SSDR", icon='ARMATURE_DATA')
        layout.separator_spacer()
        row = layout.row(align=True)
        row.enabled = _job is None
        playing = context.screen.is_animation_playing
        row.operator("screen.animation_play", text="", icon='PAUSE' if playing else 'PLAY')
        row.prop(context.scene, "frame_current", text="")


class SSDRPanel:
    bl_space_type = 'SSDR'
    bl_region_type = 'WINDOW'


class SSDR_PT_navigation(SSDRPanel, bpy.types.Panel):
    bl_label = "SSDR"
    bl_options = {'HIDE_HEADER'}
    bl_order = -1

    def draw(self, context):
        self.layout.prop(context.scene.ssdr, "page", expand=True)
        if _job is not None:
            self.layout.progress(factor=_job._fraction, text=bpy.app.translations.pgettext_iface(_job._stage))
            self.layout.label(text="Esc to cancel")


class SSDR_PT_library(SSDRPanel, bpy.types.Panel):
    bl_label = "Body Actions"

    @classmethod
    def poll(cls, context):
        return context.scene.ssdr.page == 'LIBRARY'

    def draw(self, context):
        library.draw_library(self.layout, context)


class SSDR_PT_library_settings(SSDRPanel, bpy.types.Panel):
    bl_label = "Cloth Set"
    bl_order = 1
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        return context.scene.ssdr.page == 'LIBRARY' and library.active_set(context) is not None

    def draw(self, context):
        library.draw_settings(self.layout, context)


class SSDR_PT_input(SSDRPanel, bpy.types.Panel):
    bl_label = "Source and Sampling"

    @classmethod
    def poll(cls, context):
        return context.scene.ssdr.page == 'FIT'

    def draw(self, context):
        cfg = context.scene.ssdr
        layout = self.layout
        layout.enabled = _job is None
        layout.use_property_split = True
        layout.prop(cfg, "source")
        if cfg.source:
            for mod in cfg.source.modifiers:
                if mod.type == 'CLOTH':
                    layout.prop(mod, "show_viewport", text=mod.name)
        layout.prop(cfg, "scene_range")
        if cfg.scene_range:
            row = layout.row(align=True)
            preview = cfg.loop and context.scene.use_preview_range
            row.prop(context.scene, "frame_preview_start" if preview else "frame_start")
            row.prop(context.scene, "frame_preview_end" if preview else "frame_end")
        else:
            row = layout.row(align=True)
            row.prop(cfg, "first")
            row.prop(cfg, "last")


class SSDR_PT_fit(SSDRPanel, bpy.types.Panel):
    bl_label = "Bone Fitting"
    bl_order = 1

    @classmethod
    def poll(cls, context):
        return context.scene.ssdr.page == 'FIT'

    def draw(self, context):
        cfg = context.scene.ssdr
        col = self.layout.column()
        col.use_property_split = True
        col.enabled = _job is None
        col.prop(cfg, "bones")
        col.prop(cfg, "iterations")
        col.prop(cfg, "keep_reference")
        col.prop(cfg, "loop")
        if cfg.loop:
            col.prop(cfg, "warmup")
            col.prop(cfg, "tolerance")
        if context.mode != 'OBJECT':
            col.operator("object.mode_set", text="Switch to Object Mode").mode = 'OBJECT'
        col.operator("ssdr.bake", icon='ACTION')


class SSDR_PT_takes(SSDRPanel, bpy.types.Panel):
    bl_label = "Animation Takes"
    bl_order = 2

    @classmethod
    def poll(cls, context):
        return context.scene.ssdr.page == 'TAKES'

    def draw(self, context):
        cfg = context.scene.ssdr
        layout = self.layout
        layout.enabled = _job is None
        item = selected_result(context)
        layout.operator("ssdr.link_take", icon='LINKED')
        if not cfg.results:
            layout.label(text="Bake a take to compare and edit its animation")
            return
        layout.template_list("UI_UL_list", "ssdr_takes", cfg, "results", cfg, "index", rows=3)
        layout.operator("ssdr.clear", icon='TRASH')
        if not item:
            return
        if not (item.source and item.skin and item.rig):
            layout.label(text="A source or result object was removed", icon='INFO')
            return
        if item.written_action:
            layout.label(text=item.written_action.name, icon='ACTION', translate=False)
            layout.operator("ssdr.write_action", text="Clear Written Slot", icon='X').remove = True
        else:
            layout.prop(cfg, "destination")
            row = layout.row()
            row.enabled = cfg.destination is not None
            row.operator("ssdr.write_action", icon='ACTION')
        row = layout.row(align=True)
        row.operator("ssdr.preview", text="Live Source", icon='MESH_DATA',
                     depress=item.source.visible_get(view_layer=context.view_layer)).view = 'SOURCE'
        if item.reference:
            row.operator("ssdr.preview", text="Sampled Reference", icon='SHAPEKEY_DATA',
                         depress=item.reference.visible_get(view_layer=context.view_layer)).view = 'REFERENCE'
        row.operator("ssdr.preview", text="Bone Animation", icon='ARMATURE_DATA',
                     depress=item.skin.visible_get(view_layer=context.view_layer)).view = 'BAKE'
        iface = bpy.app.translations.pgettext_iface
        layout.label(text=f"{item.source.name}   ·   {item.bones} {iface('Bones')}   ·   "
                          f"{item.vertices:,} {iface('Vertices')}", translate=False)
        if item.warmup_laps:
            layout.label(text=iface("Warm-up laps") + f": {item.warmup_laps}   ·   " +
                         iface("Seam RMS") + f": {item.seam_rms * context.scene.unit_settings.scale_length * 1000:.2f} mm")
        row = layout.row(align=True)
        row.operator("ssdr.set_frame", text=str(item.first), icon='REW').frame = item.first
        row.operator("ssdr.set_frame", text=str(item.last), icon='FF').frame = item.last
        layout.operator("ssdr.measure", icon='DRIVER_DISTANCE')
        if not item.measured:
            return
        layout.label(text="Last measured vertex error")
        mm = 1000 * context.scene.unit_settings.scale_length
        layout.label(text=f"RMS  {item.rms*mm:.2f} mm     P95  {item.p95*mm:.2f} mm")
        row = layout.row(align=True)
        row.label(text=f"Max  {item.peak*mm:.2f} mm")
        row.operator("ssdr.set_frame", text=bpy.app.translations.pgettext_iface("Worst Frame") + f"  {item.peak_frame}").frame = item.peak_frame


class SSDR_PT_keys(SSDRPanel, bpy.types.Panel):
    bl_label = "Bone Keyframes"
    bl_order = 3

    @classmethod
    def poll(cls, context):
        return context.scene.ssdr.page == 'KEYS'

    def draw(self, context):
        item = selected_result(context)
        layout = self.layout
        if not item or not item.rig:
            layout.label(text="Bake a take to compare and edit its animation")
            return
        cfg = context.scene.ssdr
        layout.template_list("UI_UL_list", "ssdr_keys", cfg, "results", cfg, "index", rows=2)
        layout.enabled = _job is None
        layout.use_property_split = True
        layout.prop_search(item, "edit_bone", item.rig.pose, "bones")
        pb = item.rig.pose.bones.get(item.edit_bone)
        if pb:
            col = layout.column()
            col.enabled = SSDR_OT_key_bone.poll(context)
            col.prop(pb, "location")
            col.prop(pb, rotation_property(pb))
            row = col.row(align=True)
            row.operator("ssdr.key_bone", icon='KEY_HLT').remove = False
            row.operator("ssdr.key_bone", text="Delete Key", icon='KEY_DEHLT').remove = True


_core_classes = (*library.classes, SSDR_Result, SSDR_Settings, OBJECT_OT_bake_ssdr, *library.operators,
                 *library.panels)
_editor_classes = (SSDR_OT_bake, SSDR_OT_measure, SSDR_OT_link_take, SSDR_OT_write_action, SSDR_OT_clear, SSDR_OT_preview,
                   SSDR_OT_key_bone, SSDR_OT_frame, SSDR_HT_header,
                   SSDR_PT_navigation, SSDR_PT_library, SSDR_PT_library_settings,
                   SSDR_PT_input, SSDR_PT_fit, SSDR_PT_takes, SSDR_PT_keys)

_zh = {
    "Target Action": "目标动作", "Write to Target Action": "写入目标动作", "Clear Written Slot": "清除写入的动画槽",
    "Bake to Animation": "烘焙到动画", "Clear Bake": "清除烘焙", "Loop Bake": "循环烘焙",
    "Minimum Warm-up Laps": "最少预热圈数", "Loop Tolerance": "循环收敛容差",
    "Warming up loop": "正在预热循环", "Warm-up laps": "预热圈数", "Seam RMS": "首尾均方根误差",
    "Source and Sampling": "源网格与采样", "Source Mesh": "源网格", "Use Scene Range": "使用场景帧范围",
    "Bone Fitting": "骨骼拟合", "Fit Iterations": "拟合迭代次数", "Bake New Take": "烘焙新版本",
    "Keep Sampled Reference": "保存采样参考", "Sampled Reference": "采样参考", "Storing reference": "正在保存参考网格",
    "Takes": "动画版本", "Live Source": "源网格",
    "Animation Takes": "动画版本", "Link Existing Bake": "关联已有骨骼动画",
    "Bake a take to compare and edit its animation": "烘焙或关联已有动画后，即可对比和编辑",
    "Bone Animation": "骨骼动画", "Measure Current Animation": "测量当前动画",
    "Last measured vertex error": "最近一次测量的顶点误差", "Worst Frame": "最大误差帧",
    "Bone Keyframes": "骨骼关键帧", "Key Bone Transform": "插入骨骼变换关键帧",
    "Switch to Object Mode": "切换到物体模式", "Delete Key": "删除关键帧",
    "Esc to cancel": "按 Esc 取消", "Sampling mesh": "正在采样网格", "Placing bones": "正在布置骨骼",
    "Advancing simulation": "正在推进模拟", "Initializing transforms": "正在初始化骨骼变换",
    "Fitting animation": "正在拟合动画", "Writing bone animation": "正在写入骨骼动画",
    "Measuring animation": "正在测量动画误差", "A source or result object was removed": "源对象或结果对象已移除",
    "Actions": "动作", "Body Actions": "角色动作", "SSDR Cloth": "SSDR 布料", "Cloth Set": "布料组",
    "New Cloth Set": "新建布料组", "Remove Cloth Set": "移除布料组", "Add Rig Actions": "添加骨架动作",
    "Remove Action": "移除动作", "Select Actions": "勾选动作", "Bake Ticked Actions": "烘焙勾选的动作",
    "Bake This Action": "烘焙此动作", "Clear Bakes": "清除烘焙", "Revert to Previous Bake": "恢复上一次烘焙",
    "Rebuild Shared Bones": "重建共享骨骼", "Toggle SSDR / Original": "切换 SSDR / 原始布料",
    "Original": "原始布料", "Body Action": "角色动作", "Bone Prefix": "骨骼前缀", "Cache Folder": "缓存文件夹",
    "Character Rig": "角色骨架", "Cloth Mesh": "布料网格", "Display": "显示", "Include": "包含",
    "Loop": "循环", "Preroll": "预滚帧数", "Parent Bone": "父骨骼", "Parallel Simulations": "并行模拟数",
    "Simulate Again": "重新模拟", "Only Selected Action": "仅选中的动作", "Skin Fit Frames": "蒙皮拟合帧数",
    "Simulating cloth": "正在模拟布料", "Preparing": "正在准备",
    "Select the cloth mesh and add a cloth set": "选中布料网格后新建布料组",
    "The parent bone is missing from the rig": "骨架中缺少父骨骼",
    "Travel": "行进", "In Place": "原地", "From Feet": "按脚估算", "Manual": "手动",
    "Contact Bones": "着地骨骼", "Travel Air Drag": "行进空气阻力", "Set the contact bones in the settings": "请在设置中填写着地骨骼",
}


def register():
    bpy.app.translations.register(__name__, {"zh_HANS": {
        (ctx, key): value for key, value in _zh.items() for ctx in ("*", "Operator")
    }})
    for cls in _core_classes:
        bpy.utils.register_class(cls)
    bpy.types.Scene.ssdr = PointerProperty(type=SSDR_Settings)
    if hasattr(bpy.types, "SpaceSSDR"):
        for cls in _editor_classes:
            bpy.utils.register_class(cls)
    bpy.app.handlers.load_pre.append(_cancel_before_load)
    bpy.types.VIEW3D_MT_object_animation.append(draw_bake)
    library.register_handlers()


def unregister():
    _cancel_before_load(None)
    library.unregister_handlers()
    bpy.app.handlers.load_pre.remove(_cancel_before_load)
    bpy.types.VIEW3D_MT_object_animation.remove(draw_bake)
    if hasattr(bpy.types, "SpaceSSDR"):
        for cls in reversed(_editor_classes):
            bpy.utils.unregister_class(cls)
    del bpy.types.Scene.ssdr
    for cls in reversed(_core_classes):
        bpy.utils.unregister_class(cls)
    bpy.app.translations.unregister(__name__)
