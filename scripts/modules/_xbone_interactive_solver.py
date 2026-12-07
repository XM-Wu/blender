# SPDX-License-Identifier: GPL-2.0-or-later
"""Drive an isolated dynamics rig from editable pose channels in the working file."""
import math

import bpy
import numpy as np
from bpy_extras.anim_utils import action_get_channelbag_for_slot
from mathutils import Matrix

import xbone_dynamics as xb


def _remove_object(obj):
    try:
        bpy.data.objects.remove(obj, do_unlink=True)
    except ReferenceError:
        pass  # The scene or this ID may already have been removed by undo.


def _bases(rig):
    data = np.empty((len(rig.pose.bones), 4, 4), np.float32)
    rig.pose.bones.foreach_get('matrix_basis', data.ravel())
    return data.transpose(0, 2, 1)


class PoseInputs:
    """Place hand edits before the copied rig's authored constraints and solver.

    At the editor frame, the difference between authored and hand-posed local
    channels is known directly. Between independent animation samples, compose
    new edits with that difference instead of replacing the playing animation.
    """
    def __init__(self, source_rig, clone_rig, source_scene, clone_scene, *, object_map=None):
        self.source_rig, self.rig = source_rig, clone_rig
        self.source_scene, self.scene = source_scene, clone_scene
        mapping = dict(object_map or ())
        mapping[source_rig] = clone_rig
        self.objects = [(src, dst) for src, dst in mapping.items()
                        if src != dst and isinstance(src, bpy.types.Object) and isinstance(dst, bpy.types.Object)]
        self.names = [b.name for b in source_rig.pose.bones]
        self.previous = _bases(source_rig)
        self.previous_objects = [src.matrix_basis.copy() for src, _ in self.objects]
        self.editor_frame = self._frame()
        self.proxies = {}
        self.root = None
        self.properties = []
        self.property_drivers = {}
        for src, dst in [*self.objects, *((b, clone_rig.pose.bones[b.name]) for b in source_rig.pose.bones)]:
            for key in src.keys():
                if key != '_RNA_UI' and isinstance(src[key], (bool, int, float, str)):
                    self.properties.append([src, dst, key, src[key]])
        self.first = True
        self.live = None

    def _frame(self):
        return self.source_scene.frame_current, self.source_scene.frame_subframe

    def _empty_root(self):
        if self.root is None:
            self.root = bpy.data.objects.new("Preview Input Basis", None)
            self.root.is_runtime_data = True
        return self.root

    def _set(self, index, owner, correction):
        current = self.proxies.get(index)
        if np.allclose(correction, np.eye(4), atol=1e-6, rtol=0.):
            if current is None:
                return False
            # Keep a returned channel's offset as identity. Removing and re-adding the
            # constraint and its target rebuilds the private graph's relations, which
            # costs a full-rig rebuild per crossing while a control is dragged.
            correction = Matrix.Identity(4)
        if current is None:
            obj = bpy.data.objects.new("Preview Input Offset", None)
            obj.is_runtime_data = True
            obj.parent = self._empty_root()
            con = owner.constraints.new('COPY_TRANSFORMS')
            con.name = "Preview Manual Input"
            con.target = obj
            con.owner_space = 'LOCAL'
            con.target_space = 'WORLD'
            con.mix_mode = 'BEFORE_FULL'
            owner.constraints.move(len(owner.constraints)-1, 0)
            self.proxies[index] = (owner, con, obj)
        else:
            obj = current[2]
            if obj.matrix_parent_inverse == correction:
                return False
        obj.matrix_parent_inverse = correction
        return True

    def _change(self, index, owner, new, old, relative):
        delta = new @ old.inverted_safe()
        if relative and index in self.proxies:
            delta = delta @ self.proxies[index][2].matrix_parent_inverse
        return self._set(index, owner, delta)

    def _sync_properties(self, graph, compare_input, source_time):
        changed = False
        if source_time != self.editor_frame:
            for owner, path, _ in self.property_drivers.values():
                owner.driver_remove(path)
                changed = True
            self.property_drivers.clear()
        for i, entry in enumerate(self.properties):
            src, dst, key, previous = entry
            value = src.get(key)
            entry[-1] = value
            if value is None:
                continue
            if compare_input and (self.first or self.live is False or source_time != self.editor_frame):
                obj = dst.id_data.evaluated_get(graph)
                sampled = obj.pose.bones[dst.name] if isinstance(dst, bpy.types.PoseBone) else obj
                edit = value != sampled.get(key)
            else:
                edit = value != previous and source_time == self.editor_frame
            if not edit:
                continue
            if i in self.property_drivers:
                self.root[self.property_drivers[i][2]] = value
                self.root.update_tag()
            else:
                path = '["' + bpy.utils.escape_identifier(key) + '"]'
                full = path if dst == dst.id_data else dst.path_from_id() + path
                anim = dst.id_data.animation_data
                if anim and anim.drivers.find(full):
                    continue  # Mirror the input to an authored driver, not its output.
                clips = []
                if anim and isinstance(value, (int, float)):
                    if anim.action:
                        clips.append((anim.action, anim.action_slot))
                    clips.extend((s.action, s.action_slot) for track in anim.nla_tracks for s in track.strips if s.action)
                if any(bag and bag.fcurves.find(full) for action, slot in clips if slot
                       for bag in [action_get_channelbag_for_slot(action, slot)]):
                    root = self._empty_root()
                    field = "control_" + str(i)
                    root[field] = value
                    driver = dst.driver_add(path).driver
                    driver.type = 'AVERAGE'
                    target = driver.variables.new().targets[0]
                    target.id = root
                    target.data_path = '["' + field + '"]'
                    self.property_drivers[i] = (dst, path, field)
                else:
                    dst[key] = value
                    dst.id_data.update_tag()
            changed = True
        if changed:
            graph.update()
        return changed

    def sync(self, frame, live_pose=True, *, graph=None):
        graph = graph if graph is not None else self.scene.view_layers[0].depsgraph
        current = _bases(self.source_rig)
        if len(current) != len(self.names):
            raise RuntimeError("Armature topology changed during dynamics preview")
        source_time = self._frame()
        compare_input = live_pose and frame == source_time[0]
        # A slider may already drive the local channel below. Evaluate it first
        # so the same change is not also applied as an extra transform.
        properties_changed = self._sync_properties(graph, compare_input, source_time)
        dirty = self.first or self.live != live_pose or source_time != self.editor_frame or not np.array_equal(current, self.previous)
        refreshed = False
        if dirty:
            if compare_input:
                baseline = _bases(self.rig.evaluated_get(graph))
                # Also return an existing override to identity if the user
                # restores a channel or scrubs past an unkeyed change.
                rows = set(np.flatnonzero(np.max(np.abs(current - baseline), axis=(1, 2)) > 2e-6))
                rows.update(key for key in self.proxies if key >= 0)
            elif source_time == self.editor_frame:
                baseline = self.previous
                rows = np.flatnonzero(np.any(current != baseline, axis=(1, 2)))
            else:
                # Evaluating an animation in the editor is not a hand edit.
                rows = ()
            for index in rows:
                owner = self.rig.pose.bones[self.names[index]]
                refreshed |= self._change(index, owner, Matrix(current[index]), Matrix(baseline[index]), not compare_input)
        for i, (src, dst) in enumerate(self.objects):
            new, old = src.matrix_basis, self.previous_objects[i]
            if (self.first or self.live != live_pose or source_time != self.editor_frame or new != old) and compare_input:
                base = dst.evaluated_get(graph).matrix_basis
                if new != base or -1-i in self.proxies:
                    refreshed |= self._change(-1-i, dst, new, base, False)
            elif source_time == self.editor_frame and new != old:
                refreshed |= self._change(-1-i, dst, new, old, True)
            self.previous_objects[i] = new.copy()
        self.previous, self.editor_frame, self.first, self.live = current, source_time, False, live_pose
        return refreshed or properties_changed

    def neutralize(self):
        """Clear every input offset; the copy's own channels carry the edits from now on."""
        for owner, path, _ in self.property_drivers.values():
            try:
                owner.driver_remove(path)
            except (ReferenceError, RuntimeError):
                pass
        self.property_drivers.clear()
        for index, (owner, _con, _obj) in list(self.proxies.items()):
            self._set(index, owner, Matrix.Identity(4))
        self.first = True

    def close(self):
        for owner, path, _ in self.property_drivers.values():
            try:
                owner.driver_remove(path)
            except (ReferenceError, RuntimeError):
                pass
        self.property_drivers.clear()
        for owner, constraint, target in self.proxies.values():
            try:
                owner.constraints.remove(constraint)
            except (ReferenceError, RuntimeError):
                pass
            _remove_object(target)
        self.proxies.clear()
        if self.root is not None:
            _remove_object(self.root)
            self.root = None


_CHANNELS = (("location", 3), ("rotation_quaternion", 4), ("rotation_euler", 3),
             ("rotation_axis_angle", 4), ("scale", 3))


def _copy_channels(src_bones, dst_bones, rows=None):
    """Copy authored pose channels, keeping each bone's rotation mode and stored values."""
    if rows is None:
        count = len(src_bones)
        modes = [b.rotation_mode for b in src_bones]
        for bone, mode in zip(dst_bones, modes):
            if bone.rotation_mode != mode:
                bone.rotation_mode = mode
        for name, width in _CHANNELS:
            values = np.empty(count * width, np.float32)
            src_bones.foreach_get(name, values)
            dst_bones.foreach_set(name, values)
        return
    for i in rows:
        src, dst = src_bones[int(i)], dst_bones[int(i)]
        if dst.rotation_mode != src.rotation_mode:
            dst.rotation_mode = src.rotation_mode
        for name, _width in _CHANNELS:
            setattr(dst, name, getattr(src, name))


class CopyPosing:
    """Let the preview pose the private rig copy and hand finished gestures to the editor rig.

    Posing the editor's rig evaluates it in the editor graph, in the preview's control
    graph and twice more in the private graph on every sample. Posing the copy evaluates
    only the private graph while a gesture runs; the editor rig receives the result once.
    Changes the editor makes itself (another viewport, a frame change) reach the copy.
    """

    def __init__(self, inputs):
        self.inputs = inputs
        self.gesture = lambda: False
        self.on_write = None
        inputs.neutralize()
        self._take_all()

    def _props(self):
        return [entry[0].get(entry[2]) for entry in self.inputs.properties]

    def _take_all(self):
        """Make the copy the editor's current pose, including unkeyed hand edits."""
        inputs = self.inputs
        _copy_channels(inputs.source_rig.pose.bones, inputs.rig.pose.bones)
        for src, dst in inputs.objects:
            dst.matrix_basis = src.matrix_basis
        for src, dst, key, _previous in inputs.properties:
            value = src.get(key)
            if value is not None and dst.get(key) != value:
                dst[key] = value
        self.synced = _bases(inputs.source_rig)
        self.last_copy = self.synced.copy()
        self.synced_objects = [src.matrix_basis.copy() for src, _ in inputs.objects]
        self.synced_props = self._props()
        self.time = inputs._frame()

    def sync(self):
        """Return whether the copy's authored input changed since the previous sample."""
        inputs = self.inputs
        src_rig, dst_rig = inputs.source_rig, inputs.rig
        if inputs._frame() != self.time:
            # The editor's animation replaced its pose; the copy evaluated the same frame.
            self._take_all()
            return True
        source, copy = _bases(src_rig), _bases(dst_rig)
        if len(source) != len(self.synced):
            raise RuntimeError("Armature topology changed during dynamics preview")
        external = np.flatnonzero(np.any(source != self.synced, axis=(1, 2)))
        if len(external):
            _copy_channels(src_rig.pose.bones, dst_rig.pose.bones, external)
            self.synced[external] = source[external]
            copy[external] = source[external]
        changed = bool(len(external)) or not np.array_equal(copy, self.last_copy)
        self.last_copy = copy
        edits = np.flatnonzero(np.any(copy != self.synced, axis=(1, 2)))
        object_edits = []
        for i, (src, dst) in enumerate(inputs.objects):
            if src.matrix_basis != self.synced_objects[i]:
                dst.matrix_basis = self.synced_objects[i] = src.matrix_basis.copy()
                changed = True
            elif dst.matrix_basis != self.synced_objects[i]:
                object_edits.append(i)
        prop_edits = []
        for i, (src, dst, key, _previous) in enumerate(inputs.properties):
            value, mine = src.get(key), dst.get(key)
            if value != self.synced_props[i]:
                if value is not None:
                    dst[key] = value
                self.synced_props[i] = value
                changed = True
            elif mine is not None and mine != value:
                prop_edits.append(i)
        if (len(edits) or object_edits or prop_edits) and not self.gesture():
            self._write(edits, object_edits, prop_edits)
            changed = True
        return changed

    def _write(self, rows, object_rows, prop_rows):
        inputs = self.inputs
        if len(rows):
            _copy_channels(inputs.rig.pose.bones, inputs.source_rig.pose.bones, rows)
            self.synced[rows] = _bases(inputs.source_rig)[rows]
        for i in object_rows:
            src, dst = inputs.objects[i]
            src.matrix_basis = dst.matrix_basis
            self.synced_objects[i] = src.matrix_basis.copy()
        for i in prop_rows:
            src, dst, key, _previous = inputs.properties[i]
            src[key] = self.synced_props[i] = dst[key]
        # Selection follows the copy, so the editor shows what was posed.
        bones = inputs.rig.pose.bones
        select = np.empty(len(bones), bool)
        bones.foreach_get("select", select)
        inputs.source_rig.pose.bones.foreach_set("select", select)
        if self.on_write:
            self.on_write()

    def flush(self):
        """Hand pending edits to the editor rig, even inside a gesture."""
        gesture, self.gesture = self.gesture, lambda: False
        try:
            self.sync()
        finally:
            self.gesture = gesture


def _object_links(obj):
    """Mutable links controlling this object's transform or evaluating its mesh."""
    yield obj, 'parent'
    owners = [obj, *obj.pose.bones] if obj.pose else [obj]
    for owner in owners:
        for con in owner.constraints:
            for key in ('target', 'pole_target', 'space_object'):
                if hasattr(con, key):
                    yield con, key
            for target in getattr(con, 'targets', ()):
                yield target, 'target'
    for mod in obj.modifiers:
        for prop in mod.bl_rna.properties:
            if prop.type == 'POINTER' and prop.fixed_type.identifier == 'Object' and not prop.is_readonly:
                yield mod, prop.identifier
    if obj.animation_data:
        for curve in obj.animation_data.drivers:
            for var in curve.driver.variables:
                for target in var.targets:
                    yield target, 'id'


def _remove_old_solver(obj):
    if obj.animation_data:
        for curve in list(obj.animation_data.drivers):
            if any(isinstance(t.id, bpy.types.Object) and t.id.get(xb.TARGET_TAG)
                   for var in curve.driver.variables for t in var.targets):
                obj.animation_data.drivers.remove(curve)
    if obj.pose:
        for bone in obj.pose.bones:
            for con in list(bone.constraints):
                if con.type == 'COPY_ROTATION' and con.target and con.target.get(xb.TARGET_TAG):
                    bone.constraints.remove(con)


def _remap(item, key, target):
    # Rebinding a Hook through RNA resets the bind inverse to the current pose.
    # A duplicate of an authored rig must retain its original bind pose instead.
    if isinstance(item, bpy.types.HookModifier):
        bind = item.matrix_inverse.copy()
        setattr(item, key, target)
        item.matrix_inverse = bind
    elif isinstance(item, bpy.types.ChildOfConstraint):
        bind, pending = item.inverse_matrix.copy(), item.set_inverse_pending
        setattr(item, key, target)
        item.inverse_matrix = bind
        item.set_inverse_pending = pending
    else:
        setattr(item, key, target)


class InteractiveDynamics:
    def __init__(self, rig, source_scene, source_layer, *, simulate=True, transform_objects=()):
        self.frame = None
        self.last_live = None
        self.fixed_sample = []
        self.source_layer = source_layer
        self.direct = None
        self.direct_active = False
        self.copy_posing = None
        self.sources = {}
        self.host = self.preview = self.inputs = None
        self.scene = bpy.data.scenes.new("XBone Preview Solver")
        self.scene.is_runtime_data = True
        self.scene["_xblender_private_preview"] = True
        try:
            scene = self.scene
            scene.frame_start, scene.frame_end = source_scene.frame_start, source_scene.frame_end
            scene.render.fps, scene.render.fps_base = source_scene.render.fps, source_scene.render.fps_base
            scene.render.frame_map_old, scene.render.frame_map_new = source_scene.render.frame_map_old, source_scene.render.frame_map_new
            self.fps = scene.render.fps / scene.render.fps_base
            colliders = [o for o in source_layer.objects if o.type == 'MESH' and "_xcloth_capsule" not in o and
                         any(m.type == 'COLLISION' and m.show_viewport for m in o.modifiers)] if simulate and rig.xbone_dynamics.use_scene_collision else []
            pending = [rig, *transform_objects, *colliders]
            while pending:
                src = pending.pop()
                if src in self.sources or src.get(xb.TARGET_TAG):
                    continue
                copy = src.copy()
                self.sources[src] = copy
                copy.is_runtime_data = True
                _remove_old_solver(copy)
                for item, key in _object_links(copy):
                    target = getattr(item, key)
                    if isinstance(target, bpy.types.Object) and target != copy and target not in self.sources:
                        pending.append(target)
            for dst in self.sources.values():
                for item, key in _object_links(dst):
                    target = getattr(item, key)
                    if target in self.sources:
                        _remap(item, key, self.sources[target])
                    elif target == source_scene:
                        setattr(item, key, scene)
            self.rig = self.sources[rig]
            if not colliders:
                self.rig.xbone_dynamics.use_scene_collision = False
            baked = rig.xbone_dynamics.baked_target
            if baked in self.sources:
                self.rig.xbone_dynamics.baked_target = self.sources[baked]
            self.layer = scene.view_layers[0]
            for obj in [self.rig, *(self.sources[o] for o in colliders)]:
                scene.collection.objects.link(obj)
            if transform_objects:
                self.host = bpy.data.objects.new("Preview Model Transforms", None)
                self.host.is_runtime_data = True
                scene.collection.objects.link(self.host)
                for src in transform_objects:
                    self.host.constraints.new('COPY_TRANSFORMS').target = self.sources[src]
            scene.frame_set(source_scene.frame_current)
            self.inputs = PoseInputs(rig, self.rig, source_scene, scene, object_map=self.sources)
            if self.inputs.sync(source_scene.frame_current, live_pose=True, graph=self.graph):
                self.layer.update()
            if simulate:
                self.preview = xb.Preview(self.rig, scene, self.layer, fixed_rig=True)
                xb.timeline.suspend_bake(self.preview)
                self.preview.install()
                self.preview.state.is_runtime_data = True
        except Exception:
            self.close()
            raise

    @property
    def graph(self):
        return self.layer.depsgraph

    def object_for(self, original):
        return self.sources.get(original, original)

    def begin_copy_posing(self, gesture=None, on_write=None):
        """Pose the private copy from now on (see CopyPosing)."""
        if self.copy_posing is None:
            self.copy_posing = CopyPosing(self.inputs)
            self.fixed_sample.clear()
            self.frame = None
            self.direct_active = False  # Its offsets are not needed while the copy is posed.
        if gesture is not None:
            self.copy_posing.gesture = gesture
        self.copy_posing.on_write = on_write
        return self.copy_posing

    def end_copy_posing(self, *, flush=True):
        """Hand pending edits to the editor rig and return to input offsets."""
        posing, self.copy_posing = self.copy_posing, None
        if posing is None:
            return
        if flush:
            posing.flush()
        # Seed the offsets at the editor time, as when leaving the direct palette.
        source = self.inputs.source_scene
        if self.preview:
            self.preview.state["_xbone_enabled_depth"] = -1
            self.preview.state.update_tag(refresh={'OBJECT'})
        self.scene.frame_set(source.frame_current, subframe=source.frame_subframe)
        self.inputs.first = True
        if self.inputs.sync(source.frame_current, True, graph=self.graph):
            self.layer.update()
        self.fixed_sample.clear()
        self.frame = None

    def _sync_inputs(self, frame, live_pose):
        if self.copy_posing is not None and live_pose:
            return self.copy_posing.sync()
        return self.inputs.sync(frame, live_pose, graph=self.graph)

    def prepare_pose_reader(self, reader):
        from _xbone_pose_palette import DirectPosePalette
        preview = self.preview
        if (preview and preview.direct_links and not preview.has_follow_dependency and
                not self.rig.xbone_dynamics.use_scene_collision and
                not any(xb.axial_limits(c) for c in preview.chain_settings)):
            try:
                self.direct = DirectPosePalette(self, reader)
            except ValueError:
                pass  # External pose consumers need Blender's full constraint evaluation.

    def read_pose(self, reader):
        if self.direct_active:
            return self.direct.finish(self.preview)
        return reader.read(self.graph)

    def sample(self, frame, elapsed=None, *, live_pose=True):
        reset = self.frame is None or frame < self.frame or self.last_live != live_pose
        preview = self.preview
        if preview and reset:
            for chain in preview.chains:
                chain.positions.clear()
            preview.published_pose = None
            preview.collider_sample.clear()
            preview.scene_contacts.meshes.clear()
        if (self.direct and live_pose and self.copy_posing is None and xb._session is None and
                self.rig.data.pose_position == 'POSE'):
            try:
                changed = self.direct.snapshot()
            except (ValueError, np.linalg.LinAlgError):
                # Singular or sheared animated transforms need Blender's constraint graph.
                self.direct = None
            if self.direct:
                if changed or reset or not self.direct_active:
                    self.fixed_sample.clear()
                    evaluated = self.inputs.source_rig.evaluated_get(self.source_layer.depsgraph)
                    local = preview._local_pose_inputs(evaluated, installed=False) if max(preview.depths) else None
                    if max(preview.depths) and local is None:
                        self.direct = None
                    else:
                        editor_input = evaluated, local
                else:
                    # The fixed sample supplies chain bases and contacts; the rig
                    # still supplies the rest frame for optional backward limits.
                    editor_input = self.inputs.source_rig.evaluated_get(self.source_layer.depsgraph), None
                if self.direct:
                    dt = min(1./30, max(0., elapsed if elapsed is not None else 1./self.fps))
                    preview.tick(0 if reset or dt == 0 else 1, dt or preview.clock.step,
                                 authored_input=not self.fixed_sample, fixed_sample=self.fixed_sample,
                                 continuous=True, editor_input=editor_input, publish=False)
                    self.frame, self.last_live, self.direct_active = frame, True, True
                    return
        if self.direct_active:
            # The direct palette bypassed the private graph while the artist
            # worked. Seed its editable offsets at the *editor* time before
            # advancing it to an independent animation sample.
            source = self.inputs.source_scene
            preview.state["_xbone_enabled_depth"] = -1
            preview.state.update_tag(refresh={'OBJECT'})
            self.scene.frame_set(source.frame_current, subframe=source.frame_subframe)
            if self.inputs.sync(source.frame_current, True, graph=self.graph):
                self.layer.update()
            self.fixed_sample.clear()
            self.direct_active = False
        source = self.inputs.source_scene
        whole = math.floor(frame)
        subframe = source.frame_subframe if live_pose and frame == source.frame_current else frame - whole
        change_time = self.scene.frame_current != whole or abs(self.scene.frame_subframe - subframe) > 1e-7 or reset
        # Input offsets live ahead of constraints. At the same editor time (or
        # when composing edits while playing), the authored basis is already
        # available. Publish edits and restore the authored rig in one graph pass.
        if change_time or not live_pose:
            self.fixed_sample.clear()
        if preview and not self.fixed_sample:
            preview.state["_xbone_enabled_depth"] = -1
            preview.state.update_tag(refresh={'OBJECT'})
        if change_time and live_pose:
            self.scene.frame_set(whole, subframe=subframe)
            if self.copy_posing is not None:
                # Animation evaluation replaced the copy's keyed channels with keys.
                self.copy_posing.time = None
            if self._sync_inputs(frame, live_pose):
                if preview:
                    preview.local_plan = None
                self.layer.update()
        else:
            dirty = self._sync_inputs(frame, live_pose)
            if dirty and preview:
                preview.local_plan = None
            if dirty and self.fixed_sample:
                self.fixed_sample.clear()
                preview.state["_xbone_enabled_depth"] = -1
                preview.state.update_tag(refresh={'OBJECT'})
            if change_time:
                self.scene.frame_set(whole, subframe=subframe)
            elif not self.fixed_sample:
                self.layer.update()
        if preview:
            dt = elapsed if elapsed is not None else max(1, frame - (self.frame or frame))/self.fps
            # Each chain already divides the interval according to its link
            # length. Don't resample the entire FK/constraint rig six times
            # to catch up with one expensive editor redraw.
            chronological = (not live_pose and self.frame is not None and frame == self.frame + 1 and
                             abs(dt - 1. / self.fps) < 1e-6)
            seconds = 1. / self.fps if chronological else min(1./30, max(0., dt))
            steps = max(1, math.ceil(seconds / preview.clock.step - 1e-9)) if chronological else 1
            preview.tick(0 if reset or seconds <= 0 else steps, seconds / steps if seconds else preview.clock.step,
                         authored_input=not self.fixed_sample, continuous=True,
                         fixed_sample=self.fixed_sample if live_pose else None)
        self.frame, self.last_live = frame, live_pose

    def close(self, *, flush=True):
        if self.copy_posing is not None:
            try:
                if flush:
                    self.copy_posing.flush()
            except ReferenceError:
                pass  # The editor rig may already have been removed.
            self.copy_posing = None
        try:
            if self.preview:
                try:
                    self.preview.close()
                except ReferenceError:
                    pass
                finally:
                    self.preview = None
        finally:
            if self.inputs:
                self.inputs.close()
                self.inputs = None
            if self.host is not None:
                _remove_object(self.host)
                self.host = None
            for copy in reversed(list(self.sources.values())):
                _remove_object(copy)
            self.sources.clear()
            if self.scene is not None:
                try:
                    bpy.data.scenes.remove(self.scene)
                except ReferenceError:
                    pass
                self.scene = None
