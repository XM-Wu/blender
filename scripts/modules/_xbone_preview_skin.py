# SPDX-License-Identifier: GPL-2.0-or-later
"""Interactive XBone skinning of private shaded meshes in the preview viewport."""
import ctypes
from functools import cache

import bpy
import numpy as np
from mathutils import Matrix
from _xbone_native import _library


class UnsupportedSkin(ValueError):
    """This rig or binding requires the final-mesh evaluator."""


@cache
def _skin_kernel():
    kernel = getattr(_library(), 'xbone_preview_skin_v1', None)
    if kernel:
        kernel.argtypes = [ctypes.c_void_p] * 7 + [ctypes.c_int]
        kernel.restype = None
    return kernel


class RealtimePoseReader:
    """Pack solved joint and model transforms for the player, also usable in a worker process."""
    def __init__(self, rig, scene, bone_names, object_names):
        self.rig = rig
        indices = {b.name: i for i, b in enumerate(rig.pose.bones)}
        self.bones = np.asarray([indices[name] for name in bone_names], dtype=np.int32)
        self.objects = [scene.objects[name] for name in object_names]
        self.matrices = np.empty((len(indices), 4, 4), np.float32)
        self.pose = np.empty((1 + len(self.bones) + len(self.objects), 4, 4), np.float32)

    def read(self, graph):
        rig = self.rig.evaluated_get(graph)
        self.pose[0] = rig.matrix_world
        rig.pose.bones.foreach_get('matrix_channel', self.matrices.ravel())
        self.pose[1:1 + len(self.bones)] = self.matrices[self.bones].transpose(0, 2, 1)
        for i, obj in enumerate(self.objects, 1 + len(self.bones)):
            self.pose[i] = obj.evaluated_get(graph).matrix_world
        return self.pose


def _read(items, field, count, dtype=np.float32):
    array = np.empty(len(items) * count, dtype=dtype)
    if array.size:
        items.foreach_get(field, array)
    return array.reshape(-1, count)


def _inverse(matrices):
    # Zero scale is legal, e.g. when an accessory disappears in an action.
    try:
        return np.linalg.inv(matrices)
    except np.linalg.LinAlgError:
        flat = matrices.reshape((-1, 4, 4))
        result = np.array([Matrix(m).inverted_safe() for m in flat], dtype=np.float32)
        return result.reshape(matrices.shape)


def _weights(obj, mesh, modifier, rig, bone_indices):
    # Use the same resolved layer channels as MOD_armature, including partial
    # coverage. Fall back to conventional normalized groups on unpainted meshes.
    prefix = None
    if (obj.get('_skin_modifier') == modifier.persistent_uid and obj.get('_skin_armature') == rig
            and obj.get('_skin_vertex_count') == len(obj.data.vertices)):
        prefix = obj.get('_skin_source') or obj.get('_skin_deform_source')
    if prefix and prefix in obj.data.attributes and prefix in mesh.attributes:
        authored = _read(obj.data.attributes[prefix].data, 'value', 1, np.int32).ravel()
        if not np.array_equal(authored, np.arange(1, len(authored) + 1)):
            prefix = None
    else:
        prefix = None
    vertices, bones, influences = [], [], []
    muted = obj.get('_skin_muted', {})
    for group in obj.vertex_groups:
        if group.name not in bone_indices:
            continue
        index = bone_indices[group.name]
        if prefix:
            channel = str(group.skin_channel)
            field = mesh.attributes.get(f"{prefix}_r{channel}")
            if field is None or group.skin_channel <= 0 or channel in muted:
                continue
            values = _read(field.data, 'value', 1).ravel()
            ids = np.flatnonzero(values > 0)
            if len(ids):
                vertices.append(ids)
                bones.append(np.full(len(ids), index, dtype=np.int32))
                influences.append(values[ids])
    if not prefix:
        indices = {g.index: bone_indices[g.name] for g in obj.vertex_groups if g.name in bone_indices}
        ids, joints, weights = [], [], []
        for v in mesh.vertices:
            for g in v.groups:
                if g.group in indices and g.weight > 0.:
                    ids.append(v.index)
                    joints.append(indices[g.group])
                    weights.append(g.weight)
        if ids:
            vertices.append(np.asarray(ids, dtype=np.int32))
            bones.append(np.asarray(joints, dtype=np.int32))
            influences.append(np.asarray(weights, dtype=np.float32))
    if not vertices:
        return None
    ids = np.concatenate(vertices)
    order = np.argsort(ids, kind='stable')
    ids = ids[order]
    joints, weights = np.concatenate(bones)[order], np.concatenate(influences)[order]
    unique, starts = np.unique(ids, return_index=True)
    sums = np.add.reduceat(weights, starts)
    if prefix:
        scale = 1 / np.maximum(1., sums)
    else:
        scale = np.divide(1., sums, out=np.zeros_like(sums), where=sums > .0001)
    if modifier.vertex_group:
        mask_group = obj.vertex_groups.get(modifier.vertex_group)
        if mask_group:
            mask = np.asarray([next((g.weight for g in mesh.vertices[int(i)].groups
                                     if g.group == mask_group.index), 0.) for i in unique], dtype=np.float32)
            scale *= 1. - mask if modifier.invert_vertex_group else mask
    weights *= np.repeat(scale, np.diff(starts, append=len(ids)))
    bone_ids, local_indices = np.unique(joints, return_inverse=True)
    return ids, unique, starts, bone_ids, local_indices, weights


class _Surface:
    def __init__(self, obj, mesh, binding):
        self.obj = obj
        self.mesh = mesh
        self.binding = None
        self.last_matrices = None
        self.last_placement = None
        if binding is None:
            return
        ids, vertices, starts, joints, local, weights = binding
        base = _read(mesh.attributes['position'].data, 'vector', 3)
        coords = np.ones((len(ids), 4), dtype=np.float32)
        coords[:, :3] = base[ids]
        coords *= weights[:, None]
        residual = base.copy()
        residual[vertices] *= (1. - np.add.reduceat(weights, starts))[:, None]
        vertices = np.ascontiguousarray(vertices, dtype=np.int32)
        local = np.ascontiguousarray(local, dtype=np.int32)
        offsets = np.asarray(np.append(starts, len(ids)), dtype=np.int32)
        self.binding = (vertices, offsets, joints, local, coords, residual)
        self.result = base
        self.next_result = base.copy()
        self.kernel = _skin_kernel()
        self.native_args = (coords.ctypes.data, local.ctypes.data, offsets.ctypes.data, vertices.ctypes.data,
                            residual.ctypes.data)

    def deform(self, matrices, to_rig, from_rig):
        if self.binding is None:
            return False
        vertices, offsets, _, local, coords, residual = self.binding
        local_mats = np.ascontiguousarray(from_rig @ matrices[self.palette] @ to_rig)
        if self.last_matrices is not None and np.array_equal(local_mats, self.last_matrices):
            return False
        self.last_matrices = local_mats
        if self.kernel:
            self.kernel(local_mats.ctypes.data, *self.native_args, self.next_result.ctypes.data, len(vertices))
        else:
            transformed = np.einsum('nij,nj->ni', local_mats[local, :3], coords)
            self.next_result[vertices] = residual[vertices] + np.add.reduceat(transformed, offsets[:-1], axis=0)
        if np.array_equal(self.result, self.next_result):
            return False
        self.result, self.next_result = self.next_result, self.result
        self.mesh.attributes['position'].data.foreach_set('vector', self.result.ravel())
        return True


class RealtimeSkin:
    """One rest surface per renderable model; sample only evaluated pose matrices on frame changes."""
    def __init__(self, window, scene, layer, rig, targets):
        self.window, self.source, self.layer, self.rig = window, scene, layer, rig
        self.objects = {}
        self.parts = []
        self.meshes = []
        self.playback_scene = None
        self.simplified = False
        self._root = None
        self._bone_indices = {b.name: i for i, b in enumerate(rig.pose.bones) if b.bone.use_deform}
        try:
            self._build(targets)
            used = sorted({int(joint) for part, _ in self.parts if part.binding for joint in part.binding[2]})
            self.bone_names = [rig.pose.bones[i].name for i in used]
            self.object_names = [part.obj.name for part, _ in self.parts]
            palette_indices = {joint: i for i, joint in enumerate(used)}
            for part, _ in self.parts:
                if part.binding:
                    part.palette = np.array([palette_indices[i] for i in part.binding[2]], np.int32)
            self.reader = RealtimePoseReader(rig, scene, self.bone_names, self.object_names)
        except Exception:
            self.close()
            raise

    def _build(self, targets):
        scene, rig = self.source, self.rig
        objects = sorted((o for o in targets if o.type == 'MESH' and not o.hide_render), key=lambda obj: obj.name)
        if not objects:
            raise UnsupportedSkin("No directly skinned meshes are visible")
        arms = {}
        eval_scene = bpy.data.scenes.new("XBone Rest Mesh Evaluation")
        eval_scene.is_runtime_data = True
        eval_layer = eval_scene.view_layers[0]
        sources = {}
        try:
            # Evaluate the rest surfaces on copies: changing modifier flags on a
            # source object would affect its visible mesh, undo history and bake.
            renderable = set()
            def visit(layer_collection):
                collection = layer_collection.collection
                if layer_collection.exclude or collection.hide_render:
                    return
                renderable.update(collection.objects)
                for child in layer_collection.children:
                    visit(child)
            visit(self.layer.layer_collection)
            for original in objects:
                if original not in renderable:
                    continue
                local = original.copy()
                sources[local] = original
                local.is_runtime_data = True
                eval_scene.collection.objects.link(local)
            objects = list(sources)
            for obj in objects:
                if obj.library or obj.is_instancer:
                    raise UnsupportedSkin("Linked mesh objects and dynamic instances require final-mesh playback")
                arm = next((m for m in obj.modifiers if m.show_render and m.type == 'ARMATURE' and m.object == rig), None)
                if arm and (not arm.use_vertex_groups or arm.use_bone_envelopes):
                    raise UnsupportedSkin("Envelope skinning requires final-mesh playback")
                if arm and (arm.use_deform_preserve_volume or arm.use_multi_modifier):
                    self.simplified = True
                arms[obj] = arm
                after_arm = False
                for mod in obj.modifiers:
                    if not mod.show_render:
                        continue
                    if mod == arm:
                        after_arm = True
                        mod.show_render = False
                    elif after_arm or mod.type in {'NODES','CLOTH','SOFT_BODY','PARTICLE_SYSTEM','FLUID'}:
                        self.simplified |= mod.type != 'COLLISION'
                        mod.show_render = False
                    elif mod.type == 'SUBSURF' and mod.render_levels > 1:
                        self.simplified = True
                        mod.render_levels = 1
                self.simplified |= bool(obj.data.shape_keys and obj.data.shape_keys.animation_data)
            graph = eval_scene.preview_render_frame(eval_layer, scene.frame_current)
            display = self.playback_scene = bpy.data.scenes.new("XBone Realtime Preview")
            display.is_runtime_data = True
            display["_xblender_private_preview"] = True
            display["_xbone_live_pose_display"] = True
            display.world = scene.world
            display.frame_start, display.frame_end = scene.frame_start, scene.frame_end
            display.render.fps, display.render.fps_base = scene.render.fps, scene.render.fps_base
            self._root = bpy.data.objects.new("Preview Transforms", None)
            self._root.is_runtime_data = True
            display.collection.objects.link(self._root)
            self._root.empty_display_size = .001
            visible = {i.object.original for i in graph.object_instances if i.show_self and not i.is_instance}
            for obj in objects:
                if obj not in visible:
                    continue
                ev = obj.evaluated_get(graph)
                if not len(ev.data.vertices):
                    continue
                arm = arms[obj]
                binding = _weights(obj, ev.data, arm, rig, self._bone_indices) if arm else None
                if binding is not None and any(rig.pose.bones[int(i)].bone.bbone_segments > 1 or
                                               rig.pose.bones[int(i)].bone.use_envelope_multiply for i in binding[3]):
                    self.simplified = True
                mesh = bpy.data.meshes.new_from_object(ev, depsgraph=graph)
                self.meshes.append(mesh)
                mesh.is_runtime_data = True
                mesh["_xblender_private_preview"] = True
                # Private, topology-stable Workbench surface; both copies receive
                # positions so a graph rebuild and the current draw see the same pose.
                mesh["_xbone_surface_sample"] = 1
                if len(mesh.vertices) != len(ev.data.vertices):
                    raise UnsupportedSkin("Procedural subdivision requires final-mesh playback")
                if any(s.link == 'OBJECT' for s in ev.material_slots):
                    mesh.materials.clear()
                    for slot in ev.material_slots:
                        mesh.materials.append(slot.material.original if slot.material else None)
                original = sources[obj]
                surface = _Surface(original, mesh, binding)
                out = bpy.data.objects.new(original.name, mesh)
                out.is_runtime_data = True
                display.collection.objects.link(out)
                out.parent = self._root
                out.matrix_parent_inverse = ev.matrix_world.copy()
                out.color = ev.color
                self.objects[original.name] = out
                self.parts.append((surface, out))
        finally:
            for local in sources:
                bpy.data.objects.remove(local, do_unlink=True)
            bpy.data.scenes.remove(eval_scene)
        if not self.parts:
            raise UnsupportedSkin("No renderable character mesh is bound to the dynamics armature")
        self.window.scene = self.playback_scene

    def present(self, graph, frame):
        self.present_pose_arrays(self.reader.read(graph), frame)

    def present_pose_arrays(self, pose, frame):
        pose = np.asarray(pose, dtype=np.float32)
        count = len(self.bone_names)
        if pose.shape != (1 + count + len(self.parts), 4, 4):
            raise ValueError("Incompatible mesh preview pose layout")
        matrices = pose[1:1 + count]
        placements = pose[1 + count:]
        to_rig = _inverse(pose[0]) @ placements
        from_rig = _inverse(to_rig)
        graph = self.window.view_layer.depsgraph
        changed = moved = False
        for i, (surface, out) in enumerate(self.parts):
            placement = placements[i]
            if surface.last_placement is None or not np.array_equal(surface.last_placement, placement):
                out.matrix_parent_inverse = Matrix(placement)
                surface.last_placement = placement.copy()
                moved = True
            if surface.deform(matrices, to_rig[i], from_rig[i]):
                changed = True
                evaluated = out.evaluated_get(graph)
                if evaluated != out and evaluated.data != surface.mesh:
                    evaluated.data.attributes['position'].data.foreach_set('vector', surface.result.ravel())
        if moved:
            self.window.view_layer.update()
        return moved or changed

    def close(self):
        if self.window is not None and self.playback_scene and self.window.scene == self.playback_scene:
            self.window.scene = self.source
            self.window.view_layer = self.layer
        for obj in self.objects.values():
            bpy.data.objects.remove(obj, do_unlink=True)
        for mesh in self.meshes:
            bpy.data.meshes.remove(mesh)
        if self._root:
            bpy.data.objects.remove(self._root, do_unlink=True)
        if self.playback_scene:
            bpy.data.scenes.remove(self.playback_scene)
        self.parts.clear()
        self.objects.clear()
        self.meshes.clear()
        self.playback_scene = self._root = None
