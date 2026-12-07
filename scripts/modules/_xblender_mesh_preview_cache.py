# SPDX-License-Identifier: GPL-2.0-or-later
"""Display and replay evaluated geometry in a runtime-only preview scene."""

import hashlib
import tempfile

import bpy
import numpy as np


def character_targets(scene, layer, rig):
    """Find drawable parts and instance hosts that follow this rig through the render stack."""
    if layer.objects.get(rig.name) != rig:
        return set()
    followers = {}
    for obj in scene.objects:
        sources = [obj.parent]
        for mod in obj.modifiers:
            if not mod.show_render:
                continue
            if mod.type in {'ARMATURE', 'MESH_DEFORM', 'LATTICE', 'HOOK', 'CURVE'}:
                sources.append(mod.object)
            elif mod.type == 'SURFACE_DEFORM':
                sources.append(mod.target)
        for con in obj.constraints:
            if not con.mute and con.type in {'CHILD_OF', 'COPY_TRANSFORMS'}:
                sources.append(con.target)
        for source in sources:
            if source is not None:
                followers.setdefault(source, []).append(obj)

    members = {rig}
    pending = [rig]
    while pending:
        for obj in followers.get(pending.pop(), ()):
            if obj not in members:
                members.add(obj)
                pending.append(obj)
    return {obj for obj in members if obj.type in {'MESH', 'FONT', 'CURVE', 'SURFACE', 'META'} or obj.is_instancer}


def _array(collection, prop, dtype, width=1):
    values = np.empty(len(collection) * width, dtype=dtype)
    if len(values):
        collection.foreach_get(prop, values)
    return values


def _geometry_key(mesh, slots):
    """Only coordinates may be shared across samples of this topology and surface."""
    digest = hashlib.blake2b(digest_size=16)
    digest.update(_array(mesh.polygons, 'loop_start', np.int32))
    names = {'.edge_verts', '.corner_vert', '.corner_edge', 'sharp_face', 'sharp_edge', 'material_index',
             'custom_normal', *(uv.name for uv in mesh.uv_layers), *(a.name for a in mesh.color_attributes)}
    for attr in mesh.attributes:
        if attr.name not in names:
            continue
        digest.update(repr((attr.name, attr.data_type, attr.domain)).encode())
        if not len(attr.data):
            continue
        # foreach_get bulk-converts the mesh's stored attribute to its RNA scalar type.
        props = attr.data[0].bl_rna.properties
        field = next(p for p in props if p.identifier in {'value', 'vector', 'color'})
        dtype = {'FLOAT': np.float32, 'INT': np.int32, 'BOOLEAN': np.bool_}[field.type]
        digest.update(_array(attr.data, field.identifier, dtype, field.array_length or 1))
    active_uv = next((uv.name for uv in mesh.uv_layers if uv.active_render), '')
    return (len(mesh.vertices), digest.digest(), slots, active_uv, mesh.uv_layers.active_index)


class MeshPlaybackCache:
    def __init__(self, window, source_scene, source_layer, start, end, targets=None, *,
                 memory_budget=512 * 1024**2, disk_budget=4 * 1024**3, scratch_directory=None):
        self.window = window
        self.source = source_scene
        self.layer = source_layer
        self.start, self.end = start, end
        self.targets = None if targets is None else {o.original.session_uid for o in targets}
        self.memory_budget, self.disk_budget = memory_budget, disk_budget
        self.scratch_directory = scratch_directory
        self.follow_editor = False
        self.estimated_bytes = 0
        self.disk_bytes = 0
        self.failed = ''
        self.streaming = False
        self._stream_meshes = []
        self.playback_scene = None
        self.frames = {}
        self.templates = {}
        self.position_offsets = {}
        self.file = None
        self.objects = {}
        self.last_positions = {}
        self.meshes = []
        self._root = None
        self._published_frame = None
        self._handler = self._on_frame

    @property
    def progress(self):
        return len(self.frames), self.end - self.start + 1

    @property
    def ready(self):
        done, total = self.progress
        return done == total and not self.failed

    def _reserve(self, size):
        if self.estimated_bytes + size > self.memory_budget:
            raise ValueError("Mesh preview memory budget reached")
        self.estimated_bytes += size

    def _positions(self, mesh):
        coords = _array(mesh.vertices, 'co', np.float32, 3)
        key = len(coords), hashlib.blake2b(coords, digest_size=16).digest()
        if key not in self.position_offsets:
            if self.disk_bytes + coords.nbytes > self.disk_budget:
                raise ValueError("Mesh preview disk budget reached")
            if self.file is None:
                # The snapshot and this scratch file belong to the same temporary session.
                directory = self.scratch_directory
                self.file = tempfile.TemporaryFile(dir=directory)
            self.file.seek(0, 2)
            offset = self.file.tell()
            self.file.write(memoryview(coords))
            self.position_offsets[key] = offset
            self.disk_bytes += coords.nbytes
            self._reserve(160)
        return self.position_offsets[key]

    def _snapshot(self, evaluated, graph, slots, converted=None):
        mesh = converted if converted is not None else evaluated.data
        key = _geometry_key(mesh, slots)
        if key not in self.templates:
            # Account for the original named attributes and runtime draw data. Static topology
            # and UVs normally require only a single Blender mesh for an entire animation.
            attr_bytes = sum(len(a.data) * 16 for a in mesh.attributes)
            self._reserve(8192 + len(mesh.vertices) * 64 + len(mesh.loops) * 32 + attr_bytes)
            template = converted if converted is not None else bpy.data.meshes.new_from_object(evaluated, depsgraph=graph)
            self.meshes.append(template)
            template.is_runtime_data = True
            if len(template.vertices) != len(mesh.vertices):
                raise ValueError("Streaming the final subdivision surface")
            self.templates[key] = [template]
            # Object-linked slots override the material array on the evaluated mesh.
            self._override_materials(template, evaluated)
        return key, self._positions(mesh)

    @staticmethod
    def _override_materials(mesh, evaluated):
        if any(slot.link == 'OBJECT' for slot in evaluated.material_slots):
            mesh.materials.clear()
            for slot in evaluated.material_slots:
                mesh.materials.append(slot.material.original if slot.material else None)

    def _collect(self, graph, *, stream=False):
        items, geometries = {}, {}
        for instance in graph.object_instances:
            obj = instance.object
            if not instance.show_self or (graph.mode != 'RENDER' and obj.hide_render):
                continue
            original = obj.original
            parent = instance.parent
            # Instances belong to their emitter. An unrelated collection instance of a
            # character's mesh should not appear beside the character being previewed.
            host = parent.original if instance.is_instance and parent else original
            if self.targets is not None and host.session_uid not in self.targets:
                continue
            if obj.type not in {'MESH', 'CURVE', 'SURFACE', 'FONT', 'META'} or not obj.data:
                continue
            slots = tuple(s.material.original.session_uid if s.material else 0 for s in obj.material_slots)
            source = obj.data.as_pointer() if obj.type == 'MESH' else original.session_uid
            shared = obj.type, source, slots
            if shared not in geometries:
                if stream:
                    mesh = bpy.data.meshes.new_from_object(obj, depsgraph=graph)
                    mesh.is_runtime_data = True
                    self._stream_meshes.append(mesh)
                    self._override_materials(mesh, obj)
                    geometries[shared] = mesh
                elif obj.type == 'MESH':
                    geometries[shared] = self._snapshot(obj, graph, slots)
                else:
                    converted = bpy.data.meshes.new_from_object(obj, depsgraph=graph)
                    try:
                        geometries[shared] = self._snapshot(obj, graph, slots, converted)
                    finally:
                        if converted not in self.meshes:
                            bpy.data.meshes.remove(converted)
            key = (original.session_uid, parent.original.session_uid if parent else 0,
                   tuple(instance.persistent_id) if instance.is_instance else ())
            if key in items:
                # Some procedural instancers do not provide stable, unique persistent IDs.
                key += (len(items),)
            if not stream:
                self._reserve(1000)
            items[key] = (geometries[shared], instance.matrix_world.copy(), tuple(obj.color), original.name)
        return items

    def _publish(self, frame, items, *, stream=False):
        if frame == self._published_frame and not stream:
            return
        for key, obj in list(self.objects.items()):
            if key not in items:
                bpy.data.objects.remove(obj, do_unlink=True)
                del self.objects[key]
        # Most instances use one mesh; allocate an extra mutable copy only if the same surface
        # appears in different deformed states simultaneously.
        variants = {}
        for key, (sample, matrix, color, name) in items.items():
            mesh = sample if stream else self._mesh_for_sample(sample, variants)
            obj = self.objects.get(key)
            if obj is None:
                obj = bpy.data.objects.new(name, mesh)
                obj.is_runtime_data = True
                obj.hide_select = True
                self.playback_scene.collection.objects.link(obj)
                obj.parent = self._root
                self.objects[key] = obj
            elif obj.data != mesh:
                obj.data = mesh
            obj.hide_viewport = False
            # Object TRS loses shear from non-uniformly scaled parent rigs. The parent
            # inverse is a full affine matrix and the common root is the identity.
            obj.matrix_parent_inverse = matrix
            obj.color = color
        self._published_frame = frame

    def _mesh_for_sample(self, sample, variants):
        template, offset = sample
        offsets = variants.setdefault(template, {})
        index = offsets.setdefault(offset, len(offsets))
        pool = self.templates[template]
        if index == len(pool):
            self._reserve(8192 + template[0] * 64 + len(pool[0].loops) * 32)
            pool.append(pool[0].copy())
            pool[-1].is_runtime_data = True
            self.meshes.append(pool[-1])
        mesh = pool[index]
        if self.last_positions.get(mesh) != offset:
            self.file.seek(offset)
            count = 3 * len(mesh.vertices)
            coords = np.frombuffer(self.file.read(count * 4), dtype=np.float32, count=count)
            mesh.vertices.foreach_set('co', coords)
            mesh.update()
            self.last_positions[mesh] = offset
        return mesh

    def _on_frame(self, scene, graph=None):
        if scene == self.playback_scene and scene.frame_current in self.frames:
            self._publish(scene.frame_current, self.frames[scene.frame_current])

    def _create_scene(self):
        if self.playback_scene:
            return
        scene = self.playback_scene = bpy.data.scenes.new("Mesh Preview")
        scene.is_runtime_data = True
        scene["_xblender_private_preview"] = True
        scene.frame_start, scene.frame_end = self.start, self.end
        scene.render.fps, scene.render.fps_base = self.source.render.fps, self.source.render.fps_base
        scene.world = self.source.world
        scene.sync_mode = 'NONE'
        self._root = bpy.data.objects.new("Preview Transforms", None)
        self._root.is_runtime_data = True
        scene.collection.objects.link(self._root)
        self._root.empty_display_size = .001
        bpy.app.handlers.frame_change_pre.append(self._handler)

    def open(self):
        self._create_scene()
        if self.window.scene != self.playback_scene:
            self.playback_scene.frame_current = self.start
            self.window.scene = self.playback_scene
        return self.playback_scene

    def _display(self, frame, items, *, stream=False):
        self._create_scene()
        self._publish(frame, items, stream=stream)
        if self.window.scene != self.playback_scene:
            self.window.scene = self.playback_scene
        if self.playback_scene.frame_current != frame and not self.follow_editor:
            self.playback_scene.frame_set(frame)
        else:
            self.window.view_layer.update()

    def show(self, frame):
        if frame not in self.frames:
            return False
        self._display(frame, self.frames[frame])
        return True

    def present(self, graph, frame):
        if not self.follow_editor and self.show(frame):
            return True
        if not self.follow_editor and not self.streaming and self.start <= frame <= self.end:
            try:
                self.frames[frame] = self._collect(graph)
                self._display(frame, self.frames[frame])
                self._free_stream_meshes()
                return True
            except (MemoryError, OSError, RuntimeError, ValueError, KeyError, StopIteration) as exc:
                self.streaming = True
                self.failed = str(exc) or "Mesh cache budget reached"
                self._clear_samples()
        old = self._stream_meshes
        self._stream_meshes = []
        items = self._collect(graph, stream=True)
        self._display(frame, items, stream=True)
        for mesh in old:
            bpy.data.meshes.remove(mesh)
        return True

    def _free_stream_meshes(self):
        for mesh in self._stream_meshes:
            bpy.data.meshes.remove(mesh)
        self._stream_meshes.clear()

    def close(self):
        if self._handler in bpy.app.handlers.frame_change_pre:
            bpy.app.handlers.frame_change_pre.remove(self._handler)
        if self.window and self.playback_scene and self.window.scene == self.playback_scene:
            self.window.scene = self.source
            self.window.view_layer = self.layer
        self._clear_samples()
        self._free_stream_meshes()
        if self._root:
            bpy.data.objects.remove(self._root, do_unlink=True)
            self._root = None
        if self.playback_scene:
            bpy.data.scenes.remove(self.playback_scene)
            self.playback_scene = None

    def _clear_samples(self):
        for obj in self.objects.values():
            bpy.data.objects.remove(obj, do_unlink=True)
        self.objects.clear()
        for mesh in reversed(self.meshes):
            bpy.data.meshes.remove(mesh)
        self.meshes.clear()
        self.templates.clear()
        self.frames.clear()
        self.last_positions.clear()
        self.position_offsets.clear()
        if self.file:
            self.file.close()
            self.file = None
        self.estimated_bytes = self.disk_bytes = 0
        self._published_frame = None

    def invalidate(self):
        self._clear_samples()
        self.failed = ""
        self.streaming = False
