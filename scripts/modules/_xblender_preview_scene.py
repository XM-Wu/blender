# SPDX-License-Identifier: GPL-2.0-or-later
"""A private render scene for in-process preview of the complete modifier stack."""
from pathlib import Path
import re
import shutil
import tempfile

import bpy

from _xblender_mesh_preview_snapshot import capture_xbone_session, scene_point_caches


def _cache_path(owner, cache):
    if cache.use_external:
        return Path(bpy.path.abspath(cache.filepath, library=owner.library)), (cache.name,)
    library = owner.library
    filepath = bpy.path.abspath(library.filepath) if library and cache.use_library_path else bpy.data.filepath
    if not filepath:
        return None, ()
    path = Path(filepath)
    raw = owner.name.encode('utf8')
    names = (cache.name,) if cache.name else (
        raw.hex().upper(), ''.join(f'{(b if b < 128 else b - 256) & 0xffffffff:02X}' for b in raw))
    return path.parent / ("blendcache_" + path.stem), names


def _isolate_cache(owner, source, cache, directory):
    """Move the *copy's* entire disk namespace before any evaluation or cache reset."""
    if not (source.use_external or source.use_disk_cache):
        return
    directory.mkdir()
    if source.is_baked or source.use_external:
        location, names = _cache_path(owner, source)
        index = source.index
        if location and location.is_dir():
            for old in location.glob('*.bphys'):
                for name in names:
                    suffix = old.stem.removeprefix(name + "_")
                    if suffix == old.stem:
                        continue
                    pattern = r'-?\d+_' + f'{index:02}' if index >= 0 else r'-?\d+'
                    if re.fullmatch(pattern, suffix):
                        shutil.copyfile(old, directory / ("sample_" + suffix + old.suffix))
                        break
    # Disk cache name/path updates can rename or clear files when in internal
    # mode. External mode only scans; set it first, then direct all writes to
    # this session's own directory, including future cache resets.
    cache.use_external = True
    cache.filepath = str(directory)
    cache.name = "sample"


class ExactScene:
    def __init__(self, source_scene, layer, owner):
        self.scene = self.layer = self.owner = None
        self.objects = {}
        self._owned = set()
        self._directory = tempfile.TemporaryDirectory(prefix="xblender-render-preview-")
        try:
            self._load(source_scene, layer, owner)
        except Exception:
            self.close()
            raise

    def _load(self, source, layer, owner):
        import xbone_dynamics as xb

        directory = Path(self._directory.name)
        path = directory / "scene.blend"
        baked = any(cache.is_baked for _, cache in scene_point_caches(source))
        bpy.data.libraries.write(str(path), {source}, path_remap='ABSOLUTE', copy_caches=baked)
        before = {item.session_uid for item in bpy.data.user_map()}
        # This synchronous append creates runtime evaluation data. User import
        # hooks describe an authoring operation and may change the active rig or
        # create persistent objects. The append itself still runs native remapping.
        handlers = (bpy.app.handlers.blend_import_pre, bpy.app.handlers.blend_import_post)
        saved_handlers = [list(group) for group in handlers]
        try:
            for group in handlers:
                group.clear()
            with bpy.data.libraries.load(str(path), recursive=True, reuse_local_id=False) as (src, dst):
                names = list(src.objects)
                originals = [bpy.data.objects.get((name, None)) for name in names]
                dst.scenes = [source.name]
                dst.objects = names
        finally:
            for group, saved in zip(handlers, saved_handlers):
                group[:0] = saved
            self._owned = {item for item in bpy.data.user_map() if item.session_uid not in before}
        for item in self._owned:
            if item.is_editable and not item.is_runtime_data:
                item.is_runtime_data = True
        self.scene = dst.scenes[0]
        self.scene["_xblender_private_preview"] = True
        self.objects = {a: b for a, b in zip(originals, dst.objects) if a and b}
        # Indirectly linked objects are not listed among a library's local object
        # names. The copied collections preserve their source membership/order.
        visited = set()
        def members(a, b):
            if a in visited:
                return
            visited.add(a)
            for src_obj, dst_obj in zip(a.objects, b.objects):
                self.objects.setdefault(src_obj, dst_obj)
                if src_obj.instance_collection and dst_obj.instance_collection:
                    members(src_obj.instance_collection, dst_obj.instance_collection)
            for ac, bc in zip(a.children, b.children):
                members(ac, bc)
        members(source.collection, self.scene.collection)
        self.owner = self.objects[owner]
        self.layer = self.scene.view_layers[layer.name]
        if self.owner not in self._owned:
            raise ValueError("Unable to create an independent copy of the preview object")
        sources = {clone: obj for obj, clone in self.objects.items()}
        sources[self.scene] = source
        for i, (clone, cache) in enumerate(scene_point_caches(self.scene)):
            if clone not in self._owned:
                continue
            original = sources.get(clone)
            if original and (cache.use_external or cache.use_disk_cache):
                _isolate_cache(original, original.path_resolve(cache.path_from_id()), cache,
                               directory / f"physics-{i}")
        for original, clone in self.objects.items():
            if clone not in self._owned:
                continue
            for mod in clone.modifiers:
                if mod.type != 'FLUID' or not mod.domain_settings:
                    continue
                domain = mod.domain_settings
                scratch = directory / f"fluid-{clone.session_uid}-{mod.persistent_uid}"
                if domain.has_cache_baked_any:
                    src_domain = original.modifiers[mod.name].domain_settings
                    cache_dir = Path(bpy.path.abspath(src_domain.cache_directory, library=original.library))
                    if cache_dir.is_dir():
                        shutil.copytree(cache_dir, scratch)
                domain.cache_directory = str(scratch)
        # Copies of a running XBone preview retain its temporary constraints/driver
        # targets. Touch only IDs from this import and restore its authored bake.
        targets = {obj for obj in self.objects.values() if obj in self._owned and obj.get(xb.TARGET_TAG)}
        for obj in self.objects.values():
            if obj not in self._owned or not xb.is_xbone(obj):
                continue
            if obj.animation_data:
                for fc in list(obj.animation_data.drivers):
                    if any(t.id in targets for var in fc.driver.variables for t in var.targets):
                        obj.animation_data.drivers.remove(fc)
            for bone in obj.pose.bones:
                for con in list(bone.constraints):
                    if con.type == 'COPY_ROTATION' and con.target in targets:
                        bone.constraints.remove(con)
        state = capture_xbone_session(source)
        if state:
            rig = self.objects.get(source.objects.get(state['rig']))
            if rig in self._owned:
                restore = set(map(tuple, state['restore']))
                for bone, con in xb.timeline.constraints(rig, rig.xbone_dynamics.baked_target):
                    if (bone.name, con.name) in restore:
                        con.mute = False
                anim = rig.animation_data
                if not state['had_animation_data'] and anim and not (anim.drivers or anim.action or anim.nla_tracks):
                    rig.animation_data_clear()
        self.objects = {src_obj: obj for src_obj, obj in self.objects.items() if obj not in targets}
        self._owned.difference_update(targets)
        if targets:
            bpy.data.batch_remove(targets)

    def close(self):
        # Drop only IDs created by the append; the artist may have created other
        # objects/actions while the preview window was open.
        self.scene = self.layer = self.owner = None
        self.objects.clear()
        if self._owned:
            bpy.data.batch_remove(self._owned)
            self._owned.clear()
        if self._directory:
            self._directory.cleanup()
            self._directory = None
