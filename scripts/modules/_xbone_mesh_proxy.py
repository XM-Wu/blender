# SPDX-License-Identifier: GPL-2.0-or-later
"""Temporarily replace skinned meshes with their pose-independent modifier prefix applied.

Blender re-runs a whole modifier stack whenever any modifier in it changes. A pose
change therefore re-subdivides a mesh whose Subdivision sits before its Armature
modifier, although that part of the result cannot change while the timeline is
paused. During the live preview each such object borrows a mesh holding the
evaluated prefix, and the prefix modifiers are switched off in the viewport. The
Armature modifier and everything after it then evaluate exactly as before.
"""

import bpy
import numpy as np

SOURCE_TAG = "_xbone_proxy_source"
MODIFIERS_TAG = "_xbone_proxy_modifiers"
COUNT_TAG = "_xbone_proxy_vertex_count"
NO_COUNT = -1

# Their result is a function of the mesh, their settings and the listed objects.
_STATIC_TYPES = {
    'ARRAY', 'BEVEL', 'DECIMATE', 'DISPLACE', 'EDGE_SPLIT', 'LAPLACIANSMOOTH', 'MIRROR',
    'MULTIRES', 'NORMAL_EDIT', 'SHRINKWRAP', 'SMOOTH', 'SOLIDIFY', 'SUBSURF', 'TRIANGULATE',
    'UV_PROJECT', 'UV_WARP', 'VERTEX_WEIGHT_EDIT', 'VERTEX_WEIGHT_MIX', 'VERTEX_WEIGHT_PROXIMITY',
    'WEIGHTED_NORMAL', 'WELD',
}
_SKIN_PREFIXES = ("_skin_source", "_skin_deform_source")


def _object_refs(owner):
    for prop in owner.bl_rna.properties:
        if prop.type == 'POINTER' and getattr(prop.fixed_type, "identifier", "") == 'Object':
            target = getattr(owner, prop.identifier, None)
            if target is not None:
                yield target


def _armature_index(obj, rig):
    for i, mod in enumerate(obj.modifiers):
        if mod.type == 'ARMATURE' and mod.object == rig and mod.show_viewport:
            return i
    return -1


def _drives_modifiers(obj):
    anim = obj.animation_data
    return bool(anim) and any(fc.data_path.startswith("modifiers[") for fc in anim.drivers)


class _Motion:
    """Whether an object's transform or geometry may change while the preview runs.

    'POSE' follows the simulated rig, 'TIME' changes only with the frame, '' is static.
    """

    def __init__(self, rig):
        self.rig = rig
        self.memo = {}

    def transform(self, obj):
        result = ''
        item = obj
        while item:
            anim = item.animation_data
            if (item == self.rig or item.type == 'ARMATURE' or item.constraints or item.parent_type != 'OBJECT'
                    or (anim and anim.drivers)):
                return 'POSE'
            if anim and (anim.action or anim.nla_tracks):
                result = 'TIME'
            item = item.parent
        return result

    def __call__(self, obj):
        if obj in self.memo:
            return self.memo[obj]
        self.memo[obj] = 'POSE'  # A reference cycle counts as dependent.
        result = self.transform(obj)
        if result != 'POSE' and obj.type != 'EMPTY':
            if obj.type != 'MESH' and getattr(obj, "modifiers", None):
                result = 'POSE'
            for mod in getattr(obj, "modifiers", ()) if result != 'POSE' else ():
                if not mod.show_viewport or mod.type == 'COLLISION':
                    continue
                if mod.type not in _STATIC_TYPES:
                    result = 'POSE'
                    break
                for ref in _object_refs(mod):
                    kind = self(ref)
                    if kind == 'POSE':
                        result = 'POSE'
                        break
                    result = result or kind
                if result == 'POSE':
                    break
        self.memo[obj] = result
        return result


def _prefix(obj, rig, motion):
    """The enabled modifiers before the Armature modifier, if they may be baked."""
    index = _armature_index(obj, rig)
    if index <= 0 or obj.mode != 'OBJECT' or obj.data.shape_keys or obj.data.animation_data:
        return None, ''
    if obj.data.is_editmode or _drives_modifiers(obj):
        return None, ''
    mods = [m for m in obj.modifiers[:index] if m.show_viewport]
    if not mods:
        return None, ''
    kind = ''
    refs = False
    for mod in mods:
        if mod.type not in _STATIC_TYPES:
            return None, ''
        for ref in _object_refs(mod):
            refs = True
            ref_kind = motion(ref)
            if ref_kind == 'POSE':
                return None, ''
            kind = kind or ref_kind
        texture = getattr(mod, "texture", None)
        if texture and texture.animation_data:
            return None, ''
    if refs:
        # Referenced objects act in this object's space.
        own = motion.transform(obj)
        if own == 'POSE':
            return None, ''
        kind = kind or own
    return mods, kind


def _renumber_skin_indices(obj, mesh):
    """Weight Layers channels are valid only on the topology whose indices count up from one."""
    count = len(mesh.vertices)
    for key in _SKIN_PREFIXES:
        name = obj.get(key)
        attr = mesh.attributes.get(name) if isinstance(name, str) and name else None
        if attr and attr.domain == 'POINT' and attr.data_type == 'INT':
            attr.data.foreach_set("value", np.arange(1, count + 1, dtype=np.int32))


def _exposed(obj, layer):
    """Whether the user may edit or paint this object's mesh data next.

    Multi-object editing takes along the selected meshes once a mesh is active.
    """
    active = layer.objects.active
    if obj == active or obj.mode != 'OBJECT':
        return True
    return bool(active and active.type == 'MESH' and obj.select_get(view_layer=layer))


def restore(obj):
    """Put back the authored mesh and modifiers of one object, if it holds a proxy."""
    proxy = obj.data
    source = proxy.get(SOURCE_TAG) if proxy else None
    if source is None:
        return False
    obj.data = source
    for name in proxy.get(MODIFIERS_TAG, ()):
        mod = obj.modifiers.get(name)
        if mod:
            mod.show_viewport = True
    count = proxy.get(COUNT_TAG, NO_COUNT)
    if count == NO_COUNT:
        if "_skin_vertex_count" in obj:
            del obj["_skin_vertex_count"]
    else:
        obj["_skin_vertex_count"] = count
    if proxy.users == 0:
        bpy.data.meshes.remove(proxy)
    return True


def restore_all():
    """Clean proxies an undo step or an autosave recovered."""
    changed = False
    for obj in bpy.data.objects:
        if obj.type == 'MESH' and obj.data and obj.data.get(SOURCE_TAG) is not None:
            changed |= restore(obj)
    for mesh in [m for m in bpy.data.meshes if m.get(SOURCE_TAG) is not None and m.users == 0]:
        bpy.data.meshes.remove(mesh)
    return changed


class MeshProxies:
    """Proxies of every visible skinned mesh of one rig in one view layer."""

    def __init__(self, rig, layer):
        self.rig = rig
        self.layer = layer
        self.objects = []
        self.time_dependent = False

    def candidates(self):
        motion = _Motion(self.rig)
        # Evaluated, visible objects. visible_get() also applies an operator's 3D view context.
        drawn = {inst.object.original for inst in self.layer.depsgraph.object_instances
                 if not inst.is_instance and inst.object.type == 'MESH'}
        found = []
        for obj in self.layer.objects:
            if obj.type != 'MESH' or obj not in drawn or _exposed(obj, self.layer):
                continue
            if obj.data.get(SOURCE_TAG) is not None:
                continue
            mods, kind = _prefix(obj, self.rig, motion)
            if mods:
                found.append((obj, mods, kind))
        return found

    def install(self):
        found = self.candidates()
        if not found:
            return
        # Evaluate every object up to its Armature modifier in one pass.
        disabled = []
        for obj, mods, _kind in found:
            index = _armature_index(obj, self.rig)
            for mod in obj.modifiers[index:]:
                if mod.show_viewport:
                    mod.show_viewport = False
                    disabled.append(mod)
        try:
            self.layer.update()
            graph = self.layer.depsgraph
            meshes = []
            for obj, mods, kind in found:
                evaluated = obj.evaluated_get(graph)
                mesh = bpy.data.meshes.new_from_object(evaluated, preserve_all_data_layers=True, depsgraph=graph)
                mesh.name = f"{obj.data.name} (XBone Preview)"
                meshes.append(mesh)
        finally:
            for mod in disabled:
                mod.show_viewport = True
        for (obj, mods, kind), mesh in zip(found, meshes):
            _renumber_skin_indices(obj, mesh)
            mesh[SOURCE_TAG] = obj.data
            mesh[MODIFIERS_TAG] = [m.name for m in mods]
            mesh[COUNT_TAG] = obj.get("_skin_vertex_count", NO_COUNT)
            if "_skin_vertex_count" in obj:
                obj["_skin_vertex_count"] = len(mesh.vertices)
            for mod in mods:
                mod.show_viewport = False
            obj.data = mesh
            self.objects.append(obj)
            self.time_dependent |= kind == 'TIME'

    def release_interacted(self):
        """Hand an object its authored mesh before it can be edited or painted."""
        for obj in list(self.objects):
            try:
                if _exposed(obj, self.layer):
                    restore(obj)
                    self.objects.remove(obj)
            except ReferenceError:
                self.objects.remove(obj)

    def restore(self):
        for obj in self.objects:
            try:
                restore(obj)
            except ReferenceError:
                pass
        self.objects.clear()
        self.time_dependent = False

    def refresh(self):
        self.restore()
        self.install()
