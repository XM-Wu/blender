# SPDX-License-Identifier: GPL-2.0-or-later
"""SSDR cloth library: one shared bone set per cloth mesh, one SSDR action per body action.

The cloth mesh and its simulation stay untouched. Each body action is simulated in a
disposable background Blender and the sampled surface is cached on disk in the space of
a rig bone, so clips can be re-fitted, added and reverted without simulating again.
"""

import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

import bpy
import numpy as np
from bpy.app.handlers import persistent
from bpy.props import (BoolProperty, CollectionProperty, EnumProperty, FloatProperty, FloatVectorProperty, IntProperty,
                       PointerProperty, StringProperty)
from bpy_extras.anim_utils import action_ensure_channelbag_for_slot
from mathutils import Matrix

from _ssdr_fit import finish_steps, fit_steps, fit_transforms_steps

SET_TAG, CLIP_TAG, VERSION_TAG = "ssdr_set", "ssdr_clip", "ssdr_skin_version"
WORKER = Path(__file__).with_name("_ssdr_clip_worker.py")


# ---------------------------------------------------------------------------
# Data


def _poll_mesh(_self, obj):
    return obj.type == 'MESH' and not obj.get(SET_TAG)


def _poll_armature(_self, obj):
    return obj.type == 'ARMATURE' and not obj.get(SET_TAG)


def _update_view(self, context):
    apply_view(context, self)


class SSDR_Clip(bpy.types.PropertyGroup):
    action: PointerProperty(name="Body Action", type=bpy.types.Action)
    use: BoolProperty(name="Include", default=True, description="Include this action in batch operations")
    loop: BoolProperty(name="Loop", description="Warm the cloth up over repeated laps and close the SSDR action")
    preroll: IntProperty(name="Preroll", default=30, min=0, max=1000,
                         description="Frames the cloth settles on the first pose before a non-looping action")
    travel: EnumProperty(
        name="Travel", default='FEET',
        description="Move the character through the air while simulating an in-place action. "
                    "Only the simulation moves: the action, root motion and SSDR bones stay in place",
        items=(('NONE', "In Place", "Simulate where the action stands"),
               ('FEET', "From Feet", "Travel at the speed the planted contact bones slide backward, frame by frame"),
               ('MANUAL', "Manual", "Travel at a constant velocity")))
    travel_velocity: FloatVectorProperty(name="Velocity", subtype='VELOCITY', unit='VELOCITY', size=3,
                                         description="Constant travel velocity along the rig's local axes")
    travel_speed: FloatProperty()
    travel_peak: FloatProperty()
    baked: PointerProperty(type=bpy.types.Action)
    previous: PointerProperty(type=bpy.types.Action)
    error: StringProperty()
    note: StringProperty()
    rms: FloatProperty()
    peak: FloatProperty()
    peak_frame: IntProperty()


class SSDR_ClothSet(bpy.types.PropertyGroup):
    source: PointerProperty(name="Cloth Mesh", type=bpy.types.Object, poll=_poll_mesh,
                            description="The simulated mesh. It is sampled, never modified")
    rig: PointerProperty(name="Character Rig", type=bpy.types.Object, poll=_poll_armature)
    bone: StringProperty(name="Parent Bone", description="SSDR bones are children of this deform bone")
    prefix: StringProperty(name="Bone Prefix")
    bones: IntProperty(name="Bones", default=96, min=1, max=1024)
    iterations: IntProperty(name="Fit Iterations", default=12, min=1, max=100)
    fit_frames: IntProperty(name="Skin Fit Frames", default=600, min=10, max=20000,
                            description="Frames sampled evenly from all cached actions to fit the shared skin")
    warmup: IntProperty(name="Minimum Warm-up Laps", min=1, max=64, default=3)
    tolerance: FloatProperty(name="Loop Tolerance", subtype='DISTANCE', precision=5, min=.000001, default=.002)
    air_drag: FloatProperty(name="Travel Air Drag", default=1., min=0., soft_max=4.,
                            description="Still-air drag on the cloth of travelling actions. 1 pushes a face moving "
                                        "square to itself at 5 m/s as hard as gravity pulls it. Blender's own air "
                                        "damping is far too weak at running speed")
    feet: StringProperty(name="Contact Bones",
                         description="Comma-separated rig bones whose heads touch the ground, for travel from feet")
    workers: IntProperty(name="Parallel Simulations", default=max(1, min(4, (os.cpu_count() or 4) // 4)), min=1, max=32)
    cache_dir: StringProperty(name="Cache Folder", subtype='DIR_PATH', options={'PATH_SUPPORTS_BLEND_RELATIVE'},
                              description="Sampled cloth per action. Empty uses Blender's user cache folder")
    armature: PointerProperty(type=bpy.types.Object)
    skin: PointerProperty(type=bpy.types.Object)
    skin_version: IntProperty()
    topology: StringProperty()
    view: EnumProperty(name="Display", items=(('ORIGINAL', "Original", "Show the simulated cloth mesh"),
                                              ('SSDR', "SSDR", "Show the skin driven by the baked SSDR bones")),
                       default='ORIGINAL', update=_update_view)
    source_was_hidden: BoolProperty()
    source_was_render_hidden: BoolProperty()
    clips: CollectionProperty(type=SSDR_Clip)
    index: IntProperty(min=0)


classes = (SSDR_Clip, SSDR_ClothSet)


def active_set(context):
    cfg = context.scene.ssdr
    return cfg.sets[cfg.set_index] if cfg.set_index < len(cfg.sets) else None


def safe(name):
    return re.sub(r'[^\w.-]+', '_', name, flags=re.UNICODE).strip('_') or "_"


def default_prefix(name):
    return "ssdr_" + re.sub(r'[^A-Za-z0-9]+', '_', name).strip('_').lower() + "_"


def cache_folder(cset):
    if cset.cache_dir:
        base = Path(bpy.path.abspath(cset.cache_dir))
        if cset.cache_dir.startswith('//') and not bpy.data.filepath:
            raise ValueError("Save the blend file or choose an absolute cache folder")
    else:
        blend = bpy.data.filepath or "unsaved"
        key = hashlib.sha1(os.path.normcase(os.path.abspath(blend)).encode()).hexdigest()[:10]
        base = user_cache() / f"{safe(Path(blend).stem)}-{key}"
    return base / safe(cset.name)


def user_cache():
    """Per-user cache folder: Blender's Python API has no cache resource."""
    if os.name == 'nt':
        root = Path(os.environ.get('LOCALAPPDATA') or tempfile.gettempdir()) / "Blender Foundation" / "Blender" / "Cache"
    elif sys.platform == 'darwin':
        root = Path.home() / "Library" / "Caches" / "Blender"
    else:
        root = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / ".cache") / "blender"
    return root / "ssdr"


def clip_cache(cset, clip):
    return cache_folder(cset) / (safe(clip.action.name) + ".npz")


def clip_range(action):
    first, last = action.frame_range
    return int(round(first)), int(round(last))


def channels(action):
    for layer in action.layers:
        for strip in layer.strips:
            for bag in strip.channelbags:
                yield from bag.fcurves


_action_keys = {}   # action pointer -> digest of its curves; dropped when the depsgraph reports the action
_cache_headers = {}  # cache path -> (mtime, fingerprint, topology)


def fingerprint(cset, clip):
    """Everything that changes the sampled cloth for this action besides the cloth setup itself."""
    action = clip.action
    key = _action_keys.get(action.as_pointer())
    if key is None:
        key = _action_keys[action.as_pointer()] = _action_digest(action)
    return hashlib.sha1(json.dumps([key, cset.source.name, cset.rig.name, cset.bone, clip_range(action),
                                    clip.loop, clip.preroll if not clip.loop else 0,
                                    cset.warmup if clip.loop else 0,
                                    cset.tolerance if clip.loop else 0, travel_request(cset, clip)]).encode()).hexdigest()


def contact_bones(cset):
    return [n.strip() for n in cset.feet.split(",") if n.strip()]


def travel_request(cset, clip):
    if clip.travel == 'FEET' and contact_bones(cset):
        return dict(mode='FEET', bones=contact_bones(cset), air=cset.air_drag)
    if clip.travel == 'MANUAL' and any(clip.travel_velocity):
        return dict(mode='MANUAL', velocity=list(clip.travel_velocity), air=cset.air_drag)
    return None


def _action_digest(action):
    digest = hashlib.sha1()
    digest.update(f"{action.use_cyclic}".encode())
    for curve in channels(action):
        digest.update(f"{curve.data_path}[{curve.array_index}]{curve.mute}{curve.extrapolation}".encode())
        count = len(curve.keyframe_points)
        for prop in ('co', 'handle_left', 'handle_right'):
            values = np.empty(count * 2, dtype=np.float32)
            curve.keyframe_points.foreach_get(prop, values)
            digest.update(values.tobytes())
        modes = np.empty(count, dtype=np.int32)
        curve.keyframe_points.foreach_get('interpolation', modes)
        digest.update(modes.tobytes())
        digest.update(",".join(m.type for m in curve.modifiers).encode())
    return digest.hexdigest()


def read_cache(path, expected=None, topology=None):
    """Return the cached samples, or None when missing or out of date."""
    try:
        with np.load(path) as data:
            if expected is not None and str(data['fingerprint']) != expected:
                return None
            if topology and str(data['topology']) != topology:
                return None
            return dict(positions=data['positions'], frames=data['frames'], topology=str(data['topology']),
                        stats=json.loads(str(data['stats'])))
    except (OSError, KeyError, ValueError):
        return None


def cache_state(cset, clip):
    if not clip.action:
        return 'MISSING'
    try:
        path = clip_cache(cset, clip)
    except ValueError:
        return 'NONE'
    try:
        mtime = path.stat().st_mtime_ns
    except OSError:
        return 'NONE'
    header = _cache_headers.get(str(path))
    if header is None or header[0] != mtime:
        try:
            with np.load(path) as data:
                header = _cache_headers[str(path)] = (mtime, str(data['fingerprint']), str(data['topology']))
        except (OSError, KeyError, ValueError):
            return 'NONE'
    same = header[1] == fingerprint(cset, clip)
    fits = not cset.topology or header[2] == cset.topology
    return 'CURRENT' if same and fits else 'STALE'


def clip_state(cset, clip):
    """One word for the list: Baked, Stale (inputs changed), Simulated or empty."""
    if not clip.action:
        return 'MISSING'
    cache = cache_state(cset, clip)
    if clip.baked and clip.baked.get(VERSION_TAG) == cset.skin_version:
        return 'BAKED' if cache == 'CURRENT' else 'STALE'
    return 'SIMULATED' if cache == 'CURRENT' else 'NONE'


def rig_actions(rig):
    """Actions with a slot for this rig, excluding baked SSDR actions."""
    for action in bpy.data.actions:
        if action.get(CLIP_TAG) is not None or not action.is_editable:
            continue
        if any(s.identifier == 'OB' + rig.name for s in action.slots) and any(True for _ in channels(action)):
            yield action


# ---------------------------------------------------------------------------
# Skin and SSDR armature


def skin_ready(cset):
    return bool(cset.armature and cset.skin and cset.armature.type == 'ARMATURE' and
                len(cset.armature.data.bones) and cset.skin.type == 'MESH')


def skin_solution(cset):
    """Rest positions (parent bone space), weights and pivots of the current skin."""
    skin, arm = cset.skin, cset.armature
    mesh = skin.data
    rest = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get('co', rest.ravel())
    names = [b.name for b in arm.data.bones]
    column = {g.index: names.index(g.name) for g in skin.vertex_groups if g.name in names}
    weights = np.zeros((len(rest), len(names)))
    for v in mesh.vertices:
        for g in v.groups:
            if g.group in column:
                weights[v.index, column[g.group]] = g.weight
    pivots = np.array([b.head_local[:] for b in arm.data.bones])
    return rest, weights, pivots, names


def link_like(obj, reference, context):
    collections = [c for c in reference.users_collection if c.library is None] or [context.scene.collection]
    for coll in collections:
        if obj.name not in coll.objects:
            coll.objects.link(obj)


def evaluated_copy(context, source):
    """A mesh with the evaluated topology, UVs and materials of the cloth."""
    layer = context.view_layer
    hidden = source.hide_get(view_layer=layer)
    try:
        if hidden:
            source.hide_set(False, view_layer=layer)
        graph = context.evaluated_depsgraph_get()
        return bpy.data.meshes.new_from_object(source.evaluated_get(graph), preserve_all_data_layers=True,
                                               depsgraph=graph)
    finally:
        if hidden:
            source.hide_set(True, view_layer=layer)


def edges_of(mesh):
    edges = np.empty(len(mesh.edges) * 2, dtype=np.int32)
    mesh.edges.foreach_get('vertices', edges)
    return edges.reshape(-1, 2)


def solidify_sheet_size(source, mesh):
    '''Recognize the two ordered sheets from a final Simple Solidify, excluding the rim.'''
    last = next((m for m in reversed(list(source.modifiers)) if m.show_viewport), None)
    if not last or last.type != 'SOLIDIFY' or last.solidify_mode != 'EXTRUDE' or last.use_rim_only:
        return 0
    n, odd = divmod(len(mesh.vertices), 2)
    if odd or not n:
        return 0
    # Require corresponding faces with opposite winding. Never infer pairs by proximity
    # in folded cloth, or assume arbitrary later modifiers preserved vertex order.
    faces = [tuple(p.vertices) for p in mesh.polygons]
    count = next((i for i, f in enumerate(faces) if max(f) >= n), len(faces))
    if not count or 2 * count > len(faces):
        return 0
    for a, b in zip(faces[:count], faces[count:2 * count]):
        if tuple(v + n for v in (a[0], *a[:0:-1])) != b:
            return 0
    if any(min(f) >= n or max(f) < n for f in faces[2 * count:]):
        return 0
    return n


def fit_skin_steps(cset, mesh, rest, target):
    '''Fit the mid-surface once. Keep the original thickness, rim and UVs on the render mesh.'''
    edges = edges_of(mesh)
    n = solidify_sheet_size(cset.source, mesh)
    if n:
        rest = (rest[:n] + rest[n:]) * .5
        target = (target[:, :n] + target[:, n:]) * .5
        edges = edges[(edges < n).all(axis=1)]
    (pivots, weights, _, _), _ = yield from fit_steps(target, edges, cset.bones, cset.iterations, rest=rest)
    if n:
        weights = np.concatenate((weights, weights))
    return pivots, weights


def build_skin(context, cset, mesh, pivots, weights):
    """Create or rebuild the SSDR armature and skin. The armature is bone-parented to the
    rig so its object space equals the parent bone's space."""
    rig = cset.rig
    parent = rig.data.bones[cset.bone]
    layer = context.view_layer
    arm_obj = cset.armature
    if arm_obj is None or arm_obj.type != 'ARMATURE':
        data = bpy.data.armatures.new(f"{cset.name} SSDR")
        arm_obj = bpy.data.objects.new(f"{cset.name} SSDR Rig", data)
        arm_obj[SET_TAG] = cset.name
        link_like(arm_obj, cset.source, context)
        cset.armature = arm_obj
    arm = arm_obj.data
    arm.display_type = 'STICK'
    arm_obj.parent = rig
    arm_obj.parent_type = 'BONE'
    arm_obj.parent_bone = cset.bone
    arm_obj.matrix_parent_inverse = Matrix.Translation((0, -parent.length, 0))
    arm_obj.matrix_basis = Matrix.Identity(4)
    if arm_obj.animation_data:
        arm_obj.animation_data.action = None
        for track in list(arm_obj.animation_data.nla_tracks):
            arm_obj.animation_data.nla_tracks.remove(track)
    _sync_signatures.pop(arm_obj.as_pointer(), None)

    active, mode_hidden = layer.objects.active, arm_obj.hide_get(view_layer=layer)
    names = [f"{cset.prefix}{i + 1:03d}" for i in range(len(pivots))]
    length = max(float(np.linalg.norm(np.ptp(pivots, axis=0))) * .025, .004)
    try:
        arm_obj.hide_set(False, view_layer=layer)
        layer.objects.active = arm_obj
        bpy.ops.object.mode_set(mode='EDIT')
        for bone in list(arm.edit_bones):
            arm.edit_bones.remove(bone)
        for name, pivot in zip(names, pivots):
            bone = arm.edit_bones.new(name)
            bone.head = pivot
            bone.tail = pivot + np.array([0., length, 0.])
            bone.use_deform = True
    finally:
        if arm_obj.mode == 'EDIT':
            bpy.ops.object.mode_set(mode='OBJECT')
        layer.objects.active = active
        arm_obj.hide_set(mode_hidden, view_layer=layer)
    for pb in arm_obj.pose.bones:
        pb.rotation_mode = 'QUATERNION'
        pb.location, pb.rotation_quaternion, pb.scale = (0, 0, 0), (1, 0, 0, 0), (1, 1, 1)

    skin = cset.skin
    if skin is None or skin.type != 'MESH':
        skin = bpy.data.objects.new(f"{cset.name} SSDR Skin", mesh)
        skin[SET_TAG] = cset.name
        link_like(skin, cset.source, context)
        cset.skin = skin
    else:
        old = skin.data
        skin.data = mesh
        if not old.users:
            bpy.data.meshes.remove(old)
    mesh.name = f"{cset.name} SSDR Skin"
    for slot, original in zip(skin.material_slots, cset.source.material_slots):
        if original.link == 'OBJECT':
            slot.link, slot.material = 'OBJECT', original.material
    skin.vertex_groups.clear()
    for b, name in enumerate(names):
        group = skin.vertex_groups.new(name=name)
        for v in np.flatnonzero(weights[:, b] > 0):
            group.add([int(v)], float(weights[v, b]), 'REPLACE')
    skin.parent = arm_obj
    skin.parent_type = 'OBJECT'
    skin.matrix_parent_inverse = Matrix.Identity(4)
    skin.matrix_basis = Matrix.Identity(4)
    for mod in list(skin.modifiers):
        skin.modifiers.remove(mod)
    skin.modifiers.new("SSDR", 'ARMATURE').object = arm_obj
    arm_obj.hide_set(True, view_layer=layer)


def write_clip_action(cset, clip, frames, rotations, translations):
    arm_obj = cset.armature
    pivots = np.array([b.head_local[:] for b in arm_obj.data.bones])
    action = bpy.data.actions.new(f"{clip.action.name} · SSDR {cset.name}")
    action[SET_TAG], action[CLIP_TAG], action[VERSION_TAG] = cset.name, clip.action.name, cset.skin_version
    action.use_fake_user = True
    action.use_frame_range = True
    action.frame_start, action.frame_end = frames[0], frames[-1]
    action.use_cyclic = clip.loop
    slot = action.slots.new('OBJECT', arm_obj.name)
    bag = action_ensure_channelbag_for_slot(action, slot)
    linear = bpy.types.Keyframe.bl_rna.properties['interpolation'].enum_items['LINEAR'].value
    interpolation = np.full(len(frames), linear, dtype=np.int32)
    for b, bone in enumerate(arm_obj.data.bones):
        quat = np.array([tuple(Matrix(r).to_quaternion()) for r in rotations[:, b]])
        for i in range(1, len(quat)):
            if quat[i - 1] @ quat[i] < 0:
                quat[i] *= -1
        loc = rotations[:, b] @ pivots[b] + translations[:, b] - pivots[b]
        path = f'pose.bones["{bpy.utils.escape_identifier(bone.name)}"]'
        for prop, values in (('location', loc), ('rotation_quaternion', quat)):
            for axis, channel in enumerate(values.T):
                curve = bag.fcurves.new(f"{path}.{prop}", index=axis, group_name=bone.name)
                keys = curve.keyframe_points
                keys.add(len(frames))
                keys.foreach_set('co', np.column_stack((frames, channel)).astype('f').ravel())
                keys.foreach_set('interpolation', interpolation)
                curve.update()
                if clip.loop:
                    curve.modifiers.new('CYCLES')
    return action


def discard_action(action):
    if action and action.get(CLIP_TAG) is not None:
        action.use_fake_user = False
        if not action.users:
            bpy.data.actions.remove(action)


def install_action(cset, clip, action):
    """The newest bake becomes current; the bake it replaces stays available for Revert."""
    if clip.previous and clip.previous != clip.baked:
        discard_action(clip.previous)
    clip.previous = clip.baked
    clip.baked = action


# ---------------------------------------------------------------------------
# Display and mirroring the rig's animation onto the SSDR armature

_sync_signatures = {}


def apply_view(context, cset):
    layer = context.view_layer

    def show(obj, visible):
        if obj and layer.objects.get(obj.name) == obj:
            obj.hide_set(not visible, view_layer=layer)
            obj.hide_render = not visible

    if not cset.source:
        return
    if cset.view == 'SSDR':
        if not skin_ready(cset):
            cset['view'] = 0  # Without a skin there is nothing to show instead.
            return
        if cset.source.visible_get(view_layer=layer):
            cset.source_was_hidden = False
            cset.source_was_render_hidden = cset.source.hide_render
        show(cset.source, False)
        show(cset.skin, True)
        sync_set(cset)
    else:
        show(cset.skin, False)
        if layer.objects.get(cset.source.name) == cset.source:
            cset.source.hide_set(cset.source_was_hidden, view_layer=layer)
            cset.source.hide_render = cset.source_was_render_hidden


def _baked_map(cset):
    version = cset.skin_version
    return {c.action: c.baked for c in cset.clips
            if c.action and c.baked and c.baked.get(VERSION_TAG) == version}


def _strip_signature(strip):
    return (strip.name, strip.type, strip.action and strip.action.name, strip.frame_start, strip.frame_end,
            strip.action_frame_start, strip.action_frame_end, strip.scale, strip.repeat, strip.mute,
            strip.blend_type, strip.extrapolation, strip.blend_in, strip.blend_out, strip.use_reverse,
            strip.influence, strip.use_animated_influence)


def _reset_bind_pose(arm):
    # Unlinking an action leaves its last evaluated transforms on the pose channels.
    for pb in arm.pose.bones:
        pb.matrix_basis = Matrix.Identity(4)


def sync_set(cset):
    """Give the SSDR armature the baked counterpart of whatever drives the rig: its active
    action and every NLA strip. Adding or rearranging body actions needs no SSDR work."""
    arm, rig = cset.armature, cset.rig
    if not (arm and rig and arm.type == 'ARMATURE'):
        return
    mapping = _baked_map(cset)
    src = rig.animation_data
    signature = (cset.skin_version, tuple(sorted((a.name, b.name) for a, b in mapping.items())),
                 src and (src.action and src.action.name, src.use_nla, src.action_blend_type,
                          src.action_influence, src.action_extrapolation,
                          tuple((t.name, t.mute, t.is_solo, tuple(_strip_signature(s) for s in t.strips))
                                for t in src.nla_tracks)))
    key = arm.as_pointer()
    if _sync_signatures.get(key) == signature:
        return
    _sync_signatures[key] = signature
    dst = arm.animation_data_create()
    for track in list(dst.nla_tracks):
        dst.nla_tracks.remove(track)
    baked = mapping.get(src.action) if src else None
    dst.action = baked
    if baked:
        dst.action_slot = baked.slots[0]
    if not src:
        dst.use_nla = False
        _reset_bind_pose(arm)
        return
    dst.action_blend_type, dst.action_influence = src.action_blend_type, src.action_influence
    dst.action_extrapolation = src.action_extrapolation
    for track in src.nla_tracks:
        new = dst.nla_tracks.new()
        new.name, new.mute = track.name, track.mute
        for strip in track.strips:
            action = mapping.get(strip.action) if strip.type == 'CLIP' else None
            if not action:
                continue
            copy = new.strips.new(strip.name, int(strip.frame_start), action)
            copy.action_slot = action.slots[0]
            copy.use_sync_length = False
            copy.action_frame_start, copy.action_frame_end = strip.action_frame_start, strip.action_frame_end
            copy.scale, copy.repeat = strip.scale, strip.repeat
            copy.frame_start, copy.frame_end = strip.frame_start, strip.frame_end
            copy.blend_type, copy.extrapolation, copy.mute = strip.blend_type, strip.extrapolation, strip.mute
            copy.blend_in, copy.blend_out, copy.use_reverse = strip.blend_in, strip.blend_out, strip.use_reverse
            copy.influence = strip.influence
            copy.use_animated_influence = strip.use_animated_influence
        new.is_solo = track.is_solo
    dst.use_nla = src.use_nla
    if not baked and not (dst.use_nla and any(
            not t.mute and any(not strip.mute for strip in t.strips) for t in dst.nla_tracks)):
        _reset_bind_pose(arm)


def assign_for_action(scene, action):
    """For exporters: pose every SSDR armature for one body action. Returns the sets that
    have no bake for it and are shown at their bind pose."""
    missing = []
    for cset in scene.ssdr.sets:
        if not skin_ready(cset):
            continue
        ad = cset.armature.animation_data_create()
        for track in list(ad.nla_tracks):
            ad.nla_tracks.remove(track)
        ad.use_nla = False
        baked = _baked_map(cset).get(action)
        ad.action = baked
        if baked:
            ad.action_slot = baked.slots[0]
        else:
            missing.append(cset.name)
            _reset_bind_pose(cset.armature)
        _sync_signatures.pop(cset.armature.as_pointer(), None)
    return missing


_syncing = False


@persistent
def _sync_handler(scene, graph=None):
    global _syncing
    if graph is not None:
        for update in graph.updates:
            if isinstance(update.id, bpy.types.Action):
                _action_keys.pop(update.id.original.as_pointer(), None)
    if _syncing or not hasattr(scene, "ssdr"):
        return
    _syncing = True
    try:
        for cset in scene.ssdr.sets:
            if cset.view == 'SSDR':
                sync_set(cset)
    finally:
        _syncing = False


@persistent
def _reset_signatures(_):
    _sync_signatures.clear()
    _action_keys.clear()
    _cache_headers.clear()


# ---------------------------------------------------------------------------
# Batch jobs


def run_workers(context, cset, requests):
    """Simulate several actions in parallel background processes, all from one copy of the scene."""
    if not requests:
        return
    scene = context.scene
    with tempfile.TemporaryDirectory(prefix="ssdr-batch-") as directory:
        work = Path(directory)
        blend = work / "input.blend"
        actions = {bpy.data.actions[r['action']] for r in requests if r.get('action')}
        bpy.data.libraries.write(str(blend), {scene, *actions}, path_remap='ABSOLUTE')
        try:
            import xbone_dynamics
            live = xbone_dynamics._session
            live_rig = live.rig.name if live and live.scene == scene else None
        except (ImportError, AttributeError):
            live_rig = None
        hide = [o.name for o in (cset.skin, cset.armature) if o]
        pending = []
        for i, request in enumerate(requests):
            request.update(scene=scene.name, layer=context.view_layer.name, source=cset.source.name,
                           rig=cset.rig.name, bone=cset.bone, live_rig=live_rig, hide=hide)
            request['out'] = str(Path(request['out']).resolve())
            Path(request['out']).parent.mkdir(parents=True, exist_ok=True)
            for suffix in ('.error', '.progress'):
                Path(request['out']).with_suffix(suffix).unlink(missing_ok=True)
            path = work / f"request{i}.json"
            path.write_text(json.dumps(request), encoding="utf8")
            pending.append((request, path))
        running, failures, done = [], [], 0
        total = len(pending)
        try:
            while pending or running:
                while pending and len(running) < cset.workers:
                    request, path = pending.pop(0)
                    log = open(work / (path.stem + ".log"), "w", encoding="utf8")
                    process = subprocess.Popen(
                        [bpy.app.binary_path, "-b", "--factory-startup", "--disable-autoexec", str(blend),
                         "--python-exit-code", "1", "-P", str(WORKER), "--", str(path)],
                        stdout=log, stderr=subprocess.STDOUT)
                    running.append((request, process, log))
                fractions = []
                for item in list(running):
                    request, process, log = item
                    progress = Path(request['out']).with_suffix('.progress')
                    if process.poll() is None:
                        try:
                            fractions.append(float(progress.read_text()))
                        except (OSError, ValueError):
                            fractions.append(0.)
                        continue
                    log.close()
                    running.remove(item)
                    done += 1
                    progress.unlink(missing_ok=True)
                    error = Path(request['out']).with_suffix('.error')
                    if process.returncode:
                        message = error.read_text(encoding="utf8") if error.exists() else \
                            (work / (Path(log.name).name)).read_text(encoding="utf8", errors="replace")[-400:]
                        error.unlink(missing_ok=True)
                        failures.append((request, message.strip()))
                yield "Simulating cloth", (done + sum(fractions)) / total
                time.sleep(.02)
        finally:
            for request, process, log in running:
                if process.poll() is None:
                    process.kill()
                process.wait()
                log.close()
                out = Path(request['out'])
                for leftover in (out.with_name(out.stem + '.partial.npz'), out.with_suffix('.progress')):
                    leftover.unlink(missing_ok=True)
    return failures


def clip_request(cset, clip):
    first, last = clip_range(clip.action)
    if last - first < (2 if clip.loop else 1):
        raise ValueError(f"{clip.action.name}: the frame range is too short")
    return dict(mode='CLIP', action=clip.action.name, first=first, last=last, loop=clip.loop,
                preroll=clip.preroll, warmup=cset.warmup, tolerance=cset.tolerance, travel=travel_request(cset, clip),
                fingerprint=fingerprint(cset, clip), out=str(clip_cache(cset, clip)))


def validate(context, cset):
    if context.mode != 'OBJECT':
        raise ValueError("Switch to Object Mode")
    if not cset.source or not cset.rig:
        raise ValueError("Choose the cloth mesh and the character rig")
    if cset.bone not in cset.rig.data.bones:
        raise ValueError(f"The rig has no bone named {cset.bone!r}")
    if context.view_layer.objects.get(cset.source.name) != cset.source:
        raise ValueError("Add the cloth mesh to the current view layer")
    clash = {b.name for b in cset.rig.data.bones if b.name.startswith(cset.prefix)} if cset.prefix else set()
    if not cset.prefix or clash:
        raise ValueError("Choose a bone prefix that no rig bone starts with")


def bake_steps(context, cset, clips, *, resimulate=False, rebuild=False):
    """Simulate what is missing or out of date, fit, and write one SSDR action per clip."""
    validate(context, cset)
    clips = [c for c in clips if c.action]
    if not clips and not rebuild:
        raise ValueError("Tick at least one action")
    for clip in clips:
        clip.error = clip.note = ""
    folder = cache_folder(cset)
    folder.mkdir(parents=True, exist_ok=True)
    new_skin = rebuild or not skin_ready(cset)
    requests, by_out = [], {}
    targets = clips
    if new_skin:
        # The shared skin is fitted to every action with cloth samples, so include stale ones.
        targets = list({c.action.name: c for c in [*clips, *(c for c in cset.clips if c.action and
                        cache_state(cset, c) != 'NONE')]}.values())
    for clip in targets:
        if resimulate and clip in clips or cache_state(cset, clip) != 'CURRENT' or \
                (new_skin and read_cache(clip_cache(cset, clip), fingerprint(cset, clip)) is None):
            request = clip_request(cset, clip)
            requests.append(request)
            by_out[request['out']] = clip
    rest_path = folder / "__bind__.npz"
    if new_skin:
        requests.append(dict(mode='REST', fingerprint="rest", out=str(rest_path)))
    for clip in targets:  # Keys edited outside the depsgraph (scripts) must not reuse an old digest.
        _action_keys.pop(clip.action.as_pointer(), None)
    failures = (yield from run_workers(context, cset, requests)) or []
    for request, message in failures:
        if request['mode'] == 'REST':
            raise RuntimeError("Sampling the bind shape failed: " + message)
        by_out[request['out']].error = message
    failed = {id(by_out[r['out']]) for r, _ in failures}
    targets = [c for c in targets if id(c) not in failed]

    if new_skin:
        rest_data = read_cache(rest_path)
        mesh = evaluated_copy(context, cset.source)
        try:
            rest = rest_data['positions'][0].astype(np.float64)
            if len(mesh.vertices) != len(rest):
                raise ValueError("The cloth's evaluated topology differs from its bind shape")
            samples = {}
            for clip in targets:
                data = read_cache(clip_cache(cset, clip), fingerprint(cset, clip), rest_data['topology'])
                if data is not None:
                    samples[clip.action.name] = data['positions']
            if not samples:
                raise ValueError("No action has usable cloth samples to fit the skin")
            total = sum(len(p) for p in samples.values())
            step = max(1, int(np.ceil(total / cset.fit_frames)))
            target = np.concatenate([p[::step] for p in samples.values()]).astype(np.float64)
            pivots, weights = yield from fit_skin_steps(cset, mesh, rest, target)
            mesh.vertices.foreach_set('co', rest.astype('f').ravel())
            mesh.update()
            build_skin(context, cset, mesh, pivots, weights)
            mesh = None
        finally:
            if mesh is not None:
                bpy.data.meshes.remove(mesh)
        cset.skin_version += 1
        cset.topology = rest_data['topology']
        # Bakes against the old bones no longer apply.
        for clip in cset.clips:
            if clip.baked and clip.baked.get(VERSION_TAG) != cset.skin_version:
                discard_action(clip.previous)
                clip.previous = clip.baked
                clip.baked = None
        targets = [c for c in targets if c.action.name in samples]

    rest, weights, _, _ = skin_solution(cset)
    for n, clip in enumerate(targets):
        data = read_cache(clip_cache(cset, clip), fingerprint(cset, clip))
        if data is None:
            clip.error = "No current cloth samples"
            continue
        if data['topology'] != cset.topology:
            clip.error = "The cloth's topology no longer matches the SSDR skin: use Rebuild Shared Bones"
            continue
        steps = fit_transforms_steps(rest, weights, data['positions'])
        try:
            while True:
                stage, fraction = next(steps)
                yield f"Fitting {clip.action.name}", (n + fraction) / len(targets)
        except StopIteration as done:
            (rotations, translations), distances = done.value
        if clip.loop:
            rotations[-1], translations[-1] = rotations[0], translations[0]
        stats = data['stats']
        clip.note = "" if stats.get('settled', True) else (
            f"The loop did not settle in {stats['warmup']} laps (lap-to-lap RMS {stats['drift'] * 1000:.1f} mm); "
            "the seam was blended closed")
        clip.travel_speed, clip.travel_peak = stats.get('travel_speed', 0.), stats.get('travel_peak', 0.)
        install_action(cset, clip, write_clip_action(cset, clip, data['frames'], rotations, translations))
        clip.rms = float(np.sqrt(np.mean(distances ** 2)))
        clip.peak = float(distances.max())
        clip.peak_frame = int(data['frames'][int(distances.argmax()) // distances.shape[1]])
    _sync_signatures.pop(cset.armature.as_pointer(), None)
    if cset.view == 'SSDR':
        sync_set(cset)
    if failures:
        raise RuntimeError(f"{len(failures)} action(s) failed; see the list for details")


_job = None


class SSDRLibraryJob:
    bl_options = {'REGISTER', 'UNDO', 'BLOCKING'}

    @classmethod
    def poll(cls, context):
        import ssdr_bake
        cset = active_set(context)
        return bool(_job is None and ssdr_bake._job is None and cset and context.mode == 'OBJECT')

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
        try:
            self._steps = self.steps(context)
        except ValueError as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        self._stage, self._fraction = "Preparing", 0.
        self._wm = context.window_manager
        self._timer = self._wm.event_timer_add(.05, window=context.window)
        self._scene = context.scene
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
                for area in context.screen.areas if context.screen else ():
                    area.tag_redraw()

    def modal(self, context, event):
        if _job is not self or event.type == 'ESC' or context.scene != self._scene:
            self.cancel(context)
            self.report({'WARNING'}, "SSDR batch cancelled")
            return {'CANCELLED'}
        if event.type != 'TIMER':
            return {'PASS_THROUGH'}
        try:
            end = time.perf_counter() + .04
            while time.perf_counter() < end:
                self._stage, self._fraction = next(self._steps)
        except StopIteration:
            self.cancel(context)
            self.report({'INFO'}, self.bl_label + ": done")
            return {'FINISHED'}
        except Exception as error:
            self.cancel(context)
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        for area in context.screen.areas:
            if area.type in {'VIEW_3D', 'SSDR'}:
                area.tag_redraw()
        return {'RUNNING_MODAL'}


class SSDR_OT_set_add(bpy.types.Operator):
    """Create an SSDR cloth set from the active cloth mesh and the rig that deforms it"""
    bl_idname = "ssdr.set_add"
    bl_label = "New Cloth Set"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return _job is None and obj is not None and obj.type == 'MESH' and not obj.get(SET_TAG)

    def execute(self, context):
        cfg, source = context.scene.ssdr, context.active_object
        rig = source.find_armature() or next((m.object for m in source.modifiers if m.type == 'ARMATURE' and m.object), None)
        cset = cfg.sets.add()
        cset.name = source.name
        cset.source, cset.prefix = source, default_prefix(source.name)
        cset.source_was_hidden, cset.source_was_render_hidden = source.hide_get(), source.hide_render
        if rig:
            cset.rig = rig
            deform = [b for b in rig.data.bones if b.use_deform]
            cset.bone = next((b.name for b in deform if b.name.lower() in {'pelvis', 'hips', 'hip'}),
                             deform[0].name if deform else "")
            cset.feet = ", ".join(b.name for b in deform
                                  if re.search(r'foot|ball|toe', b.name, re.I) and not re.search(r'twist|ik', b.name, re.I))
            for action in rig_actions(rig):
                add_clip(cset, action)
        cfg.set_index = len(cfg.sets) - 1
        return {'FINISHED'}


def add_clip(cset, action):
    if any(c.action == action for c in cset.clips):
        return None
    clip = cset.clips.add()
    clip.name, clip.action = action.name, action
    clip.loop = looks_cyclic(action)
    return clip


def looks_cyclic(action, tolerance=1e-3):
    """Flagged cyclic, or every channel ends where it starts and something moves in between."""
    curves = list(channels(action))
    if action.use_cyclic or any(m.type == 'CYCLES' for c in curves for m in c.modifiers):
        return True
    first, last = action.frame_range
    if not curves or last - first < 2:
        return False
    moves = False
    for curve in curves:
        start, end = curve.evaluate(first), curve.evaluate(last)
        if abs(start - end) > tolerance * max(1., abs(start)):
            return False
        moves = moves or abs(curve.evaluate((first + last) / 2) - start) > tolerance
    return moves


class SSDR_OT_set_remove(bpy.types.Operator):
    """Remove the cloth set, its SSDR armature, skin and baked actions. The cloth mesh is kept"""
    bl_idname = "ssdr.set_remove"
    bl_label = "Remove Cloth Set"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return _job is None and active_set(context) is not None and context.mode == 'OBJECT'

    def invoke(self, context, event):
        return context.window_manager.invoke_confirm(self, event)

    def execute(self, context):
        cfg = context.scene.ssdr
        cset = cfg.sets[cfg.set_index]
        cset.view = 'ORIGINAL'
        for clip in cset.clips:
            for action in (clip.baked, clip.previous):
                discard_action(action)
        for obj in (cset.skin, cset.armature):
            if obj:
                data = obj.data
                bpy.data.objects.remove(obj, do_unlink=True)
                if not data.users:
                    (bpy.data.meshes if isinstance(data, bpy.types.Mesh) else bpy.data.armatures).remove(data)
        cfg.sets.remove(cfg.set_index)
        cfg.set_index = max(0, min(cfg.set_index, len(cfg.sets) - 1))
        return {'FINISHED'}


class SSDR_OT_clips_add(bpy.types.Operator):
    """Add body actions of the rig that are not in the list yet"""
    bl_idname = "ssdr.clips_add"
    bl_label = "Add Rig Actions"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        cset = active_set(context)
        return _job is None and cset is not None and cset.rig is not None

    def execute(self, context):
        cset = active_set(context)
        added = [a for a in rig_actions(cset.rig) if add_clip(cset, a)]
        self.report({'INFO'}, f"Added {len(added)} action(s)")
        return {'FINISHED'}


class SSDR_OT_clip_remove(bpy.types.Operator):
    """Remove the selected action from the list and delete its SSDR bakes"""
    bl_idname = "ssdr.clip_remove"
    bl_label = "Remove Action"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        cset = active_set(context)
        return _job is None and cset is not None and cset.index < len(cset.clips)

    def execute(self, context):
        cset = active_set(context)
        clip = cset.clips[cset.index]
        for action in (clip.baked, clip.previous):
            discard_action(action)
        cset.clips.remove(cset.index)
        cset.index = max(0, min(cset.index, len(cset.clips) - 1))
        return {'FINISHED'}


class SSDR_OT_clips_select(bpy.types.Operator):
    """Tick actions for the batch"""
    bl_idname = "ssdr.clips_select"
    bl_label = "Select Actions"
    bl_options = {'REGISTER', 'UNDO'}

    mode: EnumProperty(items=(('ALL', "All", ""), ('NONE', "None", ""),
                              ('PENDING', "Not Up to Date", "Actions without a current bake")))

    @classmethod
    def poll(cls, context):
        return _job is None and active_set(context) is not None

    def execute(self, context):
        cset = active_set(context)
        for clip in cset.clips:
            clip.use = self.mode == 'ALL' or (self.mode == 'PENDING' and clip_state(cset, clip) != 'BAKED')
        return {'FINISHED'}


class SSDR_OT_bake_batch(SSDRLibraryJob, bpy.types.Operator):
    """Simulate the ticked actions that changed, fit the shared SSDR bones and write one SSDR action each.
    Press Esc to cancel"""
    bl_idname = "ssdr.bake_batch"
    bl_label = "Bake Ticked Actions"

    resimulate: BoolProperty(name="Simulate Again", options={'SKIP_SAVE'},
                             description="Ignore cached cloth samples, for example after changing cloth settings")
    only_active: BoolProperty(name="Only Selected Action", options={'SKIP_SAVE'})

    def steps(self, context):
        cset = active_set(context)
        if self.only_active:
            clips = [cset.clips[cset.index]] if cset.index < len(cset.clips) else []
        else:
            clips = [c for c in cset.clips if c.use]
        return bake_steps(context, cset, clips, resimulate=self.resimulate)


class SSDR_OT_rebuild_skin(SSDRLibraryJob, bpy.types.Operator):
    """Fit new SSDR bones and weights to every simulated action, then re-bake them all.
    The exported mesh and skeleton change, so re-import the mesh in the engine"""
    bl_idname = "ssdr.rebuild_skin"
    bl_label = "Rebuild Shared Bones"

    def steps(self, context):
        cset = active_set(context)
        return bake_steps(context, cset, [c for c in cset.clips if c.use], rebuild=True)


class SSDR_OT_clip_revert(bpy.types.Operator):
    """Swap the action's current SSDR bake with the one it replaced"""
    bl_idname = "ssdr.clip_revert"
    bl_label = "Revert to Previous Bake"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        cset = active_set(context)
        return bool(_job is None and cset and cset.index < len(cset.clips) and cset.clips[cset.index].previous)

    def execute(self, context):
        cset = active_set(context)
        clip = cset.clips[cset.index]
        if clip.previous.get(VERSION_TAG) != cset.skin_version:
            self.report({'ERROR'}, "The previous bake used bones that were rebuilt since")
            return {'CANCELLED'}
        clip.baked, clip.previous = clip.previous, clip.baked
        _sync_signatures.pop(cset.armature.as_pointer(), None) if cset.armature else None
        if cset.view == 'SSDR':
            sync_set(cset)
        return {'FINISHED'}


class SSDR_OT_clip_clear(bpy.types.Operator):
    """Remove the SSDR bake of the ticked actions; Revert brings it back"""
    bl_idname = "ssdr.clip_clear"
    bl_label = "Clear Bakes"
    bl_options = {'REGISTER', 'UNDO'}

    only_active: BoolProperty(options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return _job is None and active_set(context) is not None

    def execute(self, context):
        cset = active_set(context)
        clips = [cset.clips[cset.index]] if self.only_active and cset.index < len(cset.clips) else \
            [c for c in cset.clips if c.use]
        for clip in clips:
            if clip.baked:
                discard_action(clip.previous)
                clip.previous, clip.baked = clip.baked, None
        if cset.armature:
            _sync_signatures.pop(cset.armature.as_pointer(), None)
            if cset.view == 'SSDR':
                sync_set(cset)
        return {'FINISHED'}


class SSDR_OT_toggle_view(bpy.types.Operator):
    """Switch every cloth set between the simulated cloth and the SSDR skin"""
    bl_idname = "ssdr.toggle_view"
    bl_label = "Toggle SSDR / Original"
    bl_options = {'REGISTER', 'UNDO'}

    view: EnumProperty(items=(('TOGGLE', "Toggle", ""), ('ORIGINAL', "Original", ""), ('SSDR', "SSDR", "")),
                       default='TOGGLE', options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return _job is None and any(skin_ready(s) for s in context.scene.ssdr.sets)

    def execute(self, context):
        sets = [s for s in context.scene.ssdr.sets if skin_ready(s)]
        view = self.view
        if view == 'TOGGLE':
            view = 'ORIGINAL' if any(s.view == 'SSDR' for s in sets) else 'SSDR'
        for cset in sets:
            cset.view = view
        return {'FINISHED'}


operators = (SSDR_OT_set_add, SSDR_OT_set_remove, SSDR_OT_clips_add, SSDR_OT_clip_remove, SSDR_OT_clips_select,
             SSDR_OT_bake_batch, SSDR_OT_rebuild_skin, SSDR_OT_clip_revert, SSDR_OT_clip_clear, SSDR_OT_toggle_view)


# ---------------------------------------------------------------------------
# Interface

_STATE = {'BAKED': ('CHECKMARK', "Baked"), 'STALE': ('ERROR', "Changed since bake"),
          'SIMULATED': ('PHYSICS', "Simulated, not baked"), 'NONE': ('BLANK1', "Not simulated"),
          'MISSING': ('ERROR', "Action missing")}


class SSDR_UL_clips(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_property, index=0, flt_flag=0):
        row = layout.row(align=True)
        row.prop(item, "use", text="")
        states = getattr(self, "_states", None) or {}
        state = 'MISSING' if not item.action else states.get(item.action.name) or clip_state(data, item)
        icon_name, tip = _STATE[state]
        if item.error:
            icon_name = 'CANCEL'
        elif item.note and state == 'BAKED':
            icon_name = 'INFO'
        row.label(text=item.name, icon=icon_name, translate=False)
        if item.loop:
            row.label(text="", icon='FILE_REFRESH')
        if state == 'BAKED':
            mm = 1000 * context.scene.unit_settings.scale_length
            row.label(text=f"{item.rms * mm:.1f} mm", translate=False)

    def filter_items(self, context, data, propname):
        cset = data
        self._states = {c.action.name: clip_state(cset, c) for c in cset.clips if c.action}
        return [], []


def draw_view_toggle(layout, context):
    sets = [s for s in context.scene.ssdr.sets if skin_ready(s)]
    ssdr = any(s.view == 'SSDR' for s in sets)
    row = layout.row(align=True)
    row.enabled = bool(sets) and _job is None
    row.operator("ssdr.toggle_view", text="Original", icon='MOD_CLOTH', depress=not ssdr).view = 'ORIGINAL'
    row.operator("ssdr.toggle_view", text="SSDR", icon='ARMATURE_DATA', depress=ssdr).view = 'SSDR'


def draw_library(layout, context):
    cfg = context.scene.ssdr
    if _job is not None:
        layout.progress(factor=_job._fraction, text=bpy.app.translations.pgettext_iface(_job._stage))
        layout.label(text="Esc to cancel")
    draw_view_toggle(layout, context)
    row = layout.row(align=True)
    row.template_list("UI_UL_list", "ssdr_sets", cfg, "sets", cfg, "set_index", rows=1)
    col = row.column(align=True)
    col.operator("ssdr.set_add", text="", icon='ADD')
    col.operator("ssdr.set_remove", text="", icon='REMOVE')
    cset = active_set(context)
    if not cset:
        layout.label(text="Select the cloth mesh and add a cloth set")
        return
    body = layout.column()
    body.enabled = _job is None
    if cset.armature and cset.rig:
        names = {pb.name for pb in cset.rig.pose.bones}
        if cset.bone not in names:
            body.label(text="The parent bone is missing from the rig", icon='ERROR')
    row = body.row(align=True)
    row.template_list("SSDR_UL_clips", "", cset, "clips", cset, "index", rows=6)
    col = row.column(align=True)
    col.operator("ssdr.clips_add", text="", icon='ADD')
    col.operator("ssdr.clip_remove", text="", icon='REMOVE')
    col.separator()
    col.operator("ssdr.clips_select", text="", icon='CHECKBOX_HLT').mode = 'ALL'
    col.operator("ssdr.clips_select", text="", icon='CHECKBOX_DEHLT').mode = 'NONE'
    col.operator("ssdr.clips_select", text="", icon='FILE_REFRESH').mode = 'PENDING'
    row = body.row(align=True)
    row.scale_y = 1.3
    row.operator("ssdr.bake_batch", icon='RENDER_ANIMATION')
    sub = row.row(align=True)
    sub.operator("ssdr.bake_batch", text="", icon='PHYSICS').resimulate = True
    row = body.row(align=True)
    row.operator("ssdr.clip_clear", icon='X')
    states = [clip_state(cset, c) for c in cset.clips]
    body.label(text=f"{states.count('BAKED')} / {len(states)} baked" +
               (f", {states.count('STALE')} changed" if states.count('STALE') else ""), translate=False)
    clip = cset.clips[cset.index] if cset.index < len(cset.clips) else None
    if clip:
        box = body.box()
        box.label(text=clip.name, icon='ACTION', translate=False)
        if clip.error:
            box.label(text=clip.error[:200], icon='ERROR', translate=False)
        elif clip.note:
            box.label(text=clip.note, icon='INFO', translate=False)
        col = box.column()
        col.use_property_split = True
        col.prop(clip, "loop")
        if not clip.loop:
            col.prop(clip, "preroll")
        col.prop(clip, "travel")
        if clip.travel == 'MANUAL':
            col.prop(clip, "travel_velocity")
        elif clip.travel == 'FEET' and not contact_bones(cset):
            col.label(text="Set the contact bones in the settings", icon='ERROR')
        row = box.row(align=True)
        row.operator("ssdr.bake_batch", text="Bake This Action", icon='RENDER_ANIMATION').only_active = True
        row.operator("ssdr.clip_revert", text="", icon='LOOP_BACK')
        row.operator("ssdr.clip_clear", text="", icon='X').only_active = True
        if clip.baked and clip.baked.get(VERSION_TAG) == cset.skin_version:
            mm = 1000 * context.scene.unit_settings.scale_length
            box.label(text=f"RMS {clip.rms * mm:.2f} mm   Max {clip.peak * mm:.2f} mm @ {clip.peak_frame}",
                      translate=False)
            if clip.travel_peak:
                box.label(text=f"Travel {clip.travel_speed:.2f} m/s average, {clip.travel_peak:.2f} m/s peak",
                          icon='TRACKING_FORWARDS', translate=False)


def draw_settings(layout, context):
    cset = active_set(context)
    if not cset:
        return
    col = layout.column()
    col.enabled = _job is None
    col.use_property_split = True
    col.prop(cset, "name")
    col.prop(cset, "source")
    col.prop(cset, "rig")
    if cset.rig:
        col.prop_search(cset, "bone", cset.rig.data, "bones")
    col.prop(cset, "prefix")
    col.prop(cset, "cache_dir")
    col.prop(cset, "workers")
    col.separator()
    col.prop(cset, "bones")
    col.prop(cset, "iterations")
    col.prop(cset, "fit_frames")
    col.prop(cset, "warmup")
    col.prop(cset, "tolerance")
    col.prop(cset, "feet")
    col.prop(cset, "air_drag")
    col.separator()
    if skin_ready(cset):
        col.label(text=f"{len(cset.armature.data.bones)} bones, skin v{cset.skin_version}", translate=False)
    col.operator("ssdr.rebuild_skin", icon='MOD_ARMATURE')


class SSDR_PT_view3d_library(bpy.types.Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "SSDR"
    bl_label = "SSDR Cloth"

    def draw(self, context):
        draw_library(self.layout, context)


class SSDR_PT_view3d_settings(bpy.types.Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "SSDR"
    bl_label = "Cloth Set"
    bl_parent_id = "SSDR_PT_view3d_library"
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        return active_set(context) is not None

    def draw(self, context):
        draw_settings(self.layout, context)


def draw_header_toggle(self, context):
    if any(skin_ready(s) for s in context.scene.ssdr.sets):
        draw_view_toggle(self.layout, context)


panels = (SSDR_UL_clips, SSDR_PT_view3d_library, SSDR_PT_view3d_settings)


def register_handlers():
    if _sync_handler not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(_sync_handler)
        bpy.app.handlers.frame_change_pre.append(_sync_handler)
        bpy.app.handlers.load_post.append(_reset_signatures)


def unregister_handlers():
    for handlers, fn in ((bpy.app.handlers.depsgraph_update_post, _sync_handler),
                         (bpy.app.handlers.frame_change_pre, _sync_handler),
                         (bpy.app.handlers.load_post, _reset_signatures)):
        if fn in handlers:
            handlers.remove(fn)
