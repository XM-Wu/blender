# SPDX-License-Identifier: GPL-2.0-or-later
"""Simulate one body action in a disposable background Blender and store the cloth
surface in the space of a bone of the character rig.

Run as: blender -b --factory-startup <input.blend> -P this_file -- <request.json>
The author's file, caches, playhead and actions are never touched: the input is a copy.
"""
import hashlib
import json
from pathlib import Path
import sys
import traceback

import bpy
import numpy as np


def _indices(collection, prop, width):
    values = np.empty(len(collection) * width, dtype=np.int32)
    collection.foreach_get(prop, values)
    return values


def topology_key(mesh):
    digest = hashlib.sha1()
    for values in (_indices(mesh.edges, 'vertices', 2), _indices(mesh.loops, 'vertex_index', 1),
                   _indices(mesh.polygons, 'loop_start', 1)):
        digest.update(np.int64(len(values)).tobytes())
        digest.update(values.tobytes())
    return f"{len(mesh.vertices)}:{digest.hexdigest()}"


def bone_matrix(rig, bone, graph, rest=False):
    ev = rig.evaluated_get(graph)
    local = ev.data.bones[bone].matrix_local if rest else ev.pose.bones[bone].matrix
    return np.asarray(ev.matrix_world @ local)


def sample(source, rig, bone, layer, rest=False):
    graph = layer.depsgraph
    ob = source.evaluated_get(graph)
    mesh = ob.data
    coords = np.empty((len(mesh.vertices), 3), dtype=np.float64)
    mesh.vertices.foreach_get('co', coords.ravel())
    world = np.asarray(ob.matrix_world)
    to_bone = np.linalg.inv(bone_matrix(rig, bone, graph, rest))
    points = coords @ world[:3, :3].T + world[:3, 3]
    return points @ to_bone[:3, :3].T + to_bone[:3, 3], topology_key(mesh)


def physics_inputs(source):
    inputs = [source]
    try:
        from xblender_proxy_cloth import owned_mods
    except ImportError:
        return inputs, []
    mods = list(owned_mods(source))
    inputs += [m.node_group.get('proxy') for m in mods if m.show_viewport and m.node_group]
    return inputs, mods


def prepare_caches(layer, inputs, start, end):
    for ob in layer.objects:
        for mod in ob.modifiers:
            if mod.type not in {'CLOTH', 'SOFT_BODY'} or not mod.show_viewport:
                continue
            cache = mod.point_cache
            if cache.is_baked or cache.use_external:
                if ob in inputs:
                    raise ValueError(f"Free the baked cache of {ob.name} so each action can be simulated")
                continue
            cache.use_disk_cache = False
            cache.frame_start = start
            cache.frame_end = end


def rig_slot(action, rig):
    return next((s for s in action.slots if s.identifier == 'OB' + rig.name), None) or \
        next((s for s in action.slots if s.target_id_type in {'OBJECT', 'UNSPECIFIED'}), None)


def hold_ends(action):
    """A clip without loop starts from rest and is held at its first pose during preroll."""
    action.use_cyclic = False
    for layer in action.layers:
        for strip in layer.strips:
            for bag in strip.channelbags:
                for curve in bag.fcurves:
                    curve.extrapolation = 'CONSTANT'
                    for mod in list(curve.modifiers):
                        if mod.type == 'CYCLES':
                            curve.modifiers.remove(mod)


def contact_velocity(scene, layer, rig, bones, first, last, loop):
    """Ground speed of an in-place action: the planted contact bones slide backward at the speed
    the character would travel. Returns one world velocity per action frame."""
    missing = [b for b in bones if b not in rig.pose.bones]
    if not bones or missing:
        raise ValueError("Travel from feet: the rig has no contact bone named " + ", ".join(missing or ["(none set)"]))
    switched = [m for ob in scene.objects for m in ob.modifiers
                if m.type in {'CLOTH', 'SOFT_BODY'} and m.show_viewport]
    for mod in switched:
        mod.show_viewport = False
    points = []
    for frame in range(first, last + 1):
        scene.frame_set(frame)
        ev = rig.evaluated_get(layer.depsgraph)
        points.append([tuple(ev.pose.bones[b].head) for b in bones])
    for mod in switched:
        mod.show_viewport = True
    points = np.asarray(points)
    fps = scene.render.fps / scene.render.fps_base
    count = len(points) - 1 if loop else len(points)
    cycle = points[:count]
    # A bone is planted while it stays near the lowest height it reaches in the action.
    planted = cycle[..., 2] - cycle[..., 2].min(axis=0) < .02
    half = max(1, round(.02 * fps))
    estimate = np.full((count, 2), np.nan)
    for frame in range(count):
        window = np.arange(frame - half, frame + half + 1)
        if loop:
            window %= count
        elif window[0] < 0 or window[-1] >= count:
            continue
        grounded = planted[window].all(axis=0)
        if grounded.any():
            slide = cycle[window[-1], grounded, :2] - cycle[window[0], grounded, :2]
            estimate[frame] = -slide.mean(axis=0) * fps / (2 * half)
    known = ~np.isnan(estimate[:, 0])
    local = np.zeros((count, 3))
    if known.any():
        # Flight phases and lifts take the speed of the contacts around them.
        frames = np.arange(count)
        for axis in range(2):
            if loop:
                local[:, axis] = np.interp(frames, frames[known], estimate[known, axis], period=count)
            else:
                local[:, axis] = np.interp(frames, frames[known], estimate[known, axis])
        sigma = max(1., .05 * fps)
        offsets = np.arange(-int(3 * sigma), int(3 * sigma) + 1)
        kernel = np.exp(-.5 * (offsets / sigma) ** 2)
        index = frames[:, None] + offsets[None]
        index = index % count if loop else np.clip(index, 0, count - 1)
        local[:, :2] = (local[index, :2] * kernel[None, :, None]).sum(axis=1) / kernel.sum()
    if loop:
        local = np.concatenate([local, local[:1]])
    if np.linalg.norm(local, axis=1).max() < .3:
        local[:] = 0.  # standing, turning or shuffling in place
    return local @ np.asarray(rig.matrix_world.to_3x3()).T


def install_travel(scene, velocity, first, start, end, period=None):
    """Carry the whole scene along the travel path. Samples are stored in the space of a rig bone,
    so the travel drops out of the cache and only its effect on the cloth remains."""
    fps = scene.render.fps / scene.render.fps_base
    carrier = bpy.data.objects.new("SSDR Travel", None)
    scene.collection.objects.link(carrier)
    for ob in scene.objects:
        if ob.parent is None and ob != carrier:
            world = ob.matrix_world.copy()
            ob.parent = carrier
            ob.matrix_parent_inverse.identity()
            ob.matrix_world = world
    last = len(velocity) - 1

    def at(frame):
        if period:
            return velocity[(frame - first) % period]
        return velocity[min(max(frame - first, 0), last)]

    position = np.zeros(3)
    for frame in range(start, end + 1):
        if frame > start:
            position = position + (at(frame - 1) + at(frame)) / (2 * fps)
        carrier.location = position
        carrier.keyframe_insert("location", frame=frame)
    for curve in carrier.animation_data.action.layers[0].strips[0].channelbags[0].fcurves:
        for key in curve.keyframe_points:
            key.interpolation = 'LINEAR'
    speed = np.linalg.norm(velocity, axis=1)
    return dict(travel_speed=float(speed.mean()), travel_peak=float(speed.max()))


def add_air(scene, layer, source, drag):
    """Still air for the travelling cloth. Blender's air damping is too weak for running speeds, so a
    wind field with zero strength and a high flow pushes each face against its own velocity. Scaled so
    that drag 1 equals the vertex weight for a face moving square to itself at 5 m/s."""
    cloth = next((m for m in source.modifiers if m.type == 'CLOTH' and m.show_viewport), None)
    if not cloth or drag <= 0:
        return
    mesh = source.evaluated_get(layer.depsgraph).data
    area = sum(p.area for p in mesh.polygons) * np.linalg.det(np.asarray(source.matrix_world.to_3x3())) ** (2 / 3)
    per_vertex = area / max(1, len(mesh.vertices))
    bpy.ops.object.effector_add(type='WIND')
    air = bpy.context.active_object
    air.name = "SSDR Air"
    limit = cloth.settings.effector_weights.collection
    if limit and air.name not in limit.objects:
        limit.objects.link(air)
    air.field.shape = 'PLANE'
    air.field.strength = 0.
    air.field.flow = drag * 9.81 * cloth.settings.mass / (.02 * per_vertex * 5.)
    air.field.falloff_type, air.field.falloff_power, air.field.use_max_distance = 'SPHERE', 0., False


def travel_velocity(request, scene, layer, rig, first, last):
    travel = request.get('travel')
    if not travel:
        return None
    if travel['mode'] == 'MANUAL':
        world = np.asarray(rig.matrix_world.to_3x3()) @ np.asarray(travel['velocity'])
        return np.repeat(world[None], last - first + 1, axis=0)
    return contact_velocity(scene, layer, rig, travel['bones'], first, last, request['loop'])


class Clock:
    """Optional XBone live dynamics, ticked once per frame like the loop sampler."""

    def __init__(self, scene, layer, name):
        self.live = None
        if not name:
            return
        import xbone_dynamics as xb
        from _xbone_timeline import suspend_bake
        self.live = xb.Preview(scene.objects[name], scene, layer)
        suspend_bake(self.live)
        self.live.install()
        self.live.tick(0)
        self.scene = scene

    def tick(self):
        if self.live:
            seconds = self.scene.render.fps_base / self.scene.render.fps
            steps = max(1, int(np.ceil(seconds / self.live.clock.step - 1e-9)))
            self.live.tick(steps, seconds / steps)


def run(request):
    out = Path(request['out'])
    progress = out.with_suffix('.progress')
    win = bpy.context.window
    win.scene = scene = bpy.data.scenes[request['scene']]
    win.view_layer = layer = scene.view_layers[request['layer']]
    source, rig, bone = scene.objects[request['source']], scene.objects[request['rig']], request['bone']
    for name in request.get('hide', ()):
        if name in scene.objects:
            scene.objects[name].hide_set(True, view_layer=layer)
    source.hide_set(False, view_layer=layer)
    if not source.visible_get(view_layer=layer):
        raise ValueError(f"Enable {source.name} and its collection in view layer {layer.name}")
    try:
        import xbone_dynamics as xb
        xb.clean_restored_targets()
    except ImportError:
        pass
    inputs, proxy_mods = physics_inputs(source)

    if request['mode'] == 'REST':
        rig.data.pose_position = 'REST'
        for mod in source.modifiers:
            if mod.type in {'CLOTH', 'SOFT_BODY'}:
                mod.show_viewport = False
        for mod in proxy_mods:
            mod.show_viewport = False
        layer.update()
        points, topology = sample(source, rig, bone, layer, rest=True)
        save(out, points[None], [0], topology, request, {})
        return

    action = bpy.data.actions[request['action']]
    ad = rig.animation_data_create()
    ad.use_nla = False
    ad.action = action
    ad.action_slot = rig_slot(action, rig)
    ad.action_blend_type, ad.action_influence, ad.action_extrapolation = 'REPLACE', 1., 'HOLD'
    first, last = request['first'], request['last']
    frames = list(range(first, last + 1))
    clock_name = request.get('live_rig')
    velocity = travel_velocity(request, scene, layer, rig, first, last)
    if velocity is not None:
        add_air(scene, layer, source, request['travel'].get('air', 0.))
    moved = {}

    if request['loop']:
        from _ssdr_loop import repeat_driving_animation
        period = last - first
        minimum, limit = request['warmup'], request['warmup'] + 8
        end = first + (limit + 1) * period
        prepare_caches(layer, inputs, first, end)
        repeat_driving_animation(bpy.context, first, period)
        if velocity is not None:
            moved = install_travel(scene, velocity, first, first, end, period)
        scene.frame_start, scene.frame_end = first, end
        scene.frame_set(first)
        clock = Clock(scene, layer, clock_name)
        previous = topology = None
        drift = seam = float('inf')
        for lap in range(limit + 1):
            rows = []
            for phase in range(period + 1):
                frame = first + lap * period + phase
                if lap and phase == 0:
                    rows.append(previous[-1])
                    continue
                scene.frame_set(frame)
                if frame > first:
                    clock.tick()
                points, key = sample(source, rig, bone, layer)
                if topology not in (None, key):
                    raise ValueError(f"The cloth topology changed at frame {frame}")
                topology = key
                rows.append(points)
            current = np.asarray(rows)
            if not np.isfinite(current).all():
                raise ValueError("Non-finite cloth positions during the loop warm-up")
            if previous is not None and lap >= minimum:
                drift = float(np.sqrt(np.mean(np.sum((previous - current) ** 2, axis=2), axis=1)).max())
                seam = float(np.sqrt(np.mean(np.sum((current[0] - current[-1]) ** 2, axis=1))))
                if max(drift, seam) <= request['tolerance'] or lap == limit:
                    save(out, close_loop(current), frames, topology, request,
                         dict(warmup=lap, drift=drift, seam=seam, settled=max(drift, seam) <= request['tolerance'],
                              **moved))
                    return
            previous = current
            progress.write_text(str((lap + 1) / (limit + 1)))

    hold_ends(action)
    start = first - request['preroll']
    prepare_caches(layer, inputs, start, last)
    if velocity is not None:
        moved = install_travel(scene, velocity, first, start, last)
    scene.frame_start, scene.frame_end = start, last
    scene.frame_set(start)
    clock = Clock(scene, layer, clock_name)
    rows, topology = [], None
    for frame in range(start, last + 1):
        scene.frame_set(frame)
        if frame > start:
            clock.tick()
        if frame >= first:
            points, key = sample(source, rig, bone, layer)
            if topology not in (None, key):
                raise ValueError(f"The cloth topology changed at frame {frame}")
            topology = key
            rows.append(points)
        progress.write_text(str((frame - start + 1) / (last - start + 1)))
    positions = np.asarray(rows)
    if not np.isfinite(positions).all():
        raise ValueError("Non-finite cloth positions")
    save(out, positions, frames, topology, request, moved)


def close_loop(lap):
    """Spread the remaining seam over the lap so the last sample equals the first."""
    weights = np.linspace(0., 1., len(lap))[:, None, None]
    return lap - weights * (lap[-1] - lap[0])


def save(out, positions, frames, topology, request, stats):
    temporary = out.with_name(out.stem + '.partial.npz')
    np.savez_compressed(temporary, positions=np.asarray(positions, dtype=np.float32),
                        frames=np.asarray(frames, dtype=np.int32), topology=topology,
                        fingerprint=request['fingerprint'], stats=json.dumps(stats))
    temporary.replace(out)


if __name__ == '__main__':
    request = json.loads(Path(sys.argv[-1]).read_text(encoding='utf8'))
    try:
        run(request)
    except Exception as error:
        Path(request['out']).with_suffix('.error').write_text(str(error) or type(error).__name__, encoding='utf8')
        traceback.print_exc()
        sys.exit(1)
