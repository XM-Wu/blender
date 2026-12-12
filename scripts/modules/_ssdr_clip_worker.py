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

    if request['loop']:
        from _ssdr_loop import repeat_driving_animation
        period = last - first
        minimum, limit = request['warmup'], request['warmup'] + 8
        end = first + (limit + 1) * period
        prepare_caches(layer, inputs, first, end)
        repeat_driving_animation(bpy.context, first, period)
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
                         dict(warmup=lap, drift=drift, seam=seam, settled=max(drift, seam) <= request['tolerance']))
                    return
            previous = current
            progress.write_text(str((lap + 1) / (limit + 1)))

    hold_ends(action)
    start = first - request['preroll']
    prepare_caches(layer, inputs, start, last)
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
    save(out, positions, frames, topology, request, {})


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
