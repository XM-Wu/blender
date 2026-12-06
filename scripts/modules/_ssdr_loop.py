# SPDX-License-Identifier: GPL-2.0-or-later
"""Sample periodic animation with continuously advancing physics in an isolated Blender process."""
import json
import re
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import traceback

import bpy
import numpy as np
from bpy_extras.anim_utils import action_ensure_channelbag_for_slot


def loop_samples(context, source, frames, warmup, tolerance):
    import ssdr_bake
    if len(frames) < 3:
        raise ValueError("A loop needs at least two distinct frames and a closing frame")
    with tempfile.TemporaryDirectory(prefix="ssdr-loop-") as directory:
        work = Path(directory)
        scene = context.scene
        # Copy only the scene and its dependencies. No save handlers, changes to
        # user actions, NLA evaluation, or writes to the original cloth caches.
        bpy.data.libraries.write(str(work / "input.blend"), {scene}, path_remap='ABSOLUTE')
        import xbone_dynamics
        live = xbone_dynamics._session
        request = dict(scene=scene.name, layer=context.view_layer.name, source=source.name,
                       first=frames[0], last=frames[-1], warmup=warmup, tolerance=tolerance,
                       live_rig=live.rig.name if live and live.scene == scene else None)
        (work / "request.json").write_text(json.dumps(request), encoding="utf8")
        with (work / "worker.log").open("w", encoding="utf8") as log:
            process = subprocess.Popen(
                [bpy.app.binary_path, "-b", "--factory-startup", "--disable-autoexec", str(work / "input.blend"),
                 "--python-exit-code", "1", "-P", __file__, "--", str(work)], stdout=log, stderr=log)
            try:
                while process.poll() is None:
                    progress = work / "progress"
                    try:
                        fraction = float(progress.read_text()) if progress.exists() else 0.
                    except (OSError, ValueError):
                        fraction = 0.
                    yield "Warming up loop", fraction
                    time.sleep(.025)
            finally:
                if process.poll() is None:
                    process.kill()
                process.wait()
        if process.returncode:
            error = work / "error"
            raise RuntimeError(error.read_text(encoding="utf8") if error.exists() else
                               "Loop sampling failed: " + (work / "worker.log").read_text(encoding="utf8", errors="replace")[-600:])
        positions = np.load(work / "positions.npy")
        topology = np.load(work / "topology.npz")
        rest, _, edges = yield from ssdr_bake.sample_steps(context, source, range(frames[0], frames[0] + 1))
        try:
            if (len(rest.vertices) != positions.shape[1] or not np.array_equal(edges.ravel(), topology['edges']) or
                    not np.array_equal(ssdr_bake._indices(rest.loops, 'vertex_index', 1), topology['loops']) or
                    not np.array_equal(ssdr_bake._indices(rest.polygons, 'loop_start', 1), topology['faces'])):
                raise ValueError("Loop topology differs from the source mesh")
            rest.vertices.foreach_set("co", positions[0].astype('f').ravel())
            rest.update()
            stats = json.loads((work / "stats.json").read_text())
            return rest, positions, edges, stats
        except Exception:
            bpy.data.meshes.remove(rest)
            raise
        finally:
            topology.close()


def action_channels(action, slot):
    if action and slot:
        for layer in action.layers:
            for strip in layer.strips:
                bag = strip.channelbag(slot)
                if bag:
                    yield from bag.fcurves


def nla_channels(strips):
    for strip in strips:
        if strip.mute:
            continue
        if strip.type == 'CLIP':
            yield from action_channels(strip.action, strip.action_slot)
        elif strip.type == 'META':
            yield from nla_channels(strip.strips)


def repeat_driving_animation(context, first, period):
    """Sample the original Action/NLA mix before physics preroll. Work on the disposable copy."""
    graph = context.evaluated_depsgraph_get()
    owners = {id_.original for id_ in graph.ids}
    owners.add(context.scene)
    owners.update(id_.node_tree for id_ in list(owners) if getattr(id_, "node_tree", None))
    bindings = {}
    for owner in owners:
        ad = getattr(owner, "animation_data", None)
        if not ad:
            continue
        curves = list(action_channels(ad.action, ad.action_slot))
        if ad.use_nla:
            for track in ad.nla_tracks:
                if not track.mute:
                    curves.extend(nla_channels(track.strips))
        # Other drivers keep responding to their dependencies, including physics.
        clock_drivers = [c for c in ad.drivers if not c.mute and c.driver.type == 'SCRIPTED'
                         and re.search(r'\bframe\b', c.driver.expression)]
        driven = {(c.data_path, c.array_index) for c in ad.drivers if not c.mute}
        channels = {(c.data_path, c.array_index) for c in curves if not c.mute} - driven
        channels.update((c.data_path, c.array_index) for c in clock_drivers)
        # Stale F-curves for renamed or removed controls contribute nothing to the input pose.
        for path, index in tuple(channels):
            try:
                prop = owner.path_resolve(path)
                if not isinstance(prop, (float, int)):
                    prop[index]
            except (ValueError, IndexError, KeyError):
                channels.discard((path, index))
        if channels:
            bindings[owner] = (sorted(channels), clock_drivers, [])

    for frame in range(first, first + period):
        context.scene.frame_set(frame)
        graph = context.evaluated_depsgraph_get()
        for owner, (channels, _, rows) in bindings.items():
            evaluated = owner.evaluated_get(graph)
            row = []
            for path, index in channels:
                value = evaluated.path_resolve(path)
                if not isinstance(value, (float, int)):
                    value = value[index]
                row.append(float(value))
            rows.append(row)

    for owner, (channels, clock_drivers, rows) in bindings.items():
        ad = owner.animation_data
        ad.use_nla = False
        for curve in clock_drivers:
            curve.mute = True
        action = bpy.data.actions.new("SSDR input " + owner.name)
        slot = action.slots.new(owner.id_type, owner.name)
        ad.action, ad.action_slot = action, slot
        ad.action_blend_type, ad.action_influence = 'REPLACE', 1.
        bag = action_ensure_channelbag_for_slot(action, slot)
        times = np.arange(first, first + period + 1)
        for (path, index), values in zip(channels, np.asarray(rows + rows[:1]).T):
            curve = bag.fcurves.new(path, index=index)
            keys = curve.keyframe_points
            if np.all(values == values[0]):
                keys.insert(first, values[0])
            else:
                keys.add(len(times))
                keys.foreach_set('co', np.column_stack((times, values)).astype('f').ravel())
                linear = bpy.types.Keyframe.bl_rna.properties['interpolation'].enum_items['LINEAR'].value
                keys.foreach_set('interpolation', np.full(len(times), linear, dtype=np.int32))
                curve.update()
                curve.modifiers.new('CYCLES')


def sample_worker(work):
    import ssdr_bake
    import xbone_dynamics as xb
    args = json.loads((work / 'request.json').read_text(encoding='utf8'))
    win = bpy.context.window
    win.scene = scene = bpy.data.scenes[args['scene']]
    win.view_layer = layer = scene.view_layers[args['layer']]
    source = scene.objects[args['source']]
    first, last = args['first'], args['last']
    period = last - first
    minimum = args['warmup']
    limit = minimum + 8
    end = first + (limit + 1) * period
    if end > 1048574:
        raise ValueError("The preroll exceeds Blender's frame range")
    xb.clean_restored_targets()
    # Baked inputs cannot accumulate new simulation history beyond their cache.
    from xblender_proxy_cloth import owned_mods
    inputs = [source] + [m.node_group.get('proxy') for m in owned_mods(source) if m.show_viewport]
    for ob in layer.objects:
        for mod in ob.modifiers:
            if mod.type != 'CLOTH' or not mod.show_viewport:
                continue
            cache = mod.point_cache
            if cache.is_baked or cache.use_external:
                if ob in inputs:
                    raise ValueError("Free the source cloth cache to warm up a live loop")
                continue
            cache.use_disk_cache = False
            cache.frame_start = first
            cache.frame_end = end
    repeat_driving_animation(bpy.context, first, period)
    scene.frame_start, scene.frame_end = first, end
    scene.frame_set(first)
    live = None
    if args['live_rig']:
        live = xb.Preview(scene.objects[args['live_rig']], scene, layer)
        xb.timeline.suspend_bake(live)
        live.install()
        live.tick(0)
    initial = None
    previous = None
    for lap in range(limit + 1):
        rows = []
        for phase in range(period + 1):
            frame = first + lap * period + phase
            if lap and phase == 0:
                rows.append(previous[-1])
                continue
            scene.frame_set(frame)
            if live and frame > first:
                seconds = scene.render.fps_base / scene.render.fps
                steps = max(1, int(np.ceil(seconds / live.clock.step - 1e-9)))
                live.tick(steps, seconds / steps)
            ob = source.evaluated_get(layer.depsgraph)
            mesh = ob.data
            topology = (ssdr_bake._indices(mesh.edges, 'vertices', 2), ssdr_bake._indices(mesh.loops, 'vertex_index', 1),
                        ssdr_bake._indices(mesh.polygons, 'loop_start', 1))
            if initial is None:
                initial = topology
                count = len(mesh.vertices)
                np.savez(work/'topology.npz', edges=initial[0], loops=initial[1], faces=initial[2])
            elif len(mesh.vertices) != count or any(not np.array_equal(a, b) for a, b in zip(initial, topology)):
                raise ValueError(f"Loop topology changed at frame {frame}")
            coords = np.empty((count, 3), dtype='f')
            mesh.vertices.foreach_get('co', coords.ravel())
            world = np.asarray(ob.matrix_world)
            rows.append(coords @ world[:3, :3].T + world[:3, 3])
        current = np.asarray(rows)
        if not np.isfinite(current).all():
            raise ValueError("Non-finite positions during loop warm-up")
        if previous is not None and lap >= minimum:
            # Worst per-phase vertex RMS over two complete laps, including the seam.
            drift = float(np.sqrt(np.mean(np.sum((previous-current)**2, axis=2), axis=1)).max())
            seam = float(np.sqrt(np.mean(np.sum((current[0]-current[-1])**2, axis=1))))
            if max(drift, seam) <= args['tolerance']:
                np.save(work/'positions.npy', current)
                (work/'stats.json').write_text(json.dumps(dict(warmup=lap, drift=drift, seam=seam)))
                return
        previous = current
        (work/'progress').write_text(str((lap + 1)/(limit + 1)))
    raise ValueError(f"Loop did not settle after {limit} warm-up laps (phase RMS {drift:.6g}, seam RMS {seam:.6g} BU)")


if __name__ == '__main__':
    work = Path(sys.argv[-1])
    try:
        sample_worker(work)
    except Exception as error:
        (work/'error').write_text(str(error), encoding='utf8')
        traceback.print_exc()
        raise
