# SPDX-License-Identifier: GPL-2.0-or-later
"""Open testbone.blend with --python this_file. Add -b for solve + evaluated-skin throughput.

Uses the loaded character and view, changes only this process, and never saves the file.
"""

import math
import os
import statistics
import sys
import time
import traceback

import bpy
import xbone_dynamics as dynamics


def prepare():
    rig = next(o for o in bpy.context.scene.objects if dynamics.is_xbone(o) and o.xbone_dynamics.enabled)
    cfg = rig.xbone_dynamics
    assert len(cfg.chains) == 28, "Expected the testbone skirt rig"
    cfg.use_scene_collision = False
    for ob in bpy.context.scene.objects:
        for mod in ob.modifiers:
            if mod.type == 'COLLISION':
                mod.show_viewport = False
    cfg.colliders.clear()
    for side in ('L', 'R'):
        for first, last in (('足', 'ひざ'), ('ひざ', '足首')):
            col = cfg.colliders.add()
            col.shape = 'CAPSULE'
            col.bone, col.end = f"{first}.{side}", f"{last}.{side}"
            col.radius = col.height * .2
    cfg.show_bone_colliders = cfg.show_colliders = True
    bpy.context.view_layer.objects.active = rig
    bpy.context.view_layer.update()
    return rig


def throughput():
    rig = prepare()
    p = dynamics.Preview(rig, bpy.context.scene, bpy.context.view_layer)
    p.install()
    base = rig.location.x
    try:
        p.tick(0)
        for moving in (False, True):
            costs = []
            for i in range(340):
                start = time.perf_counter()
                if moving:
                    rig.location.x = base + .06 * math.sin(i * p.clock.step * math.tau * .65)
                p.tick(1, p.clock.step, defer_output=True)
                bpy.context.view_layer.update()  # Include final deformation, just as a drawn frame must.
                if i >= 40:
                    costs.append(time.perf_counter() - start)
            print(f"Evaluated pose + skin ({'moving' if moving else 'stationary'} rig): "
                  f"{len(costs) / sum(costs):.2f}/s, median {1000 * statistics.median(costs):.2f} ms", flush=True)
    finally:
        p.close()


def contact_motion(measure_group=None):
    """Replay a 30 Hz lateral drag using the capsule and tuning settings saved in the file."""
    import numpy as np
    from _xbone_collision import capsule
    rig = next(o for o in bpy.context.scene.objects if dynamics.is_xbone(o) and o.xbone_dynamics.enabled)
    cfg = rig.xbone_dynamics
    assert cfg.colliders, "Expected attached colliders in the loaded fixture"
    layer = bpy.context.view_layer
    base = rig.location.copy()
    p = dynamics.Preview(rig, bpy.context.scene, layer)
    spacing = []
    if measure_group:
        from _xbone_lateral import LateralLinks
        members = [i for i, c in enumerate(cfg.chains) if c.group_id == measure_group.name]
        ring = LateralLinks(members, p.chains, rig.data.bones, 'LOOP')
        target = np.linalg.norm(ring.rest @ np.asarray(rig.matrix_world.to_3x3()).T, axis=1)
    p.install()
    roots, directions, tips = [], [], []
    penetration = 0.
    try:
        p.tick(0)
        dt = p.clock.step
        steps = round(1 / (30 * dt))
        radii = [st.segment_values(c, rig) for st, c in zip(p.chains, cfg.chains)]
        for i in range(210):
            t = (i - 60) / 30
            rig.location.x = base.x + (.12 * math.sin(t * math.tau) if 0 <= t < 3 else 0.)
            layer.update()
            p.tick(steps, dt)
            if not .2 <= t < 3:
                continue
            root, links, tip, points = [], [], [], []
            ev = rig.evaluated_get(layer.depsgraph)
            colliders = [capsule(ev, c) for c in cfg.colliders]
            for chain, values in zip(p.chains, radii):
                x = [ev.matrix_world @ ev.pose.bones[n].head for n in chain.names]
                if measure_group:
                    points.append(x)
                root.append(tuple((x[1] - x[0]).normalized()))
                tip.append(x[-1].x - x[0].x)
                for j, parent in enumerate(chain.parents[1:], 1):
                    links.append(tuple((x[j] - x[parent]).normalized()))
                    for a, b, r in colliders:
                        _, point, center = dynamics.closest_pair(x[parent], x[j], a, b)
                        penetration = max(penetration, r + values[j][4] - (point - center).length)
            if measure_group:
                ends = np.asarray(ring.lines([points[i] for i in members]))
                spacing.extend(np.abs(np.linalg.norm(ends[:, 1] - ends[:, 0], axis=1) - target))
            roots.append(root)
            directions.append(links)
            tips.append(tip)
    finally:
        p.close()
        rig.location = base
        layer.update()
    def angles(samples):
        chord = np.linalg.norm(np.diff(samples, axis=0), axis=2)
        return np.degrees(2 * np.arcsin(np.clip(chord * .5, 0, 1)))
    root_angles = angles(roots)
    print(f"{len(cfg.chains)} chains, {len(cfg.colliders)} colliders: "
          f"root P99/max {np.percentile(root_angles, 99):.3f}/{root_angles.max():.3f} degrees, "
          f"all-link P99 {np.percentile(angles(directions), 99):.3f} degrees, "
          f"max penetration {penetration:.7f} BU, tip X range {np.ptp(tips, axis=0).max():.4f} BU",
          flush=True)
    if measure_group:
        print(f"{measure_group.lateral_mode}, {len(ring.edges)} measured horizontal links: "
              f"mean/P95 spacing error {np.mean(spacing):.6f}/{np.percentile(spacing, 95):.6f} BU", flush=True)


def viewport():
    import gpu
    rig = prepare()
    area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    frames, ticks = [], []
    base = rig.location.x
    original = dynamics.Preview.tick
    start = time.perf_counter()

    def measured(self, *args, **kwargs):
        now = time.perf_counter()
        rig.location.x = base + .06 * math.sin((now - start) * math.tau * .65)
        original(self, *args, **kwargs)
        ticks.append(time.perf_counter())

    def drawn():
        if bpy.context.region == region:
            ev = rig.evaluated_get(bpy.context.view_layer.depsgraph)
            tip = ev.matrix_world @ ev.pose.bones["Dress_1_14"].head
            frames.append((time.perf_counter(), len(ticks), tuple(tip)))

    def finish():
        try:
            elapsed = time.perf_counter() - start - 2
            measured_frames = [(serial, tip) for t, serial, tip in frames if t >= start + 2]
            changed = sum(a[0] != b[0] and a[1] != b[1] for a, b in zip(measured_frames, measured_frames[1:]))
            print(f"{region.width}x{region.height} {area.spaces.active.shading.type}, "
                  f"{gpu.platform.renderer_get()}, 4 capsules, 28 chains, both collision overlays on: "
                  f"{len(measured_frames) / elapsed:.2f} draws/s, "
                  f"{changed / elapsed:.2f} distinct evaluated poses drawn/s", flush=True)
            assert changed > 0
            bpy.types.SpaceView3D.draw_handler_remove(handler, 'WINDOW')
            dynamics.Preview.tick = original
            bpy.ops.xbone.dynamics_stop()
            bpy.ops.wm.quit_blender()
        except Exception:
            traceback.print_exc()
            os._exit(1)

    handler = bpy.types.SpaceView3D.draw_handler_add(drawn, (), 'WINDOW', 'POST_PIXEL')
    dynamics.Preview.tick = measured
    assert bpy.ops.xbone.dynamics_start() == {'FINISHED'}
    bpy.app.timers.register(finish, first_interval=10.)


if __name__ == "__main__":
    if "--lateral-test" in sys.argv:
        group = next(o.xbone_dynamics.groups[0] for o in bpy.context.scene.objects
                     if dynamics.is_xbone(o) and o.xbone_dynamics.enabled and o.xbone_dynamics.groups)
        for mode in ('NONE', 'LOOP'):
            group.lateral_mode = mode
            contact_motion(group)
    elif "--contact-motion" in sys.argv:
        contact_motion()
    elif bpy.app.background:
        throughput()
    else:
        def start():
            try:
                viewport()
            except Exception:
                traceback.print_exc()
                os._exit(1)
        bpy.app.timers.register(start, first_interval=1.5)
