# SPDX-License-Identifier: GPL-2.0-or-later
"""Full modifier-stack preview in a temporary window of the current editor."""
import math

import bpy
from _xblender_live_window import (
    EditableControls, close_preview_window, open_preview_window, prepare_live_view, window_alive,
)
from _xblender_mesh_preview_cache import MeshPlaybackCache, character_targets
from _xblender_preview_scene import ExactScene


class ExactView:
    def __init__(self, context, owner, start, end, simulate):
        self.original = owner
        self.snapshot = self.cache = self.controls = self.inputs = self.dynamics = None
        self.window = self.space = None
        self.posing = False
        self.last = None
        try:
            self.snapshot = ExactScene(context.scene, context.view_layer, owner)
            copy = self.snapshot
            targets = None
            self.start = start
            if owner.type == 'ARMATURE':
                import xbone_dynamics as xb
                from _xbone_interactive_solver import PoseInputs
                targets = character_targets(copy.scene, copy.layer, copy.owner)
                if not targets:
                    raise ValueError("No renderable character mesh is bound to the dynamics armature")
                self.inputs = PoseInputs(owner, copy.owner, context.scene, copy.scene,
                                         object_map=copy.objects)
                if simulate:
                    self.dynamics = xb.Preview(copy.owner, copy.scene, copy.layer)
                    xb.timeline.suspend_bake(self.dynamics)
                    self.dynamics.install()
                    self.dynamics.state.is_runtime_data = True
            self.warmup = min((mod.point_cache.frame_start for obj in copy.scene.objects
                               for mod in obj.modifiers if mod.type == 'CLOTH' and mod.show_render
                               and not mod.point_cache.is_baked), default=start)
            self.window = open_preview_window(context)
            self.cache = MeshPlaybackCache(self.window, copy.scene, copy.layer, start, end, targets=targets)
            self.cache.open()
            self.space = prepare_live_view(self.window, context.window, owner)
            if owner.type == 'ARMATURE':
                self.controls = EditableControls(self.cache.playback_scene, self.window.view_layer,
                                                 context.scene, context.view_layer, owner)
                self.controls.set_playback_controls(copy.objects.get)
                self.set_posing(True)
        except Exception:
            self.close()
            raise

    def alive(self):
        return self.window is not None and window_alive(self.window)

    def set_posing(self, enabled):
        self.posing = enabled
        self.cache.follow_editor = enabled
        if self.controls:
            self.controls.set_posing(enabled)
        self.last = None
        # Posing changes the next playback's initial conditions.
        if self.cache.frames:
            self.cache.invalidate()

    def _evaluate(self, frame, dt):
        snap = self.snapshot
        reset = self.last is None or frame < self.last
        if reset or frame != self.last:
            snap.scene.frame_set(frame)
        if self.inputs and self.inputs.sync(frame, self.posing, graph=snap.layer.depsgraph):
            if self.cache.frames:
                self.cache.invalidate()
            snap.layer.update()
        if self.dynamics:
            preview = self.dynamics
            if reset:
                preview.collider_sample.clear()
                preview.scene_contacts.meshes.clear()
                preview.published_pose = None
                for chain in preview.chains:
                    chain.positions.clear()
            if not self.posing and self.last is not None:
                dt = max(0, frame - self.last) * snap.scene.render.fps_base / snap.scene.render.fps
            steps = 0 if reset or dt <= 0 else max(1, math.ceil(dt / preview.clock.step - 1.e-9))
            preview.tick(steps, dt / steps if steps else preview.clock.step)
        self.last = frame

    def sample(self, frame, dt):
        if self.controls and self.posing:
            self.controls.sync_time()
        if not self.inputs and self.cache.show(frame):
            return frame
        if not self.posing and self.last is None:
            frame = min(frame, self.warmup)
        elif not self.posing and self.last < frame:
            frame = self.last + 1
        self._evaluate(frame, dt)
        if not self.posing and self.cache.show(frame):
            return frame
        graph = self.snapshot.scene.preview_render_frame(self.snapshot.layer, frame)
        self.cache.present(graph, frame)
        return frame

    def close(self):
        try:
            if self.window is not None:
                close_preview_window(bpy.context, self.window)
        finally:
            self.window = self.space = None
            if self.controls:
                self.controls.close()
            if self.cache:
                self.cache.window = None
                self.cache.close()
            try:
                if self.dynamics:
                    self.dynamics.close()
                if self.inputs:
                    self.inputs.close()
            finally:
                if self.snapshot:
                    self.snapshot.close()
