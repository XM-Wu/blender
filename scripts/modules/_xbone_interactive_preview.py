# SPDX-License-Identifier: GPL-2.0-or-later
"""Manage a live pose preview inside the editing Blender instance."""
import time
import traceback
import math
from collections import deque

import bpy
from bpy.app.handlers import persistent
from _xblender_live import redraw_preview_controls

_session = None
_keymap = None
error = ""
REALTIME_HZ = 120
# Modal operators that pose bones or objects. Their result reaches the editor rig on release.
_GESTURES = {"TRANSFORM", "POSE"}


def _gesture_running():
    wm = bpy.context.window_manager
    for window in wm.windows if wm else ():
        for op in window.modal_operators:
            if op.bl_idname.split("_OT_")[0] in _GESTURES:
                return True
    return False


def _pose_written():
    # One undo step per finished gesture. The transform's own step only touched the copy.
    try:
        bpy.ops.ed.undo_push(message="Preview Pose")
    except RuntimeError:
        pass


class Session:
    def __init__(self, context, owner):
        from _xblender_live_window import LiveMeshWindow
        from _xbone_interactive_solver import InteractiveDynamics
        from _xbone_preview_skin import RealtimePoseReader, UnsupportedSkin
        import xbone_dynamics as xb

        self.owner, self.scene, self.layer = owner, context.scene, context.view_layer
        self.key = (self.scene.session_uid, owner.session_uid)
        self.is_rig = owner.type == 'ARMATURE'
        self.start, self.end = xb.frame_range(self.scene)
        self.playing = not self.is_rig
        self.frame = self.scene.frame_current
        self.time_in_clip = 0.
        self.last_time = time.monotonic()
        self.last_header_update = self.last_time
        self.sample_index = self.last_drawn = 0
        self.draw_times = deque(maxlen=90)
        self.draw_handler = None
        self.view = self.solver = self.reader = self.wake_timer = None
        self.fallback = ""
        simulate = False
        if self.is_rig:
            cfg = owner.xbone_dynamics
            preview_over_bake = xb._session and xb._session.rig == owner
            has_bake = cfg.baked_target and any(xb.timeline.constraints(owner, cfg.baked_target))
            simulate = cfg.enabled and (not has_bake or preview_over_bake) and any(
                xb.chain_enabled(c) for c in cfg.chains)
        try:
            if self.is_rig and context.window_manager.xbone_preview_quality == 'REALTIME':
                try:
                    self.view = LiveMeshWindow.open(context, owner)
                except UnsupportedSkin as exc:
                    self.fallback = str(exc)
                if self.view:
                    skin = self.view.skin
                    originals = [self.scene.objects[name] for name in skin.object_names]
                    self.solver = InteractiveDynamics(owner, self.scene, self.layer,
                                                      simulate=bool(simulate), transform_objects=originals)
                    self.reader = RealtimePoseReader(self.solver.rig, self.scene,
                                                     skin.bone_names, skin.object_names)
                    self.reader.objects = [self.solver.object_for(o) for o in originals]
                    self.solver.prepare_pose_reader(self.reader)
                    self.view.set_playback_controls(self.solver.object_for, self.solver.scene)
                    if not self.playing:
                        self._pose_copy()
            if self.view is None:
                from _xblender_exact_preview import ExactView
                self.view = ExactView(context, owner, self.start, self.end, simulate)
            self.tick(elapsed=0.)
            self.last_time = time.monotonic()
            self.next_update = self.last_time + self.refresh_period
            if not bpy.app.background:
                self.wake_timer = context.window_manager.event_timer_add(self.refresh_period, window=self.view.window)
                self.draw_handler = bpy.types.SpaceView3D.draw_handler_add(self.drawn, (), 'WINDOW', 'POST_PIXEL')
        except Exception:
            self.close()
            raise

    def _pose_copy(self):
        self.view.pose_copies(self.solver.rig)
        if self.view.copy_rig is not None:
            self.solver.begin_copy_posing(gesture=_gesture_running, on_write=_pose_written)

    @property
    def period(self):
        return self.scene.render.fps_base / max(1, self.scene.render.fps)

    @property
    def refresh_period(self):
        # The interactive display has its own clock. Scene FPS still defines how
        # many seconds the authored action lasts and how the full cloth cache is sampled.
        return 1. / REALTIME_HZ if self.solver else self.period

    def set_playing(self, playing):
        if self.playing == playing:
            return
        self.playing = playing
        self.time_in_clip = 0.
        self.last_time = time.monotonic()
        self.next_update = self.last_time + self.refresh_period
        self.draw_times.clear()
        if self.is_rig:
            if playing and self.solver:
                self.solver.end_copy_posing()
            self.view.set_posing(not playing)
            if not playing and self.solver and self.view.copy_rig is not None:
                self._pose_copy()
        self.tick(elapsed=0.)
        redraw_preview_controls()

    def tick(self, elapsed=None):
        now = time.monotonic()
        clock_delta = max(0., now - self.last_time if elapsed is None else elapsed)
        dt = min(.1, clock_delta)
        self.last_time = now
        frame = self.scene.frame_current
        if self.playing:
            self.time_in_clip = (self.time_in_clip + clock_delta) % ((self.end - self.start + 1) * self.period)
            position = self.time_in_clip / self.period
            if abs(position - round(position)) < 1e-8:
                position = round(position) % (self.end - self.start + 1)
            frame = self.start + (position if self.solver else int(position))
            if not self.solver and not self.view.cache.ready:
                # Sample every uncached frame in order, even if a full render stack
                # takes longer than one frame interval to evaluate.
                last = self.view.last
                frame = self.start if last is None or last >= self.end else last + 1
                self.time_in_clip = (frame - self.start) * self.period
        elif not self.is_rig:
            return self.frame
        if self.solver:
            if not self.playing and self.solver.direct and self.solver.copy_posing is None:
                # The preview timer can run before the editor refreshes a tagged pose.
                # Resolve pending source edits before the FK reader takes its snapshot.
                with bpy.context.temp_override(scene=self.scene, view_layer=self.layer):
                    bpy.context.evaluated_depsgraph_get()
            self.solver.sample(frame, elapsed=dt, live_pose=not self.playing)
            changed = self.view.present(self.solver.read_pose(self.reader), frame)
            self.frame = frame
        else:
            self.frame = self.view.sample(frame, dt)
            changed = True
        if changed:
            self.sample_index += 1
        if self.view.space and now - self.last_header_update >= .25:
            self.last_header_update = now
            for area in self.view.window.screen.areas:
                if area.type == 'VIEW_3D':
                    for region in area.regions:
                        if region.type == 'HEADER':
                            region.tag_redraw()
        return self.frame

    def drawn(self):
        if bpy.context.window == self.view.window and self.last_drawn != self.sample_index:
            now = time.monotonic()
            if self.draw_times and now - self.draw_times[-1] > .5:
                self.draw_times.clear()
            self.draw_times.append(now)
            self.last_drawn = self.sample_index

    def close(self, *, flush=True):
        """Close the window; flush hands the copy's pending pose edits to the editor rig."""
        if self.draw_handler is not None:
            bpy.types.SpaceView3D.draw_handler_remove(self.draw_handler, 'WINDOW')
            self.draw_handler = None
        if self.wake_timer:
            bpy.context.window_manager.event_timer_remove(self.wake_timer)
            self.wake_timer = None
        try:
            if self.view:
                self.view.close()
        finally:
            if self.solver:
                self.solver.close(flush=flush)
            self.view = self.solver = self.reader = None


def open_for(context, owner):
    return bool(_session and (_session.view.window == context.window or
                              _session.key == (context.scene.session_uid, owner.session_uid)))


def overlay_solver(window, rig):
    """The preview already has the chain topology and its simulated debug lines."""
    s = _session
    if s and s.view and s.view.window == window:
        live = s.solver.preview if s.solver else getattr(s.view, "dynamics", None)
        if live and rig in (s.owner, live.rig):
            return live
    return None


def _update():
    global _session, error
    s = _session
    if not s:
        return None
    try:
        if s.view.alive() and s.scene.objects.get(s.owner.name) == s.owner:
            now = time.monotonic()
            # BLI timers run on the main event loop. Use the absolute presentation
            # deadline and the window's wake timer; subtracting work time from a
            # relative interval double-counts work in BLI_timer_execute().
            if now + .0001 < s.next_update:
                return max(0., s.next_update - now - .0001)
            interval = s.refresh_period
            missed = max(0, math.floor((now - s.next_update) / interval))
            s.next_update += (missed + 1) * interval
            s.tick()
            return max(0., s.next_update - now - .0001)
    except (RuntimeError, ValueError, ReferenceError, KeyError) as exc:
        error = str(exc)
        traceback.print_exc()
    _session = None
    s.close()
    redraw_preview_controls()
    return None


@persistent
def shutdown(*_, flush=True):
    global _session
    s, _session = _session, None
    if bpy.app.timers.is_registered(_update):
        bpy.app.timers.unregister(_update)
    if s:
        s.close(flush=flush)
        redraw_preview_controls()


@persistent
def discard(*_):
    """Undo, redo and loading replace the editor data; unsent copy edits are dropped."""
    shutdown(flush=False)


def toggle(context, owner):
    global _session, error
    closing = open_for(context, owner)
    shutdown()
    error = ""
    if not closing:
        _session = Session(context, owner)
        if not bpy.app.background:
            bpy.app.timers.register(_update, first_interval=_session.refresh_period)
    redraw_preview_controls()


def draw_controls(layout, context, operator, open_text):
    layout.operator(operator, text="Close Mesh Preview" if open_for(context, context.object) else open_text,
                    icon='WINDOW')
    if error:
        layout.label(text=error, icon='ERROR', translate=False)


def _in_view(context):
    return bool(_session and _session.view.window == context.window and
                context.area and context.area.type == 'VIEW_3D')


class XBONE_OT_window_play(bpy.types.Operator):
    bl_idname = "screen.xbone_live_preview_play"
    bl_label = "Play Preview Animation"

    @classmethod
    def poll(cls, context):
        return _in_view(context)

    def execute(self, context):
        _session.set_playing(not _session.playing)
        return {'FINISHED'}


class XBONE_OT_window_display(bpy.types.Operator):
    bl_idname = "screen.xbone_live_preview_display"
    bl_label = "Preview Display"
    mode: bpy.props.EnumProperty(items=[('SOLID', "Solid", ""), ('TEXTURE', "Texture", ""),
                                       ('WIRE', "Show Wireframe", "")])

    @classmethod
    def poll(cls, context):
        return _in_view(context)

    def execute(self, context):
        from _xblender_mesh_preview_window import set_display, set_wire_overlay
        space = context.space_data
        if self.mode == 'WIRE':
            set_wire_overlay(space, not (space.overlay.show_overlays and space.overlay.show_wireframes))
        else:
            set_display(space, self.mode)
        context.area.tag_redraw()
        return {'FINISHED'}


def _header(self, context):
    if not _in_view(context):
        return
    s = _session
    row = self.layout.row(align=True)
    row.operator("screen.xbone_live_preview_play", text="Return to Posing" if s.is_rig and s.playing else
                 ("Pause" if s.playing else "Play Preview Animation"), icon='PAUSE' if s.playing else 'PLAY')
    if s.is_rig and not s.playing:
        row.label(text="Live Posing", icon='POSE_HLT')
        rig = s.view.copy_rig if getattr(s.view, "copy_rig", None) else s.owner
        if context.object == rig and rig.mode == 'OBJECT':
            row.operator("object.posemode_toggle", text="Enter Pose Mode", icon='ARMATURE_DATA')
    row.label(text=f"{s.frame:.2f}".rstrip('0').rstrip('.'), translate=False)
    if len(s.draw_times) > 1 and time.monotonic() - s.draw_times[-1] < .5:
        fps = (len(s.draw_times) - 1) / max(.001, s.draw_times[-1] - s.draw_times[0])
        row.label(text=f"{fps:.1f} FPS", translate=False)
    space = context.space_data
    row = self.layout.row(align=True)
    for mode, label in (('SOLID', "Solid"), ('TEXTURE', "Texture"), ('WIRE', "Show Wireframe")):
        active = ((space.overlay.show_overlays and space.overlay.show_wireframes) if mode == 'WIRE'
                  else (space.shading.color_type == 'TEXTURE') == (mode == 'TEXTURE'))
        row.operator("screen.xbone_live_preview_display", text=label, text_ctxt="Mesh Preview",
                     depress=active).mode = mode
    if s.fallback:
        self.layout.label(text=s.fallback, translate=False, icon='INFO')


def register():
    global _keymap
    bpy.utils.register_class(XBONE_OT_window_play)
    bpy.utils.register_class(XBONE_OT_window_display)
    bpy.types.VIEW3D_HT_header.prepend(_header)
    kc = bpy.context.window_manager.keyconfigs.addon
    if kc:
        km = kc.keymaps.new(name="3D View", space_type='VIEW_3D')
        _keymap = km, km.keymap_items.new(XBONE_OT_window_play.bl_idname, 'SPACE', 'PRESS', head=True)
    for handlers in (bpy.app.handlers.save_pre, bpy.app.handlers.exit_pre):
        handlers.append(shutdown)
    for handlers in (bpy.app.handlers.load_pre, bpy.app.handlers.undo_pre, bpy.app.handlers.redo_pre):
        handlers.append(discard)


def unregister():
    global _keymap
    shutdown()
    for handlers in (bpy.app.handlers.save_pre, bpy.app.handlers.exit_pre):
        handlers.remove(shutdown)
    for handlers in (bpy.app.handlers.load_pre, bpy.app.handlers.undo_pre, bpy.app.handlers.redo_pre):
        handlers.remove(discard)
    if _keymap:
        _keymap[0].keymap_items.remove(_keymap[1])
        _keymap = None
    bpy.types.VIEW3D_HT_header.remove(_header)
    bpy.utils.unregister_class(XBONE_OT_window_display)
    bpy.utils.unregister_class(XBONE_OT_window_play)
