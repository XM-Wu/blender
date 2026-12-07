# SPDX-License-Identifier: GPL-2.0-or-later
"""An independently navigable 3D viewport in the current Blender window manager."""
import bpy
from mathutils import Vector

from _xblender_mesh_preview_cache import character_targets
from _xblender_mesh_preview_window import prepare_viewport, set_display
from _xbone_preview_skin import RealtimeSkin


class _BackgroundView:
    """Evaluate the same display scene without an OS window in background mode."""
    screen = None

    def __init__(self, context):
        self.scene = context.scene
        self.view_layer = context.view_layer
        self.closed = False

    @property
    def scene(self):
        return self._scene

    @scene.setter
    def scene(self, value):
        self._scene = value
        self.view_layer = value.view_layers[0]

    def as_pointer(self):
        return id(self)


def open_preview_window(context):
    if bpy.app.background:
        return _BackgroundView(context)
    before = {w.as_pointer() for w in context.window_manager.windows}
    if bpy.ops.wm.xbone_preview_window_open() != {'FINISHED'}:
        raise RuntimeError("Could not open the dynamics preview window")
    return next(w for w in context.window_manager.windows if w.as_pointer() not in before)


def window_alive(window):
    if isinstance(window, _BackgroundView):
        return not window.closed
    try:
        ptr = window.as_pointer()
        return any(w.as_pointer() == ptr for w in bpy.context.window_manager.windows)
    except ReferenceError:
        return False


def close_preview_window(context, window):
    if not window_alive(window):
        return
    if isinstance(window, _BackgroundView):
        window.closed = True
        return
    with context.temp_override(window=window):
        bpy.ops.wm.window_close()


def _rig_controls(rig, layer):
    """Include real scene control objects referenced by constraints and transform drivers."""
    controls = {rig}
    def add(obj):
        if isinstance(obj, bpy.types.Object) and layer.objects.get(obj.name) == obj:
            controls.add(obj)
    for owner in (rig, *rig.pose.bones):
        for con in owner.constraints:
            add(getattr(con, "target", None))
            add(getattr(con, "pole_target", None))
            for target in getattr(con, "targets", ()):
                add(target.target)
    if rig.animation_data:
        for driver in rig.animation_data.drivers:
            for var in driver.driver.variables:
                for target in var.targets:
                    add(target.id)
    parent = rig.parent
    while parent:
        add(parent)
        parent = parent.parent
    return controls


def _area(window):
    return next((a for a in window.screen.areas if a.type == 'VIEW_3D'), None) if window.screen else None


def prepare_live_view(window, source_window, rig):
    area = _area(window)
    if not area:
        return None
    space = area.spaces.active
    source_area = max((a for a in source_window.screen.areas if a.type == 'VIEW_3D'),
                      key=lambda a: a.width * a.height, default=None)
    source = source_area.spaces.active if source_area else None
    display = 'TEXTURE' if source and source.shading.color_type == 'TEXTURE' else 'SOLID'
    wire = bool(source and (source.shading.type == 'WIREFRAME' or
                            (source.overlay.show_overlays and source.overlay.show_wireframes)))
    prepare_viewport(space, wire)
    set_display(space, display)
    space.show_gizmo = space.show_gizmo_navigate = True
    space.show_gizmo_context = space.show_gizmo_tool = True
    space.show_object_viewport_armature = space.show_object_viewport_empty = True
    space.overlay.show_bones = space.overlay.show_extras = space.overlay.show_xray_bone = True
    space.overlay.show_outline_selected = True
    space.region_3d.lock_rotation = False
    rv = space.region_3d
    if source:
        source_rv = source.region_3d
        rv.view_location = source_rv.view_location
        rv.view_rotation = source_rv.view_rotation
        rv.view_distance = source_rv.view_distance
        rv.view_perspective = 'ORTHO' if source_rv.view_perspective == 'ORTHO' else 'PERSP'
        space.lens = source.lens
        space.clip_start, space.clip_end = source.clip_start, source.clip_end
    elif rig:
        bounds = [rig.matrix_world @ Vector(point) for point in rig.bound_box]
        rv.view_location = sum(bounds, Vector((0, 0, 0))) / len(bounds)
        rv.view_distance = max(.1, max((v - rv.view_location).length for v in bounds) * 3.5)
    return space


class EditableControls:
    def __init__(self, display_scene, display_layer, source_scene, source_layer, rig):
        self.rig, self.scene, self.layer = rig, display_scene, display_layer
        self.source = source_scene
        self.posing = False
        self.playback = None
        self.playback_scene = display_scene
        self.collection = bpy.data.collections.new("XBone Preview Controls")
        self.collection.is_runtime_data = True
        try:
            for obj in _rig_controls(rig, source_layer):
                self.collection.objects.link(obj)
        except Exception:
            self.close()
            raise

    def set_posing(self, enabled):
        if enabled == self.posing:
            return
        if enabled:
            if self.playback and self.playback.name in self.playback_scene.collection.children:
                self.playback_scene.collection.children.unlink(self.playback)
            self.scene.collection.children.link(self.collection)
            self.layer.update()
            self.layer.objects.active = self.rig
            self.rig.select_set(True, view_layer=self.layer)
        else:
            self.scene.collection.children.unlink(self.collection)
            if self.playback:
                self.playback_scene.collection.children.link(self.playback)
            self.layer.update()
        self.posing = enabled

    def set_playback_controls(self, object_for, scene=None):
        if self.playback:
            bpy.data.collections.remove(self.playback)
        self.playback = bpy.data.collections.new("XBone Playback Controls")
        self.playback.is_runtime_data = True
        self.playback_scene = scene or self.scene
        for source in self.collection.objects:
            copy = object_for(source)
            if copy is not None and copy != source:
                copy.hide_select = True
                self.playback.objects.link(copy)
        if not self.posing:
            self.playback_scene.collection.children.link(self.playback)

    def sync_time(self, frame=None):
        if self.posing:
            frame, subframe = self.source.frame_current, self.source.frame_subframe
        elif frame is not None and self.playback:
            subframe = 0.
        else:
            return
        if (self.scene.frame_current, self.scene.frame_subframe) != (frame, subframe):
            self.scene.frame_set(frame, subframe=subframe)

    def close(self):
        if self.collection:
            bpy.data.collections.remove(self.collection)
            self.collection = None
        if self.playback:
            bpy.data.collections.remove(self.playback)
            self.playback = None


class LiveMeshWindow:
    @classmethod
    def open(cls, context, rig):
        view = cls()
        view.rig, view.source = rig, context.scene
        view.owner_window = context.window
        view.window = open_preview_window(context)
        view.space = None
        view.skin = view.controls = None
        view.surfaces = None
        view.copy_rig = None
        view.hidden = []
        try:
            targets = character_targets(view.source, context.view_layer, rig)
            view.skin = RealtimeSkin(view.window, view.source, context.view_layer, rig, targets)
            view.space = prepare_live_view(view.window, view.owner_window, rig)
            # The display scene has its own layer bases (object selection/visibility);
            # the bones and their controller properties belong to the editor's rig.
            view.controls = EditableControls(view.skin.playback_scene, view.window.view_layer,
                                             view.source, context.view_layer, rig)
            for obj in view.skin.objects.values():
                obj.hide_select = True
            view.skin._root.hide_select = True
            view.set_posing(True)
        except Exception:
            view.close()
            raise
        return view

    def alive(self):
        return self.window is not None and window_alive(self.window)

    def pose_copies(self, rig_copy):
        """Pose the solver's copies in the solver graph the playback already displays."""
        if self.copy_rig is not None or not self.surfaces:
            return
        posing = self.controls.posing
        if posing:
            self._show_playback()
        self.copy_rig = rig_copy
        if posing:
            self._activate_copies(True)

    def _show_playback(self):
        self.controls.set_posing(False)
        scene = self.controls.playback_scene
        scene.collection.children.link(self.surfaces)
        self.window.scene = scene
        layer = self.window.view_layer
        visible = set(self.surfaces.objects) | set(self.controls.playback.objects)
        for ob in list(layer.objects):
            if ob not in visible and not ob.hide_get(view_layer=layer):
                self.hidden.append(ob)
                ob.hide_set(True, view_layer=layer)

    def _activate_copies(self, enabled):
        layer = self.window.view_layer
        for obj in self.controls.playback.objects:
            obj.hide_select = not enabled
        self.controls.posing = enabled
        if not enabled:
            return
        rig = self.copy_rig
        layer.objects.active = rig
        rig.select_set(True, view_layer=layer)
        if rig.mode != 'POSE':
            override = dict(scene=self.window.scene, view_layer=layer, active_object=rig, object=rig)
            if not bpy.app.background:
                override["window"] = self.window
            with bpy.context.temp_override(**override):
                bpy.ops.object.mode_set(mode='POSE')

    def set_posing(self, enabled):
        if self.copy_rig is not None:
            if self.controls.posing != enabled:
                self._activate_copies(enabled)
            return
        if self.controls.posing == enabled:
            return
        if enabled and self.surfaces:
            # Return the meshes to their editor-frame graph before unlinking
            # their animation presentation. All changes here are private bases.
            for ob in self.hidden:
                ob.hide_set(False, view_layer=self.window.view_layer)
            self.hidden.clear()
            self.window.scene = self.skin.playback_scene
            self.controls.playback_scene.collection.children.unlink(self.surfaces)
        if not enabled and self.surfaces:
            self._show_playback()
        else:
            self.controls.set_posing(enabled)

    def set_playback_controls(self, object_for, scene=None):
        self.controls.set_playback_controls(object_for, scene)
        if scene is not None:
            # Draw the already-evaluated animation armature in its own graph;
            # evaluating the same rig again in another scene duplicates the pose solve.
            surfaces = self.surfaces = bpy.data.collections.new("XBone Playback Meshes")
            surfaces.is_runtime_data = True
            for obj in [self.skin._root, *self.skin.objects.values()]:
                surfaces.objects.link(obj)

    def present(self, pose, frame):
        if self.controls.posing or not self.surfaces:
            self.controls.sync_time(frame)
        changed = self.skin.present_pose_arrays(pose, frame)
        area = _area(self.window)
        if area:
            for region in area.regions:
                if region.type == 'WINDOW':
                    region.tag_redraw()
        return changed

    def close(self):
        try:
            if self.window is not None:
                close_preview_window(bpy.context, self.window)
        finally:
            self.window = self.space = None
            if self.surfaces:
                bpy.data.collections.remove(self.surfaces)
                self.surfaces = None
            if self.controls:
                self.controls.close()
                self.controls = None
            if self.skin:
                self.skin.window = None
                self.skin.close()
                self.skin = None
