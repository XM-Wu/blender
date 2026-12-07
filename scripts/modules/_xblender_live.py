# SPDX-License-Identifier: GPL-2.0-or-later
"""Wall-clock scheduling and viewport publication shared by live physics previews."""

import time

import bpy


def indented(layout):
    row = layout.row(align=True)
    row.separator(factor=1.0)
    return row.column()


class PreviewClock:
    def __init__(self, step, max_steps):
        self.step = step
        self.max_steps = max_steps
        self.last_time = time.monotonic()
        self.remainder = 0.

    def poll(self):
        now = time.monotonic()
        elapsed = max(0., now - self.last_time)
        self.last_time = now
        self.remainder += min(elapsed, self.max_steps * self.step)
        steps = int(self.remainder / self.step)
        self.remainder -= steps * self.step
        return elapsed, steps, max(.001, self.step - self.remainder)


def publish_sample(private_id, view_layer, *, redraw=True, evaluate=True, transform_only=False, pose_only=False):
    # Only tag the private simulation input. Editor-wide transform/geometry
    # notifiers invalidate gizmo picking between mouse hover and press.
    if transform_only:
        private_id.update_tag(refresh={'OBJECT'})
    else:
        private_id.update_tag()
    if evaluate and pose_only:
        # pose_only is the simulated rig. Intermediate samples only feed bone reads:
        # the flush defers skinned geometry to the next ordinary update.
        private_id["_xbone_pose_only"] = int(pose_only)
        try:
            view_layer.update()
        finally:
            private_id["_xbone_pose_only"] = 0
    elif evaluate:
        view_layer.update()
    if redraw and not bpy.app.background:
        # Evaluation updates geometry but may leave the last viewport image on
        # screen until the next input event. Queue only the 3D drawing regions.
        for window in bpy.context.window_manager.windows:
            if window.scene == view_layer.id_data:
                for area in window.screen.areas:
                    if area.type == 'VIEW_3D':
                        for region in area.regions:
                            if region.type == 'WINDOW':
                                region.tag_redraw()


def redraw_preview_controls():
    for window in bpy.context.window_manager.windows:
        for area in window.screen.areas:
            if area.type in {'VIEW_3D', 'PROPERTIES'}:
                area.tag_redraw()
