# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run in a factory-startup Blender window. Optional: -- <directory for manual screenshots>."""

import os
from pathlib import Path
import sys
import traceback
from types import SimpleNamespace

import bpy
from bl_ui.space_graph import GRAPH_PT_animation_toolkit
from bpy_extras.anim_utils import action_get_channelbag_for_slot


class ButtonRecorder:
    """Read the panel's actual preset arguments for numeric operator checks."""

    def __init__(self, buttons):
        self.buttons = buttons

    def label(self, **kwargs):
        pass

    def separator(self):
        pass

    def row(self, **kwargs):
        return ButtonRecorder(self.buttons)

    def operator(self, name, *, text):
        props = SimpleNamespace()
        self.buttons[text] = name, self.operator_context, props
        return props


def test_toolkit():
    window = bpy.context.window_manager.windows[0]
    area = max(window.screen.areas, key=lambda area: area.width * area.height)
    area.type = 'GRAPH_EDITOR'
    area.spaces.active.show_region_ui = True
    bpy.context.preferences.view.language = 'en_US'
    obj = bpy.context.active_object
    obj.name = "Spacing Study"
    for frame, value in ((1, 0), (5, 8), (9, 4)):
        obj.location.x = value
        obj.keyframe_insert(data_path="location", index=0, frame=frame)
    adt = obj.animation_data
    curve = action_get_channelbag_for_slot(adt.action, adt.action_slot).fcurves[0]
    curve.select = True
    for i, key in enumerate(curve.keyframe_points):
        key.select_control_point = key.select_left_handle = key.select_right_handle = (i == 1)
    bpy.context.scene.frame_set(5)
    region = next(r for r in area.regions if r.type == 'WINDOW')
    sidebar = next(r for r in area.regions if r.type == 'UI')
    buttons = {}
    GRAPH_PT_animation_toolkit.draw(SimpleNamespace(layout=ButtonRecorder(buttons)), None)
    with bpy.context.temp_override(window=window, area=area, region=region):
        bpy.ops.graph.view_all()
    yield
    sidebar.active_panel_category = 'Animation'
    area.tag_redraw()
    yield
    assert sidebar.active_panel_category == 'Animation'
    for label, expected_frame, expected_value, screenshot in (
        ("25%", 5, 1, None), ("75%", 5, 3, None), ("50%", 5, 2, "tweener"),
        ("Half to Left", 5, 4, None), ("Half to Right", 5, 6, "neighbors"),
        ("Soften", 5, 5, "pull-push"), ("Exaggerate", 5, 11, None),
        ("-1 Frame", 4, 8, None), ("+1 Frame", 6, 8, "nudge"),
    ):
        key = curve.keyframe_points[1]
        key.co_ui = (5, 8)
        curve.update()
        name, call_context, props = buttons[label]
        namespace, op_name = name.split(".")
        with bpy.context.temp_override(window=window, area=area, region=region):
            result = getattr(getattr(bpy.ops, namespace), op_name)(call_context, **vars(props))
        assert result == {'FINISHED'}, (label, result)
        coords = [tuple(k.co) for k in curve.keyframe_points]
        assert coords == [(1, 0), (expected_frame, expected_value), (9, 4)], (label, coords)
        if screenshot and "--" in sys.argv:
            directory = Path(sys.argv[sys.argv.index("--") + 1])
            directory.mkdir(parents=True, exist_ok=True)
            area.tag_redraw()
            yield
            with bpy.context.temp_override(window=window, area=area, region=region):
                assert bpy.ops.screen.screenshot_area(filepath=str(directory / (screenshot + ".png"))) == {'FINISHED'}
    print("Animation Toolkit: all nine presets passed.", flush=True)


bpy.context.preferences.view.show_splash = False
steps = test_toolkit()


def advance():
    try:
        next(steps)
        return 0.6
    except StopIteration:
        bpy.ops.wm.quit_blender()
    except Exception:
        traceback.print_exc()
        sys.stderr.flush()
        os._exit(1)


bpy.app.timers.register(advance, first_interval=1)
