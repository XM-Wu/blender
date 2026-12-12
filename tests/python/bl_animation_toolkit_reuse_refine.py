# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise the Character Reuse and Curve Refinement panels in an isolated Blender window."""

import os
from pathlib import Path
import sys
import traceback

import bpy
from bpy_extras.anim_utils import animdata_get_channelbag_for_assigned_slot
from mathutils import Matrix


def done(result):
    assert result == {'FINISHED'}, result


def close(a, b):
    assert abs(a - b) < 1e-4, (a, b)


def rig(name):
    data = bpy.data.armatures.new(name)
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    for other in bpy.context.selected_objects:
        other.select_set(False)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='EDIT')
    for name, x, roll in (('Hand.L', 1, 0.2), ('Hand.R', -1, -0.9)):
        b = data.edit_bones.new(name)
        b.head, b.tail, b.roll = (x, 0, 0), (x, 0, 1), roll
    bpy.ops.object.mode_set(mode='POSE')
    return obj


def select(obj, bones):
    for b in obj.pose.bones:
        b.select = b in bones
    if bones:
        obj.data.bones.active = bones[-1].bone


def run():
    window = bpy.context.window_manager.windows[0]
    area = max(window.screen.areas, key=lambda a: a.width * a.height)
    region = lambda: next(r for r in area.regions if r.type == 'WINDOW')
    output = Path(sys.argv[sys.argv.index('--') + 1]).resolve() if '--' in sys.argv else None
    if output:
        output.mkdir(parents=True, exist_ok=True)

    def capture(name):
        if output:
            with bpy.context.temp_override(window=window, area=area, region=region()):
                done(bpy.ops.screen.screenshot_area(filepath=str(output / (name + '.png'))))

    scene = bpy.context.scene
    with bpy.context.temp_override(window=window, area=area, region=region()):
        obj = rig("Source Character")
        left, right = obj.pose.bones
        select(obj, [left, right])
        done(bpy.ops.pose.selection_set_add_and_assign())
        obj.selection_sets[0].name = "Hands"
        select(obj, [])
        done(bpy.ops.pose.selection_set_select())
        assert set(bpy.context.selected_pose_bones) == {left, right}
        left["curl"] = 2.0
        right["curl"] = 0.0
        done(bpy.ops.pose.toolkit_rig(action='PAIR', negate="curl"))
        left.name = "Main Hand"
        select(obj, [left])
        done(bpy.ops.pose.toolkit_rig(action='OPPOSITE'))
        assert right.select and not left.select
        select(obj, [left])
        left.location = (1, 2, 3)
        done(bpy.ops.pose.toolkit_rig(action='SAVE'))
        left.location.x = 19
        left["curl"] = -5.0
        done(bpy.ops.pose.toolkit_rig(action='RESET'))
        close(left.location.x, 1)
        close(left["curl"], 2)
        done(bpy.ops.pose.copy())
        left.location.x = 10
        done(bpy.ops.pose.paste())
        close(left.location.x, 1)
        left.rotation_quaternion = (0.8, 0, 0.6, 0)
        select(obj, [left, right])
        done(bpy.ops.pose.toolkit_rig(action='TO_ACTIVE'))
        reflect = Matrix.Diagonal((-1, 1, 1))
        sl = left.bone.matrix_local.to_quaternion().to_matrix()
        sr = right.bone.matrix_local.to_quaternion().to_matrix()
        close((sr @ right.location - reflect @ sl @ left.location).length, 0)
        expected_rot = reflect @ sl @ left.rotation_quaternion.to_matrix() @ sl.transposed() @ reflect
        actual_rot = sr @ right.rotation_quaternion.to_matrix() @ sr.transposed()
        close(actual_rot.to_quaternion().rotation_difference(expected_rot.to_quaternion()).angle, 0)
        close(right["curl"], -2)
        select(obj, [left])
        done(bpy.ops.pose.toolkit_rig(action='MIRROR'))
        for t, val in ((1.5, 1), (5.5, 5)):
            left.location.x = val
            left.keyframe_insert(data_path="location", frame=t, index=0)
            left.keyframe_insert(data_path='["curl"]', frame=t)
        done(bpy.ops.pose.toolkit_clip(mode='COPY'))
        done(bpy.ops.pose.toolkit_rig(action='ALL'))
        bag = animdata_get_channelbag_for_assigned_slot(obj.animation_data)
        mirror = bag.fcurves.find(right.path_from_id('location'), index=0)
        assert [k.co.x for k in mirror.keyframe_points] == [1.5, 5.5]
        mirror.keyframe_points.insert(3, 17)
        select(obj, [right, left])
        done(bpy.ops.pose.toolkit_reference_times())
        assert [k.co.x for k in mirror.keyframe_points] == [1.5, 5.5]
        # The copied bone is still selected: Paste Mirrored goes to its opposite.
        select(obj, [left])
        source = bag.fcurves.find(left.path_from_id('location'), index=0)
        source_keys = [tuple(k.co) for k in source.keyframe_points]
        scene.frame_set(20)
        done(bpy.ops.pose.toolkit_clip(mode='MIRROR'))
        assert [tuple(k.co) for k in source.keyframe_points] == source_keys
        assert [k.co.x for k in mirror.keyframe_points] == [1.5, 5.5, 20, 24]
        done(bpy.ops.object.mode_set(mode='OBJECT'))
        obj = rig("Destination Character")
        dst = obj.pose.bones[0]
        select(obj, [dst])
        scene.frame_set(10)
        done(bpy.ops.pose.toolkit_clip(mode='REPLACE'))
        bag = animdata_get_channelbag_for_assigned_slot(obj.animation_data)
        fc = bag.fcurves.find(dst.path_from_id("location"), index=0)
        assert [tuple(k.co) for k in fc.keyframe_points] == [(10, 1), (14, 5)]
        done(bpy.ops.pose.toolkit_clip(mode='INSERT'))
        assert [k.co.x for k in fc.keyframe_points] == [10, 14, 15, 19]
        select(obj, [obj.pose.bones[1]])
        done(bpy.ops.pose.toolkit_clip(mode='MIRROR'))
        mirrored = bag.fcurves.find(obj.pose.bones[1].path_from_id('location'), index=0)
        assert [k.co.x for k in mirrored.keyframe_points] == [10, 14]
        select(obj, list(obj.pose.bones))
        done(bpy.ops.pose.selection_set_add_and_assign())
        obj.selection_sets[0].name = "Hands"
        area.spaces.active.show_region_ui = True
    yield
    next(r for r in area.regions if r.type == 'UI').active_panel_category = 'Animation'
    area.tag_redraw()
    yield
    capture('character-reuse')

    with bpy.context.temp_override(window=window, area=area, region=region()):
        done(bpy.ops.object.mode_set(mode='OBJECT'))
        cube = bpy.data.objects['Cube']
        for other in bpy.context.selected_objects:
            other.select_set(False)
        cube.select_set(True)
        bpy.context.view_layer.objects.active = cube
        for axis in range(2):
            for t, val in ((1, 0), (3, 4), (5, 2), (7, 8), (9, 0)):
                cube.location[axis] = val + axis
                cube.keyframe_insert(data_path="location", frame=t, index=axis)
    area.type = 'GRAPH_EDITOR'
    area.spaces.active.show_region_ui = True
    yield
    bag = animdata_get_channelbag_for_assigned_slot(cube.animation_data)
    guide, dst = bag.fcurves
    for fc in (guide, dst):
        fc.select = True
        for k in fc.keyframe_points:
            k.select_control_point = True
            k.interpolation = 'LINEAR'
    graph = bpy.ops.graph
    with bpy.context.temp_override(window=window, area=area, region=region(),
                                   selected_editable_fcurves=[guide, dst], active_editable_fcurve=guide):
        done(graph.toolkit_times(mode='COPY'))
        guide.keyframe_points[2].type = 'EXTREME'
        done(graph.toolkit_times(mode='COPY_TYPE', key_type='EXTREME'))
        done(graph.toolkit_times(mode='TINT'))
        assert dst.keyframe_points[2].type == 'EXTREME'
        done(graph.toolkit_times(mode='COPY'))
        for mode in ('MERGE', 'REPLACE', 'INSERT', 'SHARE'):
            scene.frame_set(1)
            done(graph.toolkit_times(mode=mode))
        dst.keyframe_points.insert(4, 3)
        done(graph.toolkit_times(mode='REFERENCE'))
        assert [k.co.x for k in dst.keyframe_points] == [1, 3, 5, 7, 9]
        done(graph.toolkit_times(mode='SHARE_REFERENCE'))
        done(graph.toolkit_times(mode='INTERVAL', interval=2))
        for mode in ('SMART', 'POLISHED', 'FLOW', 'BOUNCE', 'CYCLE'):
            done(graph.toolkit_tangent(mode=mode))
            if mode == 'CYCLE':
                a, b = guide.keyframe_points[0], guide.keyframe_points[-1]
                close((a.handle_right.y-a.co.y)/(a.handle_right.x-a.co.x),
                      (b.handle_left.y-b.co.y)/(b.handle_left.x-b.co.x))
        for style in ('SMART', 'POLISHED', 'FLOW', 'BOUNCE', 'AUTO', 'SPLINE', 'CLAMPED', 'LINEAR', 'FLAT', 'PLATEAU'):
            incoming = dst.keyframe_points[2].handle_left.copy()
            done(graph.toolkit_blend_handles(style=style, side='RIGHT', factor=0.5))
            close((dst.keyframe_points[2].handle_left - incoming).length, 0)
        for fc in (guide, dst):
            for i, k in enumerate(fc.keyframe_points):
                k.select_control_point = 1 <= i <= 3
        times = [k.co.x for k in dst.keyframe_points]
        expected = dst.evaluate(times[1] - 1)
        done(graph.toolkit_segments(mode='STAGGER'))
        assert times == [k.co.x for k in dst.keyframe_points]
        close(dst.keyframe_points[1].co.y, expected)
        tail = dst.keyframe_points[3].co.y
        done(graph.toolkit_segments(mode='STITCH'))
        close(dst.keyframe_points[1].co.y, dst.keyframe_points[0].co.y)
        close(dst.keyframe_points[3].co.y, tail)
        done(graph.toolkit_segments(mode='CONNECT'))
        done(graph.toolkit_master(mode='CAPTURE'))
        y = dst.keyframe_points[2].co.y
        key = guide.keyframe_points[2]
        key.co_ui = (key.co.x, key.co.y + 2)
        guide.update()
        done(graph.toolkit_master(mode='APPLY'))
        close(dst.keyframe_points[2].co.y, y + 2)
        done(graph.toolkit_master(mode='NEW'))
        independent = bag.fcurves.find('["Master Spline"]', index=0)
        original = dst.keyframe_points[2].co.y
        independent.keyframe_points.insert(5, -1.25)
        independent.update()
        done(graph.toolkit_master(mode='APPLY'))
        close(dst.keyframe_points[2].co.y, original - 1.25)
        done(graph.toolkit_master(mode='CAPTURE'))
        key = dst.keyframe_points[2]
        key.co_ui = (key.co.x, key.co.y + 1)
        dst.update()
        unchanged = [tuple(k.co) for k in dst.keyframe_points]
        assert graph.toolkit_master(mode='APPLY') == {'CANCELLED'}
        assert unchanged == [tuple(k.co) for k in dst.keyframe_points]
        done(graph.toolkit_master(mode='CAPTURE'))
        done(graph.toolkit_master(mode='APPLY'))
        done(graph.view_all())
        for fc in (guide, dst):
            for key in fc.keyframe_points:
                key.select_control_point = True
        done(graph.bake_keys())
        assert len(dst.keyframe_points) >= 9
        before = [dst.evaluate(t/4) for t in range(4, 37)]
        endpoints = [tuple(dst.keyframe_points[i].co) for i in (0, -1)]
        done(graph.decimate(mode='ERROR', remove_error_margin=0.01))
        assert endpoints == [tuple(dst.keyframe_points[i].co) for i in (0, -1)]
        assert max(abs(dst.evaluate(t/4)-before[t-4]) for t in range(4, 37)) < 0.1
    next(r for r in area.regions if r.type == 'UI').active_panel_category = 'Refine'
    area.tag_redraw()
    yield
    capture('curve-refinement')
    with bpy.context.temp_override(window=window, area=area, region=region(),
                                   selected_editable_fcurves=[guide], active_editable_fcurve=guide):
        guide.keyframe_points.clear()
        for t in range(1, 22):
            k = guide.keyframe_points.insert(t, min(t, 22 - t))
            k.interpolation = 'LINEAR'
            k.select_control_point = True
        guide.update()
        done(graph.decimate(mode='ERROR', remove_error_margin=0.01))
        assert len(guide.keyframe_points) < 21
        for t in (1, 11, 21):
            close(guide.evaluate(t), min(t, 22 - t))
    print("Character reuse and curve refinement checks passed.", flush=True)


bpy.context.preferences.view.show_splash = False
bpy.context.preferences.view.language = 'en_US'
steps = run()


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
