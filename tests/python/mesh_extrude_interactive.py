# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run in a fresh window with --factory-startup --enable-event-simulate --python this_file."""

import os
import traceback
from math import pi

import bmesh
import bpy
from bpy_extras.view3d_utils import location_3d_to_region_2d
from mathutils import Quaternion, Vector


def mesh():
    return bmesh.from_edit_mesh(bpy.context.edit_object.data)


def volume():
    return mesh().calc_volume(signed=True)


def event(kind, value, x, y):
    bpy.context.window.event_simulate(type=kind, value=value, x=x, y=y)


def drag(x, y, dx, dy):
    event('MOUSEMOVE', 'NOTHING', x, y)
    yield
    event('LEFTMOUSE', 'PRESS', x, y)
    event('MOUSEMOVE', 'NOTHING', x + dx // 2, y + dy // 2)
    yield
    event('MOUSEMOVE', 'NOTHING', x + dx, y + dy)
    yield


def check():
    ctx = bpy.context
    region = ctx.region
    x = region.x + int(region.width * .65)
    y = region.y + int(region.height * .55)
    event('ESC', 'PRESS', x, y)
    event('ESC', 'RELEASE', x, y)
    yield
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_mode(type='FACE')
    bpy.ops.mesh.select_all(action='DESELECT')
    # Keep a wrapper alive across preview, cancel and undo. The edit mesh must
    # invalidate it on undo even after restoring a modal BMesh snapshot.
    bm = mesh()
    face = next(f for f in bm.faces if f.normal.z > .9)
    face.select_set(True)
    bm.faces.active = face
    bmesh.update_edit_mesh(ctx.edit_object.data)
    ctx.tool_settings.workspace_tool_type = 'DEFAULT'
    bpy.ops.wm.tool_set_by_id(name='builtin.smart_extrude')
    bpy.ops.ed.undo_push(message="Selected top face")
    yield
    yield from drag(x, y, 48, 0)
    assert volume() > 8.01
    event('ESC', 'PRESS', x + 48, y)
    event('LEFTMOUSE', 'RELEASE', x + 48, y)
    yield
    assert abs(volume() - 8) < 1e-5 and len(mesh().faces) == 6
    yield from drag(x, y, -48, 0)
    result = volume()
    assert 0 < result < 7.99
    event('LEFTMOUSE', 'RELEASE', x - 48, y)
    yield
    assert bpy.ops.ed.undo() == {'FINISHED'}
    yield
    assert abs(volume() - 8) < 1e-5
    assert bpy.ops.ed.redo() == {'FINISHED'}
    yield
    assert abs(volume() - result) < 1e-5
    assert bpy.ops.ed.undo() == {'FINISHED'}
    yield
    bm = mesh()
    for face in bm.faces:
        face.select_set(abs(face.normal.z) > .9)
    bm.faces.active = next(f for f in bm.faces if f.normal.z > .9)
    bmesh.update_edit_mesh(ctx.edit_object.data)

    view = ctx.region_data
    view.view_rotation = Quaternion((1, 0, 0), pi / 2)
    view.view_location = (0, 0, 0)
    view.view_perspective = 'ORTHO'
    ctx.tool_settings.workspace_tool_type = 'FALLBACK'
    bpy.ops.wm.tool_set_by_id(name='builtin.extrude_outset')
    yield
    center = location_3d_to_region_2d(region, view, Vector((0, 0, 0)))
    x = region.x + int(center.x)
    y = region.y + int(center.y + ctx.preferences.view.gizmo_size * ctx.preferences.system.ui_scale)
    yield from drag(x, y, 0, 40)
    heights = sorted(f.calc_center_median().z for f in bm.faces if f.select)
    assert len(heights) == 2 and heights[0] < -1.001 and heights[1] > 1.001, heights
    event('LEFTMOUSE', 'RELEASE', x, y + 40)
    yield
    assert not any(op.bl_idname == 'MESH_OT_omni_outset_face' for op in ctx.window.modal_operators)
    print("EXTRUDE_INTERACTIVE_OK", flush=True)


steps = check()


def tick():
    try:
        area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
        region = next(r for r in area.regions if r.type == 'WINDOW')
        with bpy.context.temp_override(area=area, region=region):
            next(steps)
        return .35
    except StopIteration:
        bpy.ops.wm.quit_blender()
    except Exception:
        traceback.print_exc()
        os._exit(1)


bpy.app.timers.register(tick, first_interval=1.5)
