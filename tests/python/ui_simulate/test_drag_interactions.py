# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""
This file does not run anything; its methods are accessed by ``run_blender_setup.py``.

These tests use real mouse motion in Blender's event, but not native
OS drag-and-drop.
"""

import modules.ui_test_utils as ui


def skin_pick_unselected_bound_rig():
    import bpy
    from mathutils import Vector
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from bl_operators import skin_layers as skin

    e, t, window = ui.test_window()
    area = _window_area(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    view = area.spaces.active.region_3d
    view.view_rotation = (1, 0, 0, 0)
    view.view_perspective = 'ORTHO'
    view.view_distance = 6
    view.view_location = (0, 0, 0)
    ctx = bpy.context
    with ctx.temp_override(window=window, area=area, region=region):
        bpy.utils.keyconfig_set(bpy.utils.preset_find("XM_KeyMapping", "keyconfig"))
        bpy.ops.object.select_all(action='SELECT')
        bpy.ops.object.delete()

        def make_rig(bones):
            bpy.ops.object.armature_add(enter_editmode=True)
            rig = ctx.object
            for i, (name, x) in enumerate(bones):
                bone = rig.data.edit_bones.new(name) if i else rig.data.edit_bones[0]
                bone.name = name
                bone.head, bone.tail = (x, -.5, 0), (x, .5, 0)
            bpy.ops.object.mode_set(mode='OBJECT')
            rig.show_in_front = True
            return rig

        rig = make_rig([("A", -.7), ("B", .7), ("Control", 0)])
        rig.data.bones["Control"].use_deform = False
        other = make_rig([("B", 1.7), ("Overlap", .7)])
        bpy.ops.mesh.primitive_cube_add()
        mesh = ctx.object
        mesh.modifiers.new("Bind", 'ARMATURE').object = rig
        ctx.scene.tool_settings.lock_object_mode = True
        bpy.ops.object.mode_set(mode='WEIGHT_PAINT')
        bpy.ops.paint.skin_source(layered=True)
        skin.select_influence(mesh, rig.data.bones["A"])
        t.assertEqual(rig.mode, 'OBJECT')

    def click(x):
        point = location_3d_to_region_2d(region, view, Vector((x, 0, 0)))
        e.cursor_position_set(region.x + round(point.x), region.y + round(point.y), move=True)
        e.shift.alt.leftmouse.tap()

    other_selection = [pb.select for pb in other.pose.bones]
    for mask, x, expected in ((None, 1.7, "A"), (None, .7, "B"), (None, 0, "B"), (None, -2, "B"),
                              ("use_paint_mask_vertex", -.7, "A"), ("use_paint_mask", .7, "B")):
        if mask:
            setattr(mesh.data, mask, True)
        yield
        click(x)
        yield
        t.assertIn(expected, mesh.vertex_groups, (mask, x))
        t.assertEqual(mesh.skin_layers.influence, mesh.vertex_groups[expected].skin_channel, (mask, x))
        t.assertEqual(mesh["_skin_active_channel"], mesh.skin_layers.influence)
        t.assertEqual(mesh.skin_layers.bone_index, rig.data.bones.find(expected))
        t.assertEqual(ctx.view_layer.objects.active, mesh)
        t.assertTrue(mesh.select_get())
        t.assertFalse(rig.select_get() or other.select_get())
        t.assertEqual([pb.select for pb in other.pose.bones], other_selection)
        t.assertEqual(rig.mode, 'OBJECT')


def skin_box_fill():
    import bpy
    import numpy as np
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from bl_operators import skin_layers as skin

    e, t, window = ui.test_window()
    area = _window_area(window, 'VIEW_3D')
    area.spaces.active.region_3d.view_rotation = (1, 0, 0, 0)
    area.spaces.active.region_3d.view_perspective = 'ORTHO'
    area.spaces.active.region_3d.view_distance = 5
    area.spaces.active.region_3d.view_location = (0, 0, 0)
    region = next(r for r in area.regions if r.type == 'WINDOW')
    panel = next(a for a in window.screen.areas if a != area)
    panel.type = 'WEIGHT_LAYERS'
    yield
    ctx = bpy.context
    with ctx.temp_override(window=window, area=area, region=region):
        bpy.ops.object.select_all(action='SELECT')
        bpy.ops.object.delete()
        bpy.ops.object.armature_add()
        rig = ctx.object
        rig.hide_set(True)
        mesh = bpy.data.meshes.new("Box Fill")
        mesh.from_pydata([(x, y, z) for z in (0, -.4) for x, y in
                          ((-1, -1), (1, -1), (1, 1), (-1, 1))], [], [(0, 1, 2, 3), (4, 5, 6, 7)])
        obj = bpy.data.objects.new(mesh.name, mesh)
        ctx.collection.objects.link(obj)
        ctx.view_layer.objects.active = obj
        obj.select_set(True)
        obj.modifiers.new("Bind", 'ARMATURE').object = rig
        bpy.ops.paint.skin_source()
        bpy.ops.paint.skin_layer_edit(action='ADD')
        bpy.ops.object.mode_set(mode='WEIGHT_PAINT')
    name = obj.name
    obj.skin_layers.value = .375
    obj.skin_layers.strength = .01
    obj.skin_layers.brush = 'SMOOTH'
    bpy.ops.ed.undo_push(message="Box Fill Fixture")
    yield

    def drag(cancel=False):
        with ctx.temp_override(window=window, area=panel, region=next(r for r in panel.regions if r.type == 'WINDOW')):
            t.assertEqual(bpy.ops.paint.skin_box_fill('INVOKE_DEFAULT'), {'RUNNING_MODAL'})
        coords = [location_3d_to_region_2d(region, area.spaces.active.region_3d, mesh.vertices[i].co)
                  for i in (0, 3)]
        e.cursor_position_set(region.x + round(coords[1].x) + 12, region.y + round(coords[1].y) + 12, move=True)
        e.leftmouse.press()
        yield
        e.cursor_position_set(region.x + round(coords[0].x) - 12, region.y + round(coords[0].y) - 12, move=True)
        yield
        if cancel:
            yield e.esc()
        e.leftmouse.release()
        yield

    def values():
        obj = bpy.data.objects[name]
        state = obj.skin_layers
        return skin.read_values(obj.data, skin.layer_key(state, skin.current_layer(state)) + "_" + str(state.influence))

    yield from drag(cancel=True)
    np.testing.assert_array_equal(values(), 0)
    yield from drag()
    np.testing.assert_array_equal(values(), [.375, 0, 0, .375, 0, 0, 0, 0])
    t.assertFalse(mesh.use_paint_mask_vertex)
    yield e.ctrl.z()
    yield
    np.testing.assert_array_equal(values(), 0)
    obj = bpy.data.objects[name]
    mesh = obj.data
    area.spaces.active.shading.show_xray = True
    obj.skin_layers.target = 'MASK'
    obj.skin_layers.value = 0
    yield
    yield from drag()
    state = obj.skin_layers
    mask = skin.read_values(mesh, skin.layer_key(state, skin.current_layer(state)) + "_mask")
    np.testing.assert_array_equal(mask, [0, 1, 1, 0, 0, 1, 1, 0])

    state.target = 'WEIGHT'
    state.value = .625
    mesh.use_paint_mask = True
    mesh.polygons[0].select = False
    mesh.polygons[1].select = True
    mesh.update()
    yield
    yield from drag()
    np.testing.assert_array_equal(values(), [0, 0, 0, 0, .625, 0, 0, .625])
    t.assertTrue(mesh.use_paint_mask)
    t.assertEqual([f.select for f in mesh.polygons], [False, True])

    mesh.use_paint_mask_vertex = True
    for v in mesh.vertices:
        v.select = False
    mesh.update()
    state.value = 0
    yield
    yield from drag()
    np.testing.assert_array_equal(values(), 0)
    t.assertEqual([v.index for v in mesh.vertices if v.select], [0, 3, 4, 7])

    # Independent depth policies override the view only for the selection query.
    state.box_depth = 'VISIBLE'
    state.value = .5
    yield from drag()
    np.testing.assert_array_equal(values(), [.5, 0, 0, .5, 0, 0, 0, 0])
    t.assertTrue(area.spaces.active.shading.show_xray)
    area.spaces.active.shading.show_xray = False
    area.spaces.active.shading.xray_alpha = 1
    state.box_depth = 'THROUGH'
    state.value = .25
    yield from drag()
    np.testing.assert_array_equal(values(), [.25, 0, 0, .25, .25, 0, 0, .25])
    t.assertFalse(area.spaces.active.shading.show_xray)
    t.assertEqual(area.spaces.active.shading.xray_alpha, 1)


def _window_area(window, area_type):
    area = ui.largest_area(window.screen)
    area.type = area_type
    return area


def held_weight_brush_popup():
    import bpy
    from pathlib import Path
    from bl_operators.paint_brush_popup import VIEW3D_PT_held_brush_settings, brush_controls

    e, t, window = ui.test_window()
    area = _window_area(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    ctx = bpy.context
    bounds = []

    def observe(panel, context):
        popup = context.region_popup
        if popup:
            bounds.append((popup.x, popup.y, popup.width, popup.height))

    VIEW3D_PT_held_brush_settings.append(observe)
    try:
        with ctx.temp_override(window=window, area=area, region=region):
            preset = Path(bpy.utils.system_resource('SCRIPTS')) / 'presets/keyconfig/XM_KeyMapping.py'
            bpy.utils.keyconfig_set(str(preset))
            bpy.ops.object.armature_add()
            rig = ctx.object
            rig.hide_set(True)
            bpy.ops.mesh.primitive_grid_add()
            obj = ctx.object
            obj.modifiers.new("Bind", 'ARMATURE').object = rig
            bpy.ops.paint.skin_source()
            bpy.ops.object.mode_set(mode='WEIGHT_PAINT')
        yield
        for layered in (True, False):
            with ctx.temp_override(window=window, area=area, region=region):
                if not layered:
                    bpy.ops.paint.skin_source(layered=False)
                (_, _, _), (owner, prop, _) = brush_controls(ctx)
                setattr(owner, prop, .2)
            bounds.clear()
            e.cursor_position_set(region.x+region.width//2, region.y+region.height//2, move=True)
            e.space.press()
            yield
            t.assertTrue(bounds)
            t.assertFalse(window.screen.is_animation_playing)
            x,y,w,h = bounds[-1]
            e.cursor_position_set(x+round(w*.45), y+round(h*.4), move=True)
            yield
            e.leftmouse.press()
            yield
            e.cursor_position_set(x+round(w*.75), y+round(h*.4), move=True)
            yield
            e.space.release()
            yield
            e.leftmouse.release()
            yield
            t.assertGreater(getattr(owner, prop), .2)
    finally:
        VIEW3D_PT_held_brush_settings.remove(observe)


def skin_brush_radius_undo():
    import bpy
    import numpy as np
    from bl_operators import skin_layers as skin
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Vector

    e, t, window = ui.test_window()
    area = _window_area(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active
    space.region_3d.view_rotation = (1, 0, 0, 0)
    space.region_3d.view_perspective = 'ORTHO'
    space.region_3d.view_location = (0, 0, 0)
    space.region_3d.view_distance = 4
    yield
    ctx = bpy.context
    with ctx.temp_override(window=window, area=area, region=region):
        bpy.ops.object.select_all(action='SELECT')
        bpy.ops.object.delete()
        bpy.ops.object.armature_add()
        rig = ctx.object
        rig.hide_set(True)
        bpy.ops.mesh.primitive_grid_add(x_subdivisions=16, y_subdivisions=16, size=2)
        obj = ctx.object
        name = obj.name
        obj.modifiers.new("Bind", 'ARMATURE').object = rig
        bpy.ops.paint.skin_source()
        bpy.ops.object.mode_set(mode='WEIGHT_PAINT')
        obj.skin_layers.brush = 'HARD'
        obj.skin_layers.value = .625
        obj.skin_layers.radius = 45
        bpy.ops.ed.undo_push(message="Before brush resize")
        bpy.ops.paint.weight_brush_scale_size(scalar=2)
    yield
    xy = location_3d_to_region_2d(region, space.region_3d, Vector((0, 0, 0)))
    e.cursor_position_set(region.x + round(xy.x), region.y + round(xy.y), move=True)
    yield e.leftmouse()
    yield

    def verify(expected_max):
        obj = bpy.data.objects[name]
        state = obj.skin_layers
        weight = skin.layer_key(state, skin.current_layer(state)) + "_" + str(state.influence)
        t.assertEqual(float(np.max(skin.read_values(obj.data, weight))), expected_max)
        t.assertEqual(state.radius, 90)

    verify(.625)
    yield e.ctrl.z()
    yield
    verify(0.)
    yield e.ctrl.shift.z()
    yield
    verify(.625)


def _mouse_move_line(e, start_xy, end_xy, steps=8):
    start_x, start_y = start_xy
    end_x, end_y = end_xy

    for step in range(steps + 1):
        factor = step / steps
        x = round(start_x + (end_x - start_x) * factor)
        y = round(start_y + (end_y - start_y) * factor)
        e.cursor_position_set(x, y, move=True)
        yield


def _modal_translate(e, start_xy, delta_xy, steps=8):
    """
    Start a standard Blender grab/translate and move the cursor along a line.
    """
    end_xy = (start_xy[0] + delta_xy[0], start_xy[1] + delta_xy[1])
    e.cursor_position_set(*start_xy, move=True)
    yield
    yield e.g()
    yield from _mouse_move_line(e, start_xy, end_xy, steps=steps)
    yield e.ret()
    yield


def _setup_compositor_tree(window):
    import bpy

    scene = window.scene
    tree = bpy.data.node_groups.new(name="ui_simulate_single_drag", type="CompositorNodeTree")
    scene.compositing_node_group = tree
    return tree


def _setup_node_editor(window, tree):
    area = _window_area(window, "NODE_EDITOR")
    space = area.spaces.active
    space.tree_type = tree.bl_idname
    space.node_tree = tree
    return area


def _setup_dopesheet(window):
    area = _window_area(window, "DOPESHEET_EDITOR")
    space = area.spaces.active
    space.ui_mode = "DOPESHEET"
    space.show_markers = True
    return area, space


def _setup_graph_editor(window):
    area = _window_area(window, "GRAPH_EDITOR")
    space = area.spaces.active
    return area, space


def _setup_image_editor(window):
    area = _window_area(window, "IMAGE_EDITOR")
    space = area.spaces.active
    return area, space


def _setup_uv_editor(window):
    area = _window_area(window, "IMAGE_EDITOR")
    space = area.spaces.active
    space.mode = "UV"
    return area


def _animated_cube():
    import bpy
    cube = bpy.data.objects["Cube"]
    scene = bpy.context.scene
    scene.frame_set(1)
    cube.location = (0.0, 0.0, 0.0)
    cube.keyframe_insert(data_path="location", frame=1)
    scene.frame_set(20)
    cube.location = (4.0, 1.5, 2.0)
    cube.keyframe_insert(data_path="location", frame=20)
    scene.frame_set(1)
    return cube


def _select_keyframe(action, fcurve, index=0):
    """
    Select only the requested keyframe on an F-Curve.
    """
    action.deselect_keys()

    keyframe = fcurve.keyframe_points[index]
    keyframe.select_control_point = True
    return keyframe


def _prepare_uv_vertex_selection(mesh):
    import bmesh
    import bpy

    # use_uv_select_sync lives on Scene.tool_settings, not on Mesh
    bpy.context.scene.tool_settings.use_uv_select_sync = True
    bm = bmesh.from_edit_mesh(mesh)

    for vert in bm.verts:
        vert.select = False

    # Select vertex 0 for the drag test.
    bm.verts[0].select = True
    bm.select_history.clear()
    bm.select_history.add(bm.verts[0])
    bmesh.update_edit_mesh(mesh, loop_triangles=False, destructive=False)


def _get_fcurve(obj, data_path, index=0):
    """
    Return (action, fcurve) for the requested animation channel.
    """
    action = obj.animation_data.action
    slot = obj.animation_data.action_slot
    channelbag = action.layers[0].strips[0].channelbag(slot)
    return action, channelbag.fcurves.find(data_path, index=index)


def view3d_object_drag():
    import bpy
    e, t, window = ui.test_window()
    area = _window_area(window, "VIEW_3D")
    cube = bpy.data.objects["Cube"]
    cube.select_set(True)
    window.view_layer.objects.active = cube
    yield

    before_location = tuple(cube.location)
    before_active = window.view_layer.objects.active

    yield from _modal_translate(e, ui.get_area_center(area), (120, 70))

    after_location = tuple(cube.location)
    t.assertNotEqual(after_location, before_location, "Object location should change after dragging")
    t.assertIs(window.view_layer.objects.active, before_active, "Active object should remain the dragged object")
    t.assertTrue(cube.select_get(), "Selection should be preserved")

    yield e.ctrl.z()
    yield
    cube = bpy.data.objects["Cube"]
    t.assertEqual(tuple(cube.location), before_location, "Undo should restore the exact object location")

    yield e.ctrl.shift.z()
    yield
    cube = bpy.data.objects["Cube"]
    t.assertEqual(tuple(cube.location), after_location, "Redo should restore the moved object location")


def viewport_navigation_drags():

    e, t, window = ui.test_window()
    area = _window_area(window, "VIEW_3D")
    region = next(region for region in area.regions if region.type == "WINDOW")
    rv3d = region.data

    before_rotation = tuple(rv3d.view_rotation)
    before_location = tuple(rv3d.view_location)
    before_distance = rv3d.view_distance

    center = ui.get_area_center(area)
    yield from e.middlemouse.cursor_motion(ui.cursor_motion_data_circle(center, 80))
    t.assertNotEqual(tuple(rv3d.view_rotation), before_rotation, "Rotate drag should change the view rotation")

    yield from e.shift.middlemouse.cursor_motion(ui.cursor_motion_data_x(window))
    t.assertNotEqual(tuple(rv3d.view_location), before_location, "Pan drag should change the view location")

    yield from e.ctrl.middlemouse.cursor_motion(ui.cursor_motion_data_y(window))
    t.assertNotEqual(rv3d.view_distance, before_distance, "Zoom drag should change the view distance")


def node_single_drag():
    """
    Translate a single node in the compositor node editor.
    """

    e, t, window = ui.test_window()
    tree = _setup_compositor_tree(window)
    area = _setup_node_editor(window, tree)

    node = tree.nodes.new("CompositorNodeRGB")
    node.name = "TestRGBNode"
    node.location = (0.0, 0.0)
    node.select = True
    tree.nodes.active = node
    yield

    before_location = tuple(node.location)

    yield from _modal_translate(e, ui.get_area_center(area), (140, 90))

    after_location = tuple(node.location)

    t.assertNotEqual(
        after_location,
        before_location,
        "Node location should change after translate",
    )


def node_multiple_drag():
    """
    Drag multiple selected nodes together and verify the relative offsets stay intact.
    """
    e, t, window = ui.test_window()
    tree = _setup_compositor_tree(window)
    area = _setup_node_editor(window, tree)

    nodes = [
        tree.nodes.new("CompositorNodeRGB"),
        tree.nodes.new("CompositorNodeRGB"),
        tree.nodes.new("CompositorNodeRGB"),
    ]
    locations = [(0.0, 0.0), (160.0, 40.0), (-120.0, -80.0)]
    for node, location in zip(nodes, locations, strict=True):
        node.location = location
        node.select = True
    tree.nodes.active = nodes[0]
    yield

    before = [tuple(node.location) for node in nodes]
    yield from _modal_translate(e, ui.get_area_center(area), (110, 65))
    after = [tuple(node.location) for node in nodes]

    delta_0 = (after[0][0] - before[0][0], after[0][1] - before[0][1])
    t.assertNotEqual(delta_0, (0.0, 0.0), "Selected nodes should move")
    for idx, (before_loc, after_loc) in enumerate(zip(before, after, strict=True)):
        delta = (after_loc[0] - before_loc[0], after_loc[1] - before_loc[1])
        t.assertAlmostEqual(
            delta[0],
            delta_0[0],
            places=4,
            msg=f"Selected node {idx} X delta differs",
        )
        t.assertAlmostEqual(
            delta[1],
            delta_0[1],
            places=4,
            msg=f"Selected node {idx} Y delta differs",
        )


def dopesheet_keyframe_drag():
    """
    Drag a selected keyframe in the Dope Sheet.
    """

    e, t, window = ui.test_window()
    area, _ = _setup_dopesheet(window)

    cube = _animated_cube()
    action, fcurve = _get_fcurve(cube, "location", index=0)
    keyframe = _select_keyframe(action, fcurve, index=1)
    yield

    before = tuple(keyframe.co)

    yield from _modal_translate(
        e,
        ui.get_area_center(area),
        (120, 0),
    )

    after = tuple(keyframe.co)

    t.assertNotEqual(
        after,
        before,
        "Dope Sheet keyframe coordinates should change after dragging",
    )

    t.assertTrue(
        keyframe.select_control_point,
        "Dragged keyframe should remain selected",
    )


def graph_editor_drag():
    """
    Drag a selected Graph Editor keyframe.
    """

    e, t, window = ui.test_window()
    area, _ = _setup_graph_editor(window)

    cube = _animated_cube()
    action, fcurve = _get_fcurve(cube, "location", index=0)
    keyframe = _select_keyframe(action, fcurve, index=1)
    yield

    before = tuple(keyframe.co)

    yield from _modal_translate(
        e,
        ui.get_area_center(area),
        (120, 60),
    )

    after = tuple(keyframe.co)

    t.assertNotEqual(
        after,
        before,
        "Graph keyframe coordinates should change after dragging",
    )

    # Verify the dragged keyframe remains selected after the interaction.
    t.assertTrue(
        keyframe.select_control_point,
        "Dragged keyframe should remain selected",
    )


def uv_editor_drag():
    """
    Drag a UV vertex in the UV editor.
    """
    import bmesh

    e, t, window = ui.test_window()
    area = _setup_uv_editor(window)

    # Create a plane and enter Edit Mode.
    yield from ui.call_menu(e, "Add -> Mesh -> Plane")
    plane = window.view_layer.objects.active
    plane.select_set(True)
    window.view_layer.objects.active = plane

    yield e.tab()
    t.assertEqual(plane.mode, 'EDIT', "Object should be in Edit Mode after pressing Tab")

    mesh = plane.data

    # Ensure a UV map exists.
    if mesh.uv_layers.active is None:
        mesh.uv_layers.new(name="UVMap")

    _prepare_uv_vertex_selection(mesh)
    yield

    bm = bmesh.from_edit_mesh(mesh)
    uv_layer = bm.loops.layers.uv.active

    t.assertIsNotNone(uv_layer, "Mesh should have an active UV layer")
    t.assertGreater(len(bm.faces), 0, "Mesh should contain at least one face")

    loop = bm.faces[0].loops[0]
    before = tuple(loop[uv_layer].uv)

    yield from _modal_translate(e, ui.get_area_center(area), (100, 50))

    bmesh.update_edit_mesh(mesh)

    bm = bmesh.from_edit_mesh(mesh)
    uv_layer = bm.loops.layers.uv.active
    loop = bm.faces[0].loops[0]
    after = tuple(loop[uv_layer].uv)

    t.assertNotEqual(after, before, "UV coordinates should change after dragging")

    yield e.ctrl.z()

    # Undo may re-allocate the object and Mesh datablocks, so reacquire
    # both from the current view layer.
    plane = window.view_layer.objects.active
    mesh = plane.data

    bm = bmesh.from_edit_mesh(mesh)
    uv_layer = bm.loops.layers.uv.active
    loop = bm.faces[0].loops[0]

    t.assertEqual(tuple(loop[uv_layer].uv), before, "Undo should restore the exact UV coordinates")


def image_editor_pan():
    """
    Pan the image editor with the middle mouse button.
    """
    e, t, window = ui.test_window()
    area, space = _setup_image_editor(window)
    region = next(region for region in area.regions if region.type == "WINDOW")

    space.zoom_percentage = 400.0
    yield

    probe_x, probe_y = ui.get_area_center(area)
    before_cur = tuple(region.view2d.region_to_view(probe_x - region.x, probe_y - region.y))

    yield from e.middlemouse.cursor_motion(ui.cursor_motion_data_x(window))
    after_cur = tuple(region.view2d.region_to_view(probe_x - region.x, probe_y - region.y))

    t.assertNotEqual(after_cur, before_cur, "Image editor view should pan")
