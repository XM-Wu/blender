# SPDX-License-Identifier: GPL-2.0-or-later
"""Test Skin Tools brush sampling against an XBone and a posed subdivision cage."""
from types import SimpleNamespace

import bpy
import numpy as np
from bpy_extras.view3d_utils import location_3d_to_region_2d
from mathutils import Matrix, Vector
from bl_operators import skin_layers as skin


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.object.xbone_add(enter_editmode=True)
rig = bpy.context.object
edit = rig.data.edit_bones
root = edit.active
root.name = "Body"
for name, x in (("arm_L0_0_jnt", .5), ("arm_R0_0_jnt", -.5), ("Branch.L", .5)):
    bone = edit.new(name)
    bone.head, bone.tail, bone.parent = (x, 0, 0), (x, .2, 0), root
bpy.ops.object.mode_set(mode='OBJECT')
rig.data.bones.active = rig.data.bones["Body"]
bpy.ops.mesh.primitive_grid_add(x_subdivisions=32, y_subdivisions=32, size=2)
obj = bpy.context.object
mesh = obj.data
obj.modifiers.new("Bind", 'ARMATURE').object = rig
assert not obj.vertex_groups
assert bpy.ops.paint.skin_source() == {'FINISHED'}
state = obj.skin_layers
assert state.display == 'LAYER'
assert obj["_skin_preview"] == skin.layer_key(state, skin.current_layer(state)) + "_" + str(state.influence)
assert state.influence == obj.vertex_groups["Body"].skin_channel != 0
assert bpy.ops.paint.skin_flood() == {'FINISHED'}
assert bpy.ops.paint.skin_layer_edit(action='ADD') == {'FINISHED'}
bpy.ops.object.mode_set(mode='WEIGHT_PAINT')
obj.use_mesh_mirror_x = True
rig.pose.bones["Body"].location.x = .25
bpy.context.view_layer.update()
idx = min(range(len(mesh.vertices)), key=lambda i: (mesh.vertices[i].co - Vector((.5, 0, 0))).length)
op = skin.PAINT_OT_skin_layer_stroke
area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
region = next(r for r in area.regions if r.type == 'WINDOW')
with bpy.context.temp_override(area=area, region=region):
    c = bpy.context
    # Exercise the operator directly; only replace window-manager modal dispatch.
    ctx = SimpleNamespace(active_object=obj, mode=c.mode, region=c.region, region_data=c.region_data,
                          area=area, evaluated_depsgraph_get=c.evaluated_depsgraph_get,
                          window_manager=SimpleNamespace(modal_handler_add=lambda operator: None))
    dg = c.evaluated_depsgraph_get()
    world = obj.matrix_world @ obj.evaluated_get(dg).data.vertices[idx].co
    xy = location_3d_to_region_2d(region, c.region_data, world)
    state.radius = 10
    event = SimpleNamespace(type='LEFTMOUSE', value='PRESS', mouse_region_x=round(xy.x),
                            mouse_region_y=round(xy.y), shift=False, is_tablet=False)
    def stroke():
        reports = []
        tool = SimpleNamespace(report=lambda kind, msg: reports.append(msg))
        event.type, event.value = 'LEFTMOUSE', 'PRESS'
        result = op.invoke(tool, ctx, event)
        assert result == {'RUNNING_MODAL'}, reports
        event.type = 'INBETWEEN_MOUSEMOVE'
        assert op.modal(tool, ctx, event) == {'RUNNING_MODAL'}
        event.type, event.value = 'LEFTMOUSE', 'RELEASE'
        assert op.modal(tool, ctx, event) == {'FINISHED'}, reports
        key = skin.layer_key(state, skin.current_layer(state)) + "_" + str(state.influence)
        values = skin.read_values(mesh, key)
        assert values[idx] > .5 and np.count_nonzero(values) < len(values)//2
        assert obj["_skin_preview"] == key
        return tool.stroke

    assert bpy.ops.paint.skin_influence(bone="Branch.L") == {'FINISHED'}
    unpaired = stroke()
    assert unpaired.mirror_pair is None
    assert "Branch.R" not in obj.vertex_groups
    painted = unpaired.weights[unpaired.active][idx]
    np.testing.assert_allclose(skin.read_values(mesh, state.prefix + "_r" + str(state.influence))[idx], painted)
    movable = rig.pose.bones["Branch.L"]
    movable.location.z = .12
    c.view_layer.update()
    posed = obj.matrix_world @ obj.evaluated_get(dg).data.vertices[idx].co
    assert abs((posed - world).length - .12 * painted) < .001
    movable.location.z = 0
    c.view_layer.update()
    assert bpy.ops.paint.skin_layer_edit(action='ADD') == {'FINISHED'}
    assert bpy.ops.paint.skin_influence(bone="arm_L0_0_jnt") == {'FINISHED'}
    obj.modifiers.new("Body collision", 'COLLISION')
    c.view_layer.update()
    brush = stroke()
    assert brush.surface.direct
    opposite = obj.vertex_groups["arm_R0_0_jnt"].skin_channel
    assert int(brush.mirror_active) == opposite
    assert brush.weights[str(opposite)][brush.mirror_pair[idx]] > .5
    assert bpy.ops.paint.skin_layer_edit(action='ADD') == {'FINISHED'}
    sub = obj.modifiers.new("Preview", 'SUBSURF')
    c.view_layer.update()
    assert len(obj.evaluated_get(dg).data.vertices) > len(mesh.vertices)
    brush = stroke()
    assert not brush.surface.direct
    assert brush.weights[str(opposite)][brush.mirror_pair[idx]] > .5
    twin = obj.copy()
    c.collection.objects.link(twin)
    original_preview = obj["_skin_preview"]
    skin.unique_storage(twin)
    assert twin.skin_layers.prefix != state.prefix
    assert twin["_skin_preview"] == twin.skin_layers.prefix + original_preview[len(state.prefix):]
    assert obj["_skin_preview"] == original_preview
    bpy.data.objects.remove(twin, do_unlink=True)
    # A real change in the source vertex correspondence must still prevent painting.
    mesh.attributes[state.prefix].data[idx].value = 0
    assert skin.brush_error(obj)
# Three disconnected triangles at different depths under the same cursor.
with bpy.context.temp_override(area=area, region=region):
    from bpy_extras.view3d_utils import region_2d_to_location_3d, region_2d_to_vector_3d
    bpy.ops.object.mode_set(mode='OBJECT')
    rig.data.pose_position = 'REST'
    depth_mesh = bpy.data.meshes.new("Brush area test")
    shells = bpy.data.objects.new("Brush area test", depth_mesh)
    scene = bpy.context.scene
    scene.collection.objects.link(shells)
    shells.scale = (2, .65, 1.3)
    bpy.context.view_layer.update()
    view = bpy.context.region_data
    origin = Vector((0, 0, 0))
    mouse = location_3d_to_region_2d(region, view, origin)
    side = region_2d_to_location_3d(region, view, mouse + Vector((40, 0)), origin) - origin
    up = region_2d_to_location_3d(region, view, mouse + Vector((0, 40)), origin) - origin
    depth = region_2d_to_vector_3d(region, view, mouse) * side.length
    points = [shells.matrix_world.inverted() @ (origin + side*x + up*y + depth*z)
              for z in (0, .35, 2.) for x, y in ((-.2, -.2), (.2, -.2), (0, .2))]
    depth_mesh.from_pydata(points, [], [(0, 1, 2), (3, 4, 5), (6, 7, 8)])
    obj.select_set(False)
    bpy.context.view_layer.objects.active = shells
    shells.select_set(True)
    shells.modifiers.new("Bind", 'ARMATURE').object = rig
    bpy.ops.paint.skin_source()
    bpy.ops.object.mode_set(mode='WEIGHT_PAINT')
    state = shells.skin_layers
    state.radius = 40
    assert state.brush_area == 'SURFACE'
    depth_mesh.use_paint_mask_vertex = True
    for v in depth_mesh.vertices:
        v.select = v.index != 4
    key = skin.layer_key(state, skin.current_layer(state)) + "_" + str(state.influence)
    event = SimpleNamespace(mouse_region_x=round(mouse.x), mouse_region_y=round(mouse.y),
                            shift=False, is_tablet=False)
    for area_mode, expected in (('SURFACE', [0, 1, 2]), ('VOLUME', [0, 1, 2, 3, 5])):
        state.brush_area = area_mode
        bpy.context.view_layer.update()
        brush = skin.SkinBrush(shells, stroke=True)
        assert brush.dab(bpy.context, event)
        weights = skin.read_values(depth_mesh, key)
        assert np.flatnonzero(weights).tolist() == expected, (area_mode, weights)
        if area_mode == 'VOLUME':
            assert 0 < weights[3] < weights[0]
        brush.cancel()
        state.brush = 'HARD'
        state.strength, state.value = .025, .375
        event.is_tablet, event.pressure = True, .05
        for target in ('WEIGHT', 'MASK'):
            state.target = target
            field = key if target == 'WEIGHT' else skin.layer_key(state, skin.current_layer(state)) + "_mask"
            untouched = skin.read_values(depth_mesh, field).copy()
            hard = skin.SkinBrush(shells, stroke=True)
            for target_value in (.375, .375, 0.):
                state.value = target_value
                assert hard.dab(bpy.context, event)
                untouched[expected] = target_value
                np.testing.assert_array_equal(skin.read_values(depth_mesh, field), untouched)
            hard.cancel()
        state.brush, state.target = 'REPLACE', 'WEIGHT'
        state.value, state.strength, event.is_tablet = 1., 1., False

    from bl_operators.skin_layers_tools import PAINT_OT_skin_pick
    sample = SimpleNamespace(sample_weight=True, poll=lambda ctx: True, cancel=lambda ctx: None,
                             report=lambda kind, msg: None)
    click = SimpleNamespace(type='LEFTMOUSE', value='PRESS', mouse_x=region.x + round(mouse.x),
                            mouse_y=region.y + round(mouse.y))
    for value in (0., .375, 1.):
        if key in depth_mesh.attributes:
            depth_mesh.attributes.remove(depth_mesh.attributes[key])
        if value:
            skin.write_values(depth_mesh, key, np.full(len(points), value))
        c.view_layer.update()
        assert PAINT_OT_skin_pick.modal(sample, c, click) == {'FINISHED'}
        assert state.value == value

    # A tiny surface brush hits the middle of a coarse triangle between its vertices.
    state.brush_area, state.radius, state.value, state.brush = 'SURFACE', 1, 1., 'HARD'
    depth_mesh.use_paint_mask_vertex = False
    skin.write_values(depth_mesh, key, np.zeros(len(points)))
    c.view_layer.update()
    pen = skin.SkinBrush(shells, stroke=True)
    event.is_tablet, event.pressure = True, 0.
    assert not pen.event_dab(c, event)
    event.pressure = .8
    assert pen.event_dab(c, event)
    touched = np.flatnonzero(skin.read_values(depth_mesh, key))
    assert len(touched) == 1
    state.brush, event.is_tablet = 'SMOOTH', False
    mouse_brush = skin.SkinBrush(shells, stroke=True)
    assert mouse_brush.event_dab(c, event)
    assert 0.49 < skin.read_values(depth_mesh, key)[touched[0]] < 0.51
    assert not mouse_brush.event_dab(c, event)

def check_modifier_strokes():
    bpy.ops.object.mode_set(mode='OBJECT')
    data = bpy.data.meshes.new("Interleaved disconnected faces")
    # In-between values of the near face's source IDs can name vertices on the far face.
    data.from_pydata([(1, -1, 0), (4, -1, 0), (6, -1, 0), (3, -1, 0), (4, 1, 0), (1, 1, 0)],
                     [], [(0, 3, 5), (1, 2, 4)])
    target = bpy.data.objects.new("Layered modifier strokes", data)
    bpy.context.collection.objects.link(target)
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active = target
    target.select_set(True)
    target.modifiers.new("Bind", 'ARMATURE').object = rig
    assert bpy.ops.paint.skin_source() == {'FINISHED'}
    assert bpy.ops.paint.skin_layer_edit(action='ADD') == {'FINISHED'}
    bpy.ops.object.mode_set(mode='WEIGHT_PAINT')
    context = bpy.context
    layer = context.view_layer
    settings = target.skin_layers
    target.use_mesh_mirror_x = False
    settings.brush, settings.value, settings.strength = 'HARD', .625, 1.
    weight_key = skin.layer_key(settings, skin.current_layer(settings)) + "_" + str(settings.influence)
    orient = context.region_data.view_rotation.to_matrix().to_4x4()
    target.matrix_world = orient
    op_context = SimpleNamespace(active_object=target, mode=context.mode, region=context.region,
                                 region_data=context.region_data, area=context.area,
                                 evaluated_depsgraph_get=context.evaluated_depsgraph_get,
                                 window_manager=SimpleNamespace(modal_handler_add=lambda operator: None))

    def stroke_at(point, brush_area, radius, expected=None):
        settings.brush_area, settings.radius = brush_area, radius
        layer.update()
        xy = location_3d_to_region_2d(region, context.region_data, target.matrix_world @ Vector(point))
        event = SimpleNamespace(type='LEFTMOUSE', value='PRESS', mouse_region_x=round(xy.x),
                                mouse_region_y=round(xy.y), shift=False, is_tablet=False)
        reports = []
        tool = SimpleNamespace(report=lambda kind, message: reports.append(message))
        before = skin.read_values(data, weight_key).copy()
        assert op.invoke(tool, op_context, event) == {'RUNNING_MODAL'}, reports
        values = skin.read_values(data, weight_key)
        touched = set(np.flatnonzero(values != before))
        if expected is None:
            assert touched and touched <= {0, 3, 5}, (brush_area, touched)
        else:
            assert touched == expected, (brush_area, touched, expected)
        assert all(values[i] == .625 for i in touched)
        assert tool.stroke.nonzero_counts[tool.stroke.active] == np.count_nonzero(values)
        tool.stroke.cancel()
        np.testing.assert_array_equal(skin.read_values(data, weight_key), before)

    mirror = target.modifiers.new("Unapplied mirror", 'MIRROR')
    for brush_area in ('SURFACE', 'VOLUME'):
        stroke_at((-1.05, -.95, 0), brush_area, 15, {0})
    target.modifiers.remove(mirror)

    solid = target.modifiers.new("Cloth thickness", 'SOLIDIFY')
    solid.thickness, solid.offset = .5, 1.
    for brush_area in ('SURFACE', 'VOLUME'):
        stroke_at((1.05, -.95, .5), brush_area, 14, {0})
    # Aim at the rim from the side, where ray_cast on the final object may return no source face.
    target.matrix_world = orient @ Matrix.Rotation(np.radians(65), 4, 'Y')
    stroke_at((1., -.95, .25), 'SURFACE', 20, {0})
    target.matrix_world = orient
    solid.thickness = .025
    # Both displayed copies fall within the volume. Only one source changes.
    stroke_at((1.05, -.95, .025), 'VOLUME', 15, {0})
    target.modifiers.remove(solid)

    sub = target.modifiers.new("Subdivided source", 'SUBSURF')
    sub.subdivision_type, sub.levels = 'SIMPLE', 2
    stroke_at((1.53, -.48, 0), 'SURFACE', 2)
    target.modifiers.remove(sub)

    mod = target.modifiers.new("Reordered points", 'NODES')
    nt = bpy.data.node_groups.new("Brush mapping test", 'GeometryNodeTree')
    nt.interface.new_socket(name="Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    nt.interface.new_socket(name="Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    src = nt.nodes.new('NodeGroupInput')
    out = nt.nodes.new('NodeGroupOutput')
    sort = nt.nodes.new('GeometryNodeSortElements')
    sort.domain = 'POINT'
    negate = nt.nodes.new('ShaderNodeMath')
    negate.operation = 'MULTIPLY'
    negate.inputs[1].default_value = -1
    nt.links.new(nt.nodes.new('GeometryNodeInputIndex').outputs[0], negate.inputs[0])
    nt.links.new(negate.outputs[0], sort.inputs['Sort Weight'])
    nt.links.new(src.outputs['Geometry'], sort.inputs['Geometry'])
    nt.links.new(sort.outputs['Geometry'], out.inputs['Geometry'])
    mod.node_group = nt
    layer.update()
    ev = target.evaluated_get(context.evaluated_depsgraph_get()).data
    assert [v.value for v in ev.attributes[settings.prefix].data] == [6, 5, 4, 3, 2, 1]
    for brush_area in ('SURFACE', 'VOLUME'):
        stroke_at((1.05, -.95, 0), brush_area, 15, {0})

    join = nt.nodes.new('GeometryNodeJoinGeometry')
    cube = nt.nodes.new('GeometryNodeMeshCube')
    nt.links.new(sort.outputs['Geometry'], join.inputs['Geometry'])
    nt.links.new(cube.outputs['Mesh'], join.inputs['Geometry'])
    nt.links.new(join.outputs['Geometry'], out.inputs['Geometry'])
    for brush_area in ('SURFACE', 'VOLUME'):
        stroke_at((1.05, -.95, 0), brush_area, 15, {0})
        # Generated mesh without a source must never redirect its brush hit onto vertex zero.
        stroke_at((-.25, -.25, .5), brush_area, 10, set())
    # Joining geometry may discard native original indices after subdivision. An interpolated
    # integer layer marker can then look like a perfectly valid ID on the other source triangle.
    sub = target.modifiers.new("Subdivide before joining", 'SUBSURF')
    sub.subdivision_type, sub.levels = 'SIMPLE', 2
    target.modifiers.move(target.modifiers.find(sub.name), target.modifiers.find(mod.name))
    stroke_at((1.53, -.48, 0), 'SURFACE', 2)
    remove_id = nt.nodes.new('GeometryNodeRemoveAttribute')
    remove_id.inputs['Name'].default_value = settings.prefix + ".source_vert"
    nt.links.new(join.outputs['Geometry'], remove_id.inputs['Geometry'])
    nt.links.new(remove_id.outputs['Geometry'], out.inputs['Geometry'])
    stroke_at((1.53, -.48, 0), 'SURFACE', 2)
    stroke_at((-.25, -.25, .5), 'SURFACE', 2, set())


with bpy.context.temp_override(area=area, region=region):
    check_modifier_strokes()
print("XBone brush passed: sampled source weights, modifier-generated surfaces, subdivision, masks and mirrors")
