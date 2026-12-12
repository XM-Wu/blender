# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import os
import tempfile

import bpy
import numpy as np

from bl_operators import skin_layers as skin
from bl_operators.skin_layers_tools import mirror_geometry


def setup_mesh(geometry=None, *, layered=True):
    bpy.ops.object.armature_add()
    rig = bpy.context.object
    bpy.ops.object.mode_set(mode='EDIT')
    left = rig.data.edit_bones[0]
    left.name, left.head, left.tail = "Arm.L", (1, 0, 0), (1, 1, 0)
    right = rig.data.edit_bones.new("Arm.R")
    right.head, right.tail = (-1, 0, 0), (-1, 1, 0)
    bpy.ops.object.mode_set(mode='OBJECT')
    mesh = bpy.data.meshes.new("Skin V2")
    mesh.from_pydata(*(geometry or ([(1, 0, 0), (-1, 0, 0), (0, 1, 0)], [], [(0, 1, 2)])))
    obj = bpy.data.objects.new("Skin V2", mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    rig.select_set(False)
    obj.modifiers.new("Rig", 'ARMATURE').object = rig
    obj.vertex_groups.new(name="Arm.L").add(range(len(mesh.vertices)), 1, 'REPLACE')
    if layered:
        assert bpy.ops.paint.skin_source() == {'FINISHED'}
    return obj, rig


def check_native_bone_layers():
    obj, rig = setup_mesh(layered=False)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.mode_set(mode='EDIT')
    for name in ("Spine", "leg_L0_jnt", "leg_R0_jnt", "Solo.R", "Control"):
        bone = rig.data.edit_bones.new(name)
        bone.tail = (0, 1, 0)
        bone.use_deform = name != "Control"
    bpy.ops.object.mode_set(mode='OBJECT')
    bpy.context.view_layer.objects.active = obj
    obj.vertex_groups["Arm.L"].remove([0, 1, 2])
    convert = bpy.ops.paint.skin_convert_native
    assert convert() == {'CANCELLED'} and not obj.skin_layers.prefix

    native = {"Arm.L": [.8, .2, 0], "Arm.R": [.6, 0, .1], "Spine": [.6, .1, 0],
              "leg_L0_jnt": [0, .2, 0], "leg_R0_jnt": [0, 0, .3], "Solo.R": [0, 0, .4]}
    for name, values in {**native, "Control": [1, 1, 1], "Cloth": [1, 1, 1]}.items():
        group = obj.vertex_groups.get(name) or obj.vertex_groups.new(name=name)
        for i, value in enumerate(values):
            group.add([i], value, 'REPLACE')
    assert convert() == {'FINISHED'}
    state = obj.skin_layers
    assert "_skin_source" in obj and not convert.poll()
    assert len(state.layers) == 4
    for names in (("Arm.L", "Arm.R"), ("Spine",), ("leg_L0_jnt", "leg_R0_jnt"), ("Solo.R",)):
        layer = state.layers[" / ".join(names)]
        assert skin.used_channels(obj, layer) == {obj.vertex_groups[name].skin_channel for name in names}
        for name in names:
            channel = str(obj.vertex_groups[name].skin_channel)
            np.testing.assert_allclose(skin.read_values(obj.data, skin.layer_key(state, layer) + "_" + channel),
                                       native[name])
            np.testing.assert_allclose(skin.read_values(obj.data, state.prefix + "_r" + channel),
                                       native[name] / np.maximum(1, np.sum(list(native.values()), axis=0)), atol=1e-6)
    assert bpy.ops.paint.skin_toggle_influence(bone='Spine') == {'FINISHED'}
    bpy.ops.paint.skin_source(layered=False)
    obj.vertex_groups['Spine'].add([1], .4, 'REPLACE')
    assert convert() == {'FINISHED'} and len(state.layers) == 4 and "_skin_muted" not in obj
    np.testing.assert_allclose(skin.read_values(obj.data, state.prefix + "_r" + str(obj.vertex_groups['Spine'].skin_channel)),
                               [.3, .4, 0], atol=1e-6)


def run():
    obj, rig = setup_mesh()
    state = obj.skin_layers
    edit = bpy.ops.paint.skin_layer_edit
    pick = bpy.ops.paint.skin_influence
    flood = bpy.ops.paint.skin_flood

    def layer():
        return skin.current_layer(state)

    def select(key):
        state.index = skin.layer_index(state, key)

    def result(name):
        return skin.read_values(obj.data, state.prefix + "_r" + str(obj.vertex_groups[name].skin_channel))

    edit(action='ADD')
    pick(bone='Arm.R')
    right = state.influence
    left = obj.vertex_groups['Arm.L'].skin_channel
    assert rig.data.bones.active.name == 'Arm.R' and rig.pose.bones['Arm.R'].select
    assert bpy.context.active_object == obj
    state.value, state.strength = 1, 1
    # Maya 2027 ngSkinTools: a partially painted upper layer transmits its remainder.
    skin.SkinBrush(obj).paint(np.array([0, 1, 2]), np.array([0., .5, 1.]), 'REPLACE')
    for compose in (False, True):
        if compose:
            skin.composite(obj)
        np.testing.assert_allclose(result('Arm.L'), [1, .5, 0])
        np.testing.assert_allclose(result('Arm.R'), [0, .5, 1])
    # A and B sum to .4 on top. The other .6 comes from A in the base.
    prefix = skin.layer_key(state, layer()) + "_"
    skin.write_values(obj.data, prefix + str(left), [.1, .1, .1])
    skin.write_values(obj.data, prefix + str(right), [.3, .3, .3])
    skin.composite(obj)
    np.testing.assert_allclose(result('Arm.L'), .7)
    np.testing.assert_allclose(result('Arm.R'), .3)
    flood()
    assert skin.used_channels(obj, layer()) == {right}
    painted = layer().key
    edit(action='GROUP')
    group = layer().key
    select(painted)
    bpy.ops.paint.skin_reparent(parent_key=group)
    select(group)
    edit(action='CHILD')
    child = layer().key
    assert len(skin.children(state, group)) == 2
    pick(bone='Arm.L')
    state.value = 0.5
    flood()
    select(group)
    layer().opacity = 0.5
    np.testing.assert_allclose(result('Arm.L'), .75)
    np.testing.assert_allclose(result('Arm.R'), .25)
    assert skin.used_channels(obj, layer()) == {right, left}
    state.value = 0.5
    flood()  # The group brush writes its shared mask.
    np.testing.assert_allclose(result('Arm.L'), .875)
    np.testing.assert_allclose(result('Arm.R'), .125)
    select(child)
    state.value = 0
    flood()
    assert not skin.used_channels(obj, layer())
    np.testing.assert_allclose(result('Arm.R'), 0.25)
    select(group)
    assert skin.used_channels(obj, layer()) == {right}
    edit(action='DUPLICATE')
    duplicate = layer().key
    assert len(skin.children(state, duplicate)) == 2
    edit(action='DELETE')
    assert duplicate not in [v.parent_key for v in state.layers]
    select(child)
    edit(action='CHILD')
    state.value = 0.5
    flood()
    expected = result('Arm.L').copy()
    # Full recomposition must agree with the stroke's cached traversal.
    skin.composite(obj)
    np.testing.assert_allclose(result('Arm.L'), expected)
    select(group)
    edit(action='MERGE')
    assert len(state.layers) == 1
    np.testing.assert_allclose(result('Arm.L'), expected)

    edit(action='ADD')
    state.value = 1
    obj.data.use_paint_mask_vertex = True
    for v in obj.data.vertices:
        v.select = v.index == 0
    pick(bone='Arm.L')
    flood()
    obj.data.use_paint_mask_vertex = False
    assert list(mirror_geometry(obj.data)[1]) == [1, 0, 2]
    assert bpy.ops.paint.skin_mirror(direction='POSITIVE') == {'FINISHED'}
    prefix = skin.layer_key(state, layer()) + "_"
    np.testing.assert_allclose(skin.read_values(obj.data, prefix + str(right)), [0, 1, 0])
    # The header X switch applies to strokes only. Manual mirroring also works with X off.
    obj.use_mesh_mirror_x = True
    assert skin.SkinBrush(obj, stroke=True).mirror_pair is not None
    assert skin.SkinBrush(obj).mirror_pair is None
    obj.use_mesh_mirror_x = False
    assert skin.SkinBrush(obj, stroke=True).mirror_pair is None

    # An existing destination distribution demonstrates the difference between the two scopes.
    # Current Bone keeps unrelated weights when there is room and only reduces overflow.
    lw, rw = prefix + str(left), prefix + str(right)
    skin.write_values(obj.data, lw, [0.4, 0.3, 0.2])
    skin.write_values(obj.data, rw, [0.1, 0.05, 0.2])
    skin.composite(obj)
    assert bpy.ops.paint.skin_mirror(scope='CURRENT', direction='NEGATIVE') == {'FINISHED'}
    np.testing.assert_allclose(skin.read_values(obj.data, rw), [0.3, 0.4, 0.2])
    np.testing.assert_allclose(skin.read_values(obj.data, lw), [0.4, 0.3, 0.2])
    pick(bone='Arm.R')
    skin.write_values(obj.data, rw, [0.7, 0.6, 0.2])
    assert bpy.ops.paint.skin_mirror(scope='CURRENT') == {'FINISHED'}
    np.testing.assert_allclose(skin.read_values(obj.data, lw), [0.6/1.3, 0.7/1.3, 0.2])
    np.testing.assert_allclose(skin.read_values(obj.data, rw), [0.7/1.3, 0.6/1.3, 0.2])
    assert bpy.ops.paint.skin_mirror(scope='ALL', direction='NEGATIVE') == {'FINISHED'}
    np.testing.assert_allclose(skin.read_values(obj.data, rw), [0.7/1.3, 0.6/1.3, 0.2])
    pick(bone='Arm.L')
    state.target = 'MASK'
    state.value = 0.35
    skin.SkinBrush(obj).paint([0], 1, 'REPLACE')
    bpy.ops.paint.skin_mirror(direction='POSITIVE')
    np.testing.assert_allclose(skin.read_values(obj.data, prefix + "mask"), [0.35, 0.35, 1])
    state.target = 'WEIGHT'
    assert bpy.ops.paint.skin_closest(scope='ALL') == {'FINISHED'}
    assert skin.read_values(obj.data, prefix + str(right))[1] == 1
    assert skin.read_values(obj.data, prefix + str(left))[0] == 1
    rig.pose.bones['Arm.L'].rotation_mode = 'XYZ'
    rig.pose.bones['Arm.L'].rotation_euler.z = 0.6
    from bl_ui.space_weight_layers import VIEW3D_PT_weight_paint_rig
    bpy.ops.object.mode_set(mode='WEIGHT_PAINT')
    assert VIEW3D_PT_weight_paint_rig.poll(bpy.context)
    rig.data.pose_position = 'REST'  # An existing V2 file can have rest preview enabled.
    assert bpy.ops.paint.skin_rest_pose() == {'FINISHED'}
    assert rig.data.pose_position == 'POSE'
    np.testing.assert_allclose(rig.pose.bones['Arm.L'].matrix_basis, np.eye(4), atol=1e-6)
    source = (state.index, state.influence, state.target, state.display, obj["_skin_source"])

    # Two meshes can share a rig. The return target must survive renaming and a file reload.
    sibling = obj.copy()
    bpy.context.collection.objects.link(sibling)
    assert bpy.ops.paint.skin_switch_pose() == {'FINISHED'}
    assert bpy.context.mode == 'POSE' and bpy.context.active_object == rig
    assert not VIEW3D_PT_weight_paint_rig.poll(bpy.context)
    # Reset from the Pose header with just one bone selected and the other hidden.
    left_pose, right_pose = (rig.pose.bones[n] for n in ('Arm.L', 'Arm.R'))
    left_pose.select, right_pose.select = True, False
    rig.data.bones.active = left_pose.bone
    right_pose.hide = True
    left_pose.location.x = .25
    right_pose.rotation_mode = 'XYZ'
    right_pose.rotation_euler.y = .75
    right_pose.scale = (1.2, .8, 1.1)
    assert bpy.ops.paint.skin_rest_pose() == {'FINISHED'}
    assert bpy.context.mode == 'POSE' and bpy.context.active_pose_bone == left_pose
    assert right_pose.hide and not right_pose.select
    for bone in (left_pose, right_pose):
        np.testing.assert_allclose(bone.matrix_basis, np.eye(4), atol=1e-6)
    right_pose.hide = False
    rig.pose.bones['Arm.L'].rotation_euler.z = 0.4
    obj.name = "Renamed Skin V2"
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "posing.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.data.objects["Renamed Skin V2"]
        rig = skin.rig_modifier(obj).object
        state = obj.skin_layers
        assert bpy.ops.paint.skin_switch_pose() == {'FINISHED'}
        assert bpy.context.active_object == obj and bpy.context.mode == 'PAINT_WEIGHT'
        assert source == (state.index, state.influence, state.target, state.display, obj["_skin_source"])
        np.testing.assert_allclose(rig.pose.bones['Arm.L'].rotation_euler.z, 0.4)
    obj.name = "Skin V2"
    bpy.ops.paint.skin_source(layered=False)
    assert bpy.ops.paint.native_weight_mask_toggle.poll()
    assert bpy.ops.paint.native_weight_mask_toggle(target='FACE') == {'FINISHED'}
    assert obj.data.use_paint_mask
    bpy.ops.paint.native_weight_mask_toggle(target='FACE')
    assert bpy.ops.paint.skin_switch_pose() == {'FINISHED'}
    assert bpy.ops.paint.skin_switch_pose() == {'FINISHED'}
    assert bpy.context.active_object == obj and "_skin_source" not in obj
    bpy.ops.paint.skin_source()
    assert not bpy.ops.paint.native_weight_mask_toggle.poll()
    edit(action='CHILD')
    leaf, parent = layer().key, layer().parent_key
    assert bpy.ops.paint.skin_reparent(parent_key="") == {'FINISHED'}
    assert layer().parent_key == ""
    assert bpy.ops.paint.skin_reparent(parent_key=parent) == {'FINISHED'}
    assert layer().key == leaf
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "nested.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        state = bpy.data.objects["Skin V2"].skin_layers
        assert skin.current_layer(state).parent_key
        assert len(skin.children(state, skin.current_layer(state).parent_key)) == 1
    print("PASS nested masks, grouped incremental strokes, influence membership, merge, mirror, closest joint, rest pose and reload")


def check_bone_weight_tools():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, rig = setup_mesh()
    state = obj.skin_layers
    ops = bpy.ops.paint
    edit = ops.skin_bone_weights
    current = lambda: skin.layer_key(state, skin.current_layer(state)) + "_"
    ops.skin_layer_edit(action='ADD')
    ops.skin_influence(bone="Arm.R")
    right = state.influence
    raw = np.array([.2, .5, .8], dtype=np.float32)
    skin.write_values(obj.data, current() + str(right), raw)
    skin.composite(obj)
    rig.pose.bones["Arm.R"].location.x = 1

    def x():
        bpy.context.view_layer.update()
        return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices[0].co.x

    assert abs(x() - 1.2) < 1e-5
    assert ops.skin_toggle_influence(bone="Arm.R") == {'FINISHED'}
    assert abs(x() - 1) < 1e-5
    np.testing.assert_array_equal(skin.read_values(obj.data, current() + str(right)), raw)
    assert edit(action='COPY') == {'FINISHED'}
    ops.skin_influence(bone="Arm.L")
    left = state.influence
    assert edit(action='PASTE') == {'FINISHED'}
    np.testing.assert_array_equal(skin.read_values(obj.data, current() + str(left)), raw)
    state.value = 1
    skin.SkinBrush(obj).paint([0], 1., 'REPLACE')
    assert right in skin.used_channels(obj, skin.current_layer(state))
    np.testing.assert_array_equal(skin.read_values(obj.data, current() + str(right)), raw)
    assert abs(x() - 1) < 1e-5
    assert edit(action='DELETE') == {'FINISHED'}
    assert current() + str(left) not in obj.data.attributes
    np.testing.assert_array_equal(skin.read_values(obj.data, skin.layer_key(state, state.layers[0]) + "_" + str(left)), 1)
    assert ops.skin_toggle_influence(bone="Arm.R") == {'FINISHED'}
    assert abs(x() - 1.2) < 1e-5
    ops.skin_influence(bone="Arm.R")
    assert edit(action='DELETE') == {'FINISHED'}
    assert abs(x() - 1) < 1e-5
    ops.skin_layer_edit(action='ADD')
    assert edit(action='PASTE') == {'FINISHED'}
    np.testing.assert_array_equal(skin.read_values(obj.data, current() + str(right)), raw)
    assert abs(x() - 1.2) < 1e-5
    assert ops.skin_toggle_influence(bone="Arm.R") == {'FINISHED'}
    name = obj.name
    with tempfile.TemporaryDirectory() as temp:
        path = os.path.join(temp, "muted.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.data.objects[name]
        assert skin.muted_channels(obj) == {right} and abs(x() - 1) < 1e-5
        assert ops.skin_toggle_influence(bone="Arm.R") == {'FINISHED'} and abs(x() - 1.2) < 1e-5


def check_ng_layer_mix():
    """Reference vectors from Maya 2027 ngSkinTools, read back from its skinCluster."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, rig = setup_mesh()
    state = obj.skin_layers
    left = obj.vertex_groups["Arm.L"].skin_channel
    bpy.ops.paint.skin_influence(bone="Arm.R")
    right = state.influence
    base = state.layers[0]
    group = skin.add_layer(obj, "Folder", group=True)
    top = skin.add_layer(obj, "Top", parent=group.key)
    key = skin.layer_key(state, top) + "_"
    rig.pose.bones["Arm.R"].location.x = 1
    ids = np.arange(3)

    def read_result():
        return skin.read_values(obj.data, state.prefix + "_r" + str(right))

    # A unit translation measures the actual contribution of R at each vertex.
    def check(expected):
        np.testing.assert_allclose(read_result(), expected, atol=1e-7)
        for dq in (False, True):
            obj.modifiers[0].use_deform_preserve_volume = dq
            bpy.context.view_layer.update()
            posed = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
            displacement = [p.co.x - v.co.x for p, v in zip(posed.vertices, obj.data.vertices)]
            np.testing.assert_allclose(displacement, expected, atol=3e-7)

    amounts = np.array([0, .005, .2], dtype=np.float32)
    state.value = 1
    skin.SkinBrush(obj).paint(ids, amounts, 'REPLACE')
    check(amounts)
    skin.composite(obj)
    check(amounts)
    # Painting a different bone can reduce an existing influence, but only
    # by the amount required to fit into the remaining layer capacity.
    state.influence = left
    state.value = .95
    skin.SkinBrush(obj).paint(ids, 1., 'REPLACE')
    check(np.minimum(amounts, .05))
    np.testing.assert_allclose(skin.read_values(obj.data, key + str(left)), .95)
    state.value = 0
    skin.SkinBrush(obj).paint(ids, 1., 'REPLACE')
    check(np.minimum(amounts, .05))
    skin.write_values(obj.data, key + str(right), amounts)
    skin.composite(obj)
    top.opacity = .4
    skin.write_values(obj.data, key + "mask", np.full(3, .5))
    skin.composite(obj)
    check(amounts * .2)
    skin.write_values(obj.data, skin.layer_key(state, group) + "_mask", np.full(3, .5))
    group.opacity = .6
    check(amounts * .06)
    base.enabled = False
    check(amounts * .06)
    np.testing.assert_array_equal(skin.read_values(obj.data, state.prefix + "_r" + str(left)), 0)
    group.enabled = False
    check(0)
    # A pre-change file can contain stale full-coverage results. Reload must
    # recompute them from the authored layers even outside Weight Paint Mode.
    group.enabled = True
    obj["_skin_mix_version"] = 2
    skin.write_values(obj.data, state.prefix + "_r" + str(right), np.ones(3))
    name = obj.name
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, "legacy.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.data.objects[name]
        state = obj.skin_layers
        assert obj["_skin_mix_version"] == 3
        check(amounts * .06)


def check_weight_edge_filters():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, _ = setup_mesh(([(x, 0, 0) for x in (0, 1, 2, 3, 1, 2, 2)], [(0, 1), (1, 2), (2, 3), (4, 5)], []))
    bpy.ops.paint.skin_layer_edit(action='ADD')
    bpy.ops.paint.skin_influence(bone="Arm.R")
    state = obj.skin_layers
    prefix = skin.layer_key(state, skin.current_layer(state)) + "_"
    channel = prefix + str(state.influence)
    other = prefix + str(obj.vertex_groups["Arm.L"].skin_channel)
    start = [0, 1, 1, 0, .25, .25, .375]
    cases = (('BLUR', [.5, .75, .75, .5]), ('GROW', [1, 1, 1, 1]), ('SHRINK', [0, 0, 0, 0]))
    for mode, expected in cases:
        skin.write_values(obj.data, channel, start)
        skin.write_values(obj.data, other, [.6, 0, 0, .6, 0, 0, 0])
        skin.composite(obj)
        assert bpy.ops.paint.skin_weight_edge(mode=mode) == {'FINISHED'}
        np.testing.assert_allclose(skin.read_values(obj.data, channel), expected + start[4:])
        if mode == 'GROW':
            np.testing.assert_allclose(skin.read_values(obj.data, other), 0)
    state.target = 'MASK'
    skin.write_values(obj.data, prefix + "mask", [1, 0, 0, 0, 0, 0, 0])
    obj.data.use_paint_mask_vertex = True
    for v in obj.data.vertices:
        v.select = v.index in (1, 2)
    assert bpy.ops.paint.skin_weight_edge(mode='GROW', steps=3) == {'FINISHED'}
    np.testing.assert_array_equal(skin.read_values(obj.data, prefix + "mask"), [1, 1, 1, 0, 0, 0, 0])
    saved_layer = skin.read_values(obj.data, channel).copy()
    assert bpy.ops.paint.skin_source(layered=False) == {'FINISHED'}
    group = obj.vertex_groups["Arm.R"]
    obj.vertex_groups.active_index = group.index
    for index, weight in enumerate(start):
        group.add([index], weight, 'REPLACE')
    assert bpy.ops.paint.skin_weight_edge(mode='BLUR') == {'FINISHED'}
    weights = skin.native_weights(obj, {group.index: group.name})
    np.testing.assert_allclose(weights[group.name], [0, .75, .75, 0] + start[4:])
    obj.data.use_paint_mask_vertex = False
    for mode, expected in cases:
        for index, weight in enumerate(start):
            group.add([index], weight, 'REPLACE')
        assert bpy.ops.paint.skin_weight_edge(mode=mode) == {'FINISHED'}
        weights = skin.native_weights(obj, {group.index: group.name})
        np.testing.assert_allclose(weights[group.name], expected + start[4:])
    np.testing.assert_array_equal(skin.read_values(obj.data, channel), saved_layer)
    group.lock_weight = True
    assert not bpy.ops.paint.skin_weight_edge.poll()


def check_cross_seam_mirroring():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, _ = setup_mesh(([(x, 0, 0) for x in (-1, -.5, 0, .5, 1)], [], []))
    state = obj.skin_layers
    bpy.ops.paint.skin_layer_edit(action='ADD')
    bpy.ops.paint.skin_influence(bone='Arm.R')
    prefix = skin.layer_key(state, skin.current_layer(state)) + "_"
    keys = [prefix + str(obj.vertex_groups[n].skin_channel) for n in ("Arm.L", "Arm.R")]
    original = [[.35, 0, .15, .6, .5], [.4, .7, .45, .2, 0]]
    # Reference results from ngSkinTools in Maya 2027, for the same object-space positions.
    for direction, width, expected in (
            ('POSITIVE', .1, [[0, .2, .3, .6, .5], [.5, .6, .3, .2, 0]]),
            ('NEGATIVE', .1, [[.35, 0, .3, .7, .4], [.4, .7, .3, 0, .35]]),
            ('POSITIVE', 10, [[.105, .12, .3, .64, .47], [.47, .64, .3, .12, .105]]),
            ('FLIP', .1, [[0, .2, .45, .7, .4], [.5, .6, .15, 0, .35]])):
        for key, values in zip(keys, original):
            skin.write_values(obj.data, key, values)
        skin.composite(obj)
        for i in range(2):
            assert bpy.ops.paint.skin_mirror(scope='ALL', direction=direction, seam_width=width) == {'FINISHED'}
            result = original if direction == 'FLIP' and i else expected
            for key, values in zip(keys, result):
                np.testing.assert_allclose(skin.read_values(obj.data, key), values, atol=1e-7)

    # A group contributes its mask, a selected paint layer its weights.
    paint_key = skin.current_layer(state).key
    bpy.ops.paint.skin_layer_edit(action='GROUP')
    group = skin.current_layer(state)
    mask_key = skin.layer_key(state, group) + "_mask"
    for item in state.layers:
        item.selected = item.key in {paint_key, group.key}
    state.target = 'WEIGHT'
    skin.write_values(obj.data, mask_key, [.1, .2, .3, .4, .5])
    for key, values in zip(keys, original):
        skin.write_values(obj.data, key, values)
    assert bpy.ops.paint.skin_mirror(scope='ALL', direction='FLIP') == {'FINISHED'}
    np.testing.assert_allclose(skin.read_values(obj.data, mask_key), [.5, .4, .3, .2, .1])
    for key, values in zip(keys, reversed(original)):
        np.testing.assert_allclose(skin.read_values(obj.data, key), values[::-1])


def check_ng_group_file():
    """Round-trip an actual Maya 2027 export with per-vertex masks and dormant parent weights."""
    import json
    from pathlib import Path
    from bl_operators import skin_layers_io as io

    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, rig = setup_mesh(([(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)], [], [(0, 1, 2), (2, 1, 3)]))
    bpy.context.view_layer.objects.active = rig
    rig.data.bones["Arm.L"].name = "J0"
    rig.data.bones["Arm.R"].name = "J1"
    bpy.ops.object.mode_set(mode='EDIT')
    joint = rig.data.edit_bones.new("J2")
    joint.head, joint.tail = (0, 0, 0), (0, 1, 0)
    bpy.ops.object.mode_set(mode='OBJECT')
    bpy.context.view_layer.objects.active = obj
    state = obj.skin_layers

    def load(data):
        plan = io.plan_import(data, obj, 'vertexId', 1, None)
        io.append_layers(bpy.context, obj, plan, replace=True)

    def results():
        return np.column_stack([skin.read_values(obj.data, state.prefix + "_r" + str(obj.vertex_groups[name].skin_channel))
                                for name in ("J0", "J1", "J2")])

    expected = [[.3075, .6025, .09], [.45, .46, .09], [.6, .4, 0], [.555, .445, 0]]
    load(json.loads(Path(__file__).with_name("skin_ngst2_groups.json").read_text()))
    np.testing.assert_allclose(results(), expected, atol=1e-7)
    load(io.export_data(obj, 1))
    np.testing.assert_allclose(results(), expected, atol=1e-7)
    state.index = state.layers.find("newchild")
    assert bpy.ops.paint.skin_reparent(parent_key="") == {'FINISHED'}
    assert not state.layers["painted"].is_group
    np.testing.assert_allclose(results(), [[.107625, .470875, .4215], [.1575, .421, .4215],
                                           [.21, .4, .39], [.19425, .41575, .39]], atol=1e-7)
    # Editing a deeply nested child must recompute the available capacity in all
    # higher siblings at the touched vertices, including siblings outside the group.
    state.index = state.layers.find("child2")
    bpy.ops.paint.skin_influence(bone="J2")
    for amount in (.005, .9, 0):
        state.value = amount
        skin.SkinBrush(obj).paint(np.array([0, 2]), 1, 'HARD')
        incremental = results()
        skin.composite(obj)
        np.testing.assert_allclose(results(), incremental, atol=1e-7)
    # A merge above a populated base preserves its contribution as well.
    state.index = state.layers.find("newchild")
    before = results()
    assert bpy.ops.paint.skin_layer_edit(action='MERGE') == {'FINISHED'}
    np.testing.assert_allclose(results(), before, atol=1e-7)


def check_layer_drag():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, _ = setup_mesh()
    state = obj.skin_layers
    base = skin.current_layer(state).key
    a = skin.add_layer(obj, "Same name").key
    b = skin.add_layer(obj, "Same name").key
    folder = skin.add_layer(obj, "Folder", group=True).key
    child = skin.add_layer(obj, "Child", parent=folder).key
    target = skin.add_layer(obj, "Destination", group=True).key
    def item(key):
        return state.layers[skin.layer_index(state, key)]
    def order(parent):
        return [l.key for l in reversed(skin.children(state, parent))]
    for key in (a, folder, child):
        item(key).selected = True
    state.index = skin.layer_index(state, a)
    move = bpy.ops.paint.skin_layer_drop
    assert move(source=a, target=child, position='INTO') == {'CANCELLED'}
    assert move(source=a, target=target, position='INTO') == {'FINISHED'}
    assert order(target) == [folder, a] and order(folder) == [child]
    assert skin.current_layer(state).key == a
    assert bpy.ops.paint.skin_reparent(parent_key="") == {'FINISHED'}
    assert order("")[:2] == [folder, a] and item(child).parent_key == folder
    assert move(source=a, target=base, position='BELOW') == {'FINISHED'}
    assert order("") == [target, b, base, folder, a]
    assert move(source=b, target=folder, position='ABOVE') == {'FINISHED'}
    assert order("") == [target, base, b, folder, a] and skin.current_layer(state).key == b
    assert [l.key for l in state.layers if l.selected] == [b]


def check_coincident_mirror_vertices():
    mesh = bpy.data.meshes.new("Split mirror seams")
    # Two strips share the same position, but have different neighbors. The right side
    # deliberately has a different vertex order. The isolated duplicates have no evidence.
    mesh.from_pydata([(1,0,0), (1,0,0), (1,1,0), (1,2,0),
                      (-1,0,0), (-1,0,0), (-1,1,0), (-1,2,0),
                      (2,0,0), (2,0,0), (-2,0,0), (-2,0,0), (0,0,0), (0,0,0)],
                     [(0,2), (1,3), (4,7), (5,6)], [])
    _, pairs = mirror_geometry(mesh)
    assert list(pairs) == [5,4,6,7,1,0,2,3,-1,-1,-1,-1,12,13]
    assert mirror_geometry(mesh)[1] is pairs
    # Rewire the coincident strips without changing any vertex coordinates or counts.
    mesh.edges[0].vertices = (0, 3)
    mesh.edges[1].vertices = (1, 2)
    assert list(mirror_geometry(mesh)[1][:2]) == [4, 5]
    mesh.vertices[2].co.y = 1.5
    assert mirror_geometry(mesh)[1][2] == -1
    bpy.data.meshes.remove(mesh)


if __name__ == "__main__":
    check_coincident_mirror_vertices()
    run()
    check_bone_weight_tools()
    check_ng_layer_mix()
    check_weight_edge_filters()
    check_ng_group_file()
    check_cross_seam_mirroring()
    check_layer_drag()
    check_native_bone_layers()
