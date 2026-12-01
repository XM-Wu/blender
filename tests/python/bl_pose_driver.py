# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise the editor, native driver graph and save/reload using a temporary rig."""

import math
from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
from mathutils import Quaternion
import pose_driver as pd


def make_test_rig():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_plane_add()
    skin = bpy.context.object
    skin.shape_key_add(name="Basis")
    shape = skin.shape_key_add(name="FrontRaise")
    shape.value = 0.
    bpy.ops.object.armature_add(enter_editmode=True)
    rig = bpy.context.object
    bones = rig.data.edit_bones
    parent = bones.active
    parent.name = "Chest"
    for name in ("UpperArm.R", "Deltoid.R"):
        bone = bones.new(name)
        bone.head, bone.tail, bone.parent = parent.tail, parent.tail + (parent.tail - parent.head), parent
        parent = bone
    bpy.ops.object.mode_set(mode='POSE')
    bpy.ops.pose.select_all(action='DESELECT')
    source, support = (rig.pose.bones[n] for n in ("UpperArm.R", "Deltoid.R"))
    source.select = True
    rig.data.bones.active = source.bone
    scene = bpy.context.scene
    scene.pose_driver_rig = rig
    edit = bpy.ops.pose_driver.edit
    assert edit(action='NEW') == {'FINISHED'}
    setup = pd.active_setup(rig)
    setup.reference, setup.angle_radius = "Chest", math.radians(140)
    setup.pick_mesh, setup.pick_key = skin, shape.name
    assert edit(action='OUTPUT') == {'FINISHED'}
    setup.output_kind, setup.pick_bone = 'BONE', support.name
    assert edit(action='OUTPUT') == {'FINISHED'}
    for frame, axis, angle, value, shift in (
            (1, (1, 0, 0), 0, 0., 0.), (25, (1, 0, 0), 1.3, 1., 0.),
            (73, (0, 1, 0), 1.3, 0., 1.), (49, (1, 1, 0), 1.3, .62, .54)):
        source.rotation_quaternion = Quaternion(axis, angle)
        source.keyframe_insert(data_path='rotation_quaternion', frame=frame)
        scene.frame_set(frame)
        support.location = (.079 * shift, 0, .048 * shift)
        support.rotation_quaternion = Quaternion((0, 1, 0), math.radians(12) * shift)
        shape.value = value
        bpy.context.view_layer.update()
        if frame != 1:
            assert edit(action='RECORD') == {'FINISHED'}
    assert edit(action='APPLY') == {'FINISHED'}
    next(a for a in bpy.context.screen.areas if a.type == 'PROPERTIES').type = 'POSE_DRIVER'


def check_rotation_driver():
    ctx = bpy.context
    rig = ctx.scene.pose_driver_rig
    setup = pd.active_setup(rig)
    assert any(a.type == 'POSE_DRIVER' for a in ctx.screen.areas)
    for frame, index, amount, shift in ((1, 0, 0., 0.), (25, 1, 1., 0.), (49, 3, .62, .54), (73, 2, 0., 1.)):
        ctx.scene.frame_set(frame)
        dg = ctx.evaluated_depsgraph_get()
        graph = setup.helpers[0].obj.evaluated_get(dg)
        assert abs(graph[f"w{index}"] - 1) < .0001
        assert all(fc.driver.is_simple_expression and fc.driver.is_valid for fc in graph.animation_data.drivers)
        skin = setup.outputs[0].mesh.evaluated_get(dg)
        assert abs(skin.data.shape_keys.key_blocks['FrontRaise'].value - amount) < .0001
        ev = rig.evaluated_get(dg)
        bone = ev.pose.bones['Deltoid.R']
        local = ev.convert_space(pose_bone=bone, matrix=bone.matrix, from_space='POSE', to_space='LOCAL')
        assert abs(local.translation.length - math.hypot(.079, .048) * shift) < .0001
        assert abs(local.to_quaternion().angle - math.radians(12) * shift) < .0001
    ctx.scene.frame_set(58)
    graph = setup.helpers[0].obj.evaluated_get(ctx.evaluated_depsgraph_get())
    assert .2 < graph['w2'] < .8 and .2 < graph['w3'] < .8
    source = rig.pose.bones['UpperArm.R']
    basis = source.matrix_basis.copy()
    setup.sample_index = 1
    edit = bpy.ops.pose_driver.edit
    assert edit(action='SOLO') == {'FINISHED'}
    assert graph['w1'] == 1 and graph['w3'] == 0
    assert basis == source.matrix_basis
    assert edit(action='LIVE') == {'FINISHED'} and graph['w3'] > .2
    # A reference-frame change should leave relative orientation unchanged.
    w = graph['w3']
    rig.pose.bones['Chest'].rotation_quaternion = Quaternion((1, 0, 0), .5)
    rig.rotation_euler.z = .65
    ctx.view_layer.update()
    assert abs(graph['w3'] - w) < 1e-5
    bpy.ops.ed.undo_push(message="Applied Pose Driver")
    assert edit(action='EDIT') == {'FINISHED'}
    bpy.ops.ed.undo_push(message="Unbound Pose Driver")
    for op, applied in ((bpy.ops.ed.undo, True), (bpy.ops.ed.redo, False), (bpy.ops.ed.undo, True)):
        assert op() == {'FINISHED'}
        restored = pd.active_setup(ctx.scene.pose_driver_rig)
        assert bool(restored.helpers) == applied
        assert bool(restored.outputs[0].mesh.data.shape_keys.animation_data.drivers) == applied
    print("PASS independent editor, reference bone, multi-sample blend, solo and both output types")


def check_authoring():
    ctx = bpy.context
    rig = ctx.scene.pose_driver_rig
    setup = pd.active_setup(rig)
    edit = bpy.ops.pose_driver.edit
    assert edit(action='EDIT') == {'FINISHED'}
    assert not setup.helpers and not rig.pose.bones['Deltoid.R'].constraints
    keys = setup.outputs[0].mesh.data.shape_keys
    assert not keys.animation_data.drivers
    # Test a new setup with two independently moving inputs using parent-local translations.
    assert edit(action='DELETE') == {'FINISHED'}
    rig.animation_data_clear()
    skin = next(o for o in ctx.scene.objects if o.type == 'MESH' and o.data.shape_keys == keys)
    skin.modifiers.new("Rig", 'ARMATURE').object = rig
    shape = keys.key_blocks['FrontRaise']
    shape.value = .25
    skin.shape_key_add(name="Untouched")
    animated = skin.shape_key_add(name="Animated")
    animated.keyframe_insert(data_path="value")
    driven = skin.shape_key_add(name="Driven")
    driven.driver_add("value").driver.expression = "0.3"
    assert edit(action='NEW') == {'FINISHED'}
    setup = pd.active_setup(rig)
    assert len(setup.samples) == 1 and setup.samples[0].is_base and not setup.outputs
    assert len(setup.sources) == 1 and setup.sources[0].bone == 'UpperArm.R'
    setup.pick_source = 'Chest'
    assert edit(action='SOURCE') == {'FINISHED'} and len(setup.sources) == 2
    setup.mode, setup.distance_radius = 'LOCATION', .3
    # No shape output is picked. Recording discovers only the changed, available key.
    shape.value = .8
    assert edit(action='RECALL') == {'FINISHED'} and abs(shape.value - .25) < 1e-5
    a, b = rig.pose.bones['UpperArm.R'], rig.pose.bones['Chest']
    def pose(x, y):
        a.location.x, b.location.x = x, y
        ctx.view_layer.update()
    for x, y, val in ((.15,0.,.35), (.15,.15,1.)):
        pose(x,y)
        rig.pose.bones['Deltoid.R'].location.z = .2 * val
        shape.value = val
        animated.value = .9
        assert edit(action='RECORD') == {'FINISHED'}
    assert [o.target for o in setup.outputs] == [shape.name]
    assert setup.samples[0].outputs[0].amount == setup.outputs[0].base.amount == .25
    # Existing animation drivers must survive a rejected Apply.
    fc = shape.driver_add("value")
    fc.driver.expression = "0.2"
    assert edit(action='APPLY') == {'CANCELLED'} and fc.driver.expression == "0.2"
    assert not setup.helpers
    shape.driver_remove("value")
    assert edit(action='APPLY') == {'FINISHED'}
    for x, y, val in ((0.,0.,.25), (.15,0.,.35), (.15,.15,1.), (2.,2.,.25)):
        pose(x,y)
        actual = skin.evaluated_get(ctx.evaluated_depsgraph_get()).data.shape_keys.key_blocks['FrontRaise'].value
        assert abs(actual - val) < .0001, (x, y, actual, val)
    with TemporaryDirectory() as temp:
        path = str(Path(temp) / "two-sources.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        rig = ctx.scene.pose_driver_rig
        setup = pd.active_setup(rig)
        rig.pose.bones['UpperArm.R'].location.x = rig.pose.bones['Chest'].location.x = .15
        ctx.view_layer.update()
        assert abs(pd.shape_target(setup.outputs[0]).value - 1) < .0001
        assert edit(action='EDIT') == {'FINISHED'}
        setup.sample_index = 1
        support = rig.pose.bones['Deltoid.R']
        support.location.z = .9
        assert edit(action='RECALL') == {'FINISHED'}
        assert abs(rig.pose.bones['Chest'].location.x) < 1e-5
        assert abs(pd.shape_target(setup.outputs[0]).value - .35) < .0001
        assert abs(support.location.z - .07) < .0001
        support.location.z = .12
        assert edit(action='UPDATE') == {'FINISHED'}
        support.location.z = .9
        assert edit(action='RECALL') == {'FINISHED'} and abs(support.location.z - .12) < .0001
        # Samples saved by earlier builds have no record of unrelated bones.
        setup.samples[1].recall_bones.clear()
        support.location.z = .3
        assert edit(action='RECALL') == {'FINISHED'} and abs(support.location.z - .3) < .0001
        assert edit(action='RECORD') == {'FINISHED'}  # Duplicate sample.
        assert edit(action='APPLY') == {'CANCELLED'} and not setup.helpers
        assert edit(action='REMOVE_SAMPLE') == {'FINISHED'}
        setup.output_kind, setup.pick_bone = 'BONE', 'Chest'
        assert edit(action='OUTPUT') == {'FINISHED'}
        assert edit(action='APPLY') == {'CANCELLED'}
        assert edit(action='DELETE') == {'FINISHED'}
        assert not any(ob.name.startswith(".Pose Driver ") for ob in bpy.data.objects)
    print("PASS two-source translation, base fallback, validation, sample recall and save/reload")


if __name__ == "__main__":
    make_test_rig()
    check_rotation_driver()
    check_authoring()
