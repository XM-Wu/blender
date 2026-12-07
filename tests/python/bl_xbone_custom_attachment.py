# SPDX-License-Identifier: GPL-2.0-or-later
"""Manual XBiped joints must attach to the skin skeleton and display their FK axes."""
import math
from pathlib import Path
import tempfile

import bpy
from bl_operators import skin_layers
from mathutils import Vector


def near(a, b):
    assert (a - b).length < 0.00012, (tuple(a), tuple(b))


def add_at(guide, parent, name, location):
    edit = guide.data.edit_bones
    bpy.ops.armature.select_all(action='DESELECT')
    edit.active = edit[parent]
    edit.active.select = True
    bpy.context.scene.cursor.location = guide.matrix_world @ location
    assert bpy.ops.armature.xbone_joint_add() == {'FINISHED'}
    edit.active.name = name


def check_chain(rig):
    pose = rig.pose.bones
    for name, parent, direction in (
            ("Branch.L", "clavicle_l", points[1] - points[0]),
            ("Segment.L", "Branch.L", points[2] - points[1]),
            ("Tip.L", "Segment.L", points[2] - points[1]),
            ("Antenna.C", "head", None),
            ("Cuff.L", "hand_l", None)):
        joint, fk = pose[name], pose["FK." + name]
        assert joint.bone.use_deform and joint.parent.name == fk.parent.name == parent
        near(joint.head, fk.head)
        link = pose["Display.Link." + name]
        assert not link.bone.use_deform and link.bone.hide_select
        assert link.bone.collections.get("Additional FK")
        near(link.head, pose[parent].head)
        near(link.matrix @ Vector((0, link.custom_shape_scale_xyz.y, 0)), joint.head)
        near(link.bone.matrix_local @ Vector((0, link.custom_shape_scale_xyz.y, 0)), joint.bone.head_local)
        if direction is not None:
            normal = fk.bone.matrix_local.to_quaternion() @ (fk.custom_shape_rotation_euler.to_quaternion() @
                                                              Vector((0, 1, 0)))
            assert abs(normal.dot(direction.normalized())) > .9999, name


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.xbone.biped_guide(template='xbiped')
guide = bpy.context.object
bpy.ops.object.mode_set(mode='EDIT')
edit = guide.data.edit_bones
base = edit["shoulder_L0"].head.copy()
points = [base + Vector(offset) for offset in ((.12, .06, .09), (.23, .1, .18), (.3, .21, .22))]
for name, parent, location in zip(("Branch.L", "Segment.L", "Tip.L"),
                                  ("shoulder_L0", "Branch.L", "Segment.L"), points):
    add_at(guide, parent, name, location)
# Rigging-panel additions use a different rest-axis convention than native extrusion.
edit.active = edit["neck_C0_head"]
assert bpy.ops.xbone.add_component(kind='FK', side='C') == {'FINISHED'}
edit.active.name = "Antenna.C"
edit["arm_L0_wrist"].name = "Wrist.L"
add_at(guide, "Wrist.L", "Cuff.L", edit["Wrist.L"].head + Vector((.04, .06, .03)))
bpy.ops.armature.select_all(action='DESELECT')
edit.active = edit["Branch.L"]
for name in ("Branch.L", "Segment.L", "shoulder_L0"):
    edit[name].select = True
assert guide.data.xbone_guide_fk_scale == 1.0
guide.data.xbone_guide_fk_scale = .5
assert "xbone_fk_scale" not in edit["shoulder_L0"] and "xbone_fk_scale" not in edit["Tip.L"]
def check_control_sizes(rig):
    for name, scale in (("Branch.L", .5), ("Segment.L", .5), ("Tip.L", 1)):
        radius = max(.015, rig["rigging_guide"].data.bones[name].length * .24) * scale
        near(rig.pose.bones["FK." + name].custom_shape_scale_xyz, Vector((radius,) * 3))

assert bpy.ops.xbone.build_rig() == {'FINISHED'}
rig = bpy.context.object
check_control_sizes(rig)
rig.data.collections["Additional FK"].is_visible = True
check_chain(rig)
parent = rig.pose.bones["clavicle_l"]
start = parent.matrix.inverted() @ rig.pose.bones["Branch.L"].head
control = rig.pose.bones["FK.shoulder_L0"]
control.rotation_mode = 'XYZ'
control.rotation_euler.z = math.radians(25)
bpy.context.view_layer.update()
near(rig.pose.bones["Branch.L"].head, parent.matrix @ start)
assert (rig.pose.bones["Branch.L"].head - points[0]).length > .005
check_chain(rig)
before = rig.pose.bones["Segment.L"].head.copy()
fk = rig.pose.bones["FK.Branch.L"]
fk.rotation_mode = 'XYZ'
fk.rotation_euler.z = .45
bpy.context.view_layer.update()
assert (rig.pose.bones["Segment.L"].head - before).length > .005
check_chain(rig)
assert bpy.ops.xbone.edit_source_guide() == {'FINISHED'}
assert bpy.ops.xbone.build_rig() == {'FINISHED'}
assert bpy.context.object == rig
check_control_sizes(rig)
check_chain(rig)
with tempfile.TemporaryDirectory() as directory:
    path = str(Path(directory) / "custom-branch.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    check_control_sizes(bpy.context.object)
    check_chain(bpy.context.object)
    rig = bpy.context.object
    hierarchy = {b.name: b.parent.name if b.parent else None for b in rig.data.bones if b.use_deform}
    rests = {b.name: b.matrix_local.copy() for b in rig.data.bones if b.use_deform}
    scene = bpy.context.scene
    scene.frame_start, scene.frame_end = 1, 3
    geometry = bpy.data.meshes.new("Skin")
    geometry.from_pydata(points, [], [(0, 1, 2)])
    skin = bpy.data.objects.new("Skin", geometry)
    scene.collection.objects.link(skin)
    skin.modifiers.new("Skin", 'ARMATURE').object = rig
    skin.vertex_groups.new(name="Branch.L").add([0, 1, 2], 1.0, 'REPLACE')
    parent_group = skin.vertex_groups.new(name="clavicle_l")
    # Two objects share native vertex groups but only one consumes the layer stack.
    native = skin.copy()
    native.name = "Native"
    scene.collection.objects.link(native)
    skin_layers.initialize(skin, skin.modifiers[0])
    state = skin.skin_layers
    skin["_skin_source"] = state.prefix
    layer = skin_layers.add_layer(skin, "Clavicle correction")
    key = skin_layers.layer_key(state, layer)
    skin_layers.write_values(geometry, key + "_" + str(parent_group.skin_channel), [1, 1, 1])
    skin_layers.write_values(geometry, key + "_mask", [1, .5, .25])
    layer.opacity = .5
    skin_layers.composite(skin)
    parent_group.lock_weight = True
    # The non-bone painting tab still uses layers to deform the mesh.
    skin_layers.set_other_group_paint(bpy.context, skin, True)
    fk = rig.pose.bones["FK.Branch.L"]
    fk.keyframe_insert(data_path="rotation_euler", frame=1)
    fk.rotation_euler.z += .45
    fk.keyframe_insert(data_path="rotation_euler", frame=3)
    expected = []
    for frame in range(1, 4):
        scene.frame_set(frame)
        evaluated = skin.evaluated_get(bpy.context.evaluated_depsgraph_get())
        expected.append([evaluated.matrix_world @ v.co for v in evaluated.data.vertices])
    assert (expected[-1][2] - expected[0][2]).length > .001
    # Subdivision creates vertices with interpolated skin weights. The array is
    # enabled only for rendering and must not affect the exported viewport mesh.
    subdiv = skin.modifiers.new("Export subdivision", 'SUBSURF')
    subdiv.subdivision_type, subdiv.levels, subdiv.show_render = 'SIMPLE', 1, False
    skin.modifiers.move(1, 0)
    array = skin.modifiers.new("Render only", 'ARRAY')
    array.show_viewport = False
    subdivided = []
    for frame in range(1, 4):
        scene.frame_set(frame)
        evaluated = skin.evaluated_get(bpy.context.evaluated_depsgraph_get())
        subdivided.append([evaluated.matrix_world @ v.co for v in evaluated.data.vertices])
    expected_weights = skin_layers.read_values(evaluated.data, state.prefix + "_r" + str(parent_group.skin_channel))
    assert len(expected_weights) == 7 and any(.25 < w < .5 for w in expected_weights)
    scene.frame_set(2, subframe=.25)
    mode, selection = rig.mode, set(bpy.context.selected_objects)
    fbx = str(Path(directory) / "custom-branch.fbx")
    animated = str(Path(directory) / "animated.fbx")
    applied = str(Path(directory) / "applied.fbx")
    empty = str(Path(directory) / "empty.fbx")
    def source_snapshot():
        return (set(bpy.data.objects.keys()), set(bpy.data.meshes.keys()), skin.data == native.data,
                [(l.key, l.name, l.enabled, l.opacity) for l in state.layers],
                {a.name: skin_layers.read_values(geometry, a.name).tobytes()
                 for a in geometry.attributes if a.name.startswith(state.prefix + "_")},
                [[(g.group, g.weight) for g in v.groups] for v in geometry.vertices],
                skin.get("_skin_deform_source"), skin.get("_skin_source"), parent_group.lock_weight,
                [(m.name, m.show_viewport, m.show_render) for m in skin.modifiers])

    bpy.ops.wm.save_as_mainfile(filepath=path)
    original_file = Path(path).read_bytes()
    original_skin = source_snapshot()
    assert bpy.ops.xbone.export_xbiped_fbx(filepath=fbx, include_meshes=False) == {'FINISHED'}
    assert bpy.ops.xbone.export_xbiped_fbx(filepath=animated, bake_anim=True, apply_modifiers=False) == {'FINISHED'}
    assert bpy.ops.xbone.export_xbiped_fbx(filepath=applied, bake_anim=True) == {'FINISHED'}
    assert source_snapshot() == original_skin and Path(path).read_bytes() == original_file
    assert rig.mode == mode and rig.data.pose_position == 'POSE'
    assert bpy.context.object == rig and set(bpy.context.selected_objects) == selection
    assert (scene.frame_current, scene.frame_subframe) == (2, .25)
    # An empty stack must not silently export the still-populated native groups.
    for item in state.layers:
        item.enabled = False
    assert bpy.ops.xbone.export_xbiped_fbx(filepath=empty) == {'FINISHED'}
    bpy.ops.wm.read_factory_settings(use_empty=True)
    assert bpy.ops.wm.xbone_fbx_import(filepath=empty) == {'FINISHED'}
    skin, native = (bpy.context.scene.objects[name] for name in ("Skin", "Native"))
    assert len(skin.data.vertices) == 7
    assert not any(g.weight > 0 for v in skin.data.vertices for g in v.groups)
    assert all(abs(native.vertex_groups["Branch.L"].weight(v.index) - 1) < 1e-6 for v in native.data.vertices)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    assert bpy.ops.wm.xbone_fbx_import(filepath=fbx) == {'FINISHED'}
    rig, = bpy.context.scene.objects
    assert not rig.animation_data
    arm = rig.data
    assert {b.name: b.parent.name if b.parent else None for b in arm.bones} == hierarchy
    for bone in arm.bones:
        for actual, reference in zip(bone.matrix_local, rests[bone.name]):
            near(actual, reference)
    assert arm.bones["Branch.L"].parent.name == "clavicle_l"
    assert arm.bones["Segment.L"].parent.name == "Branch.L"
    assert arm.bones["Tip.L"].parent.name == "Segment.L"
    assert arm.bones["Antenna.C"].parent.name == "head"
    assert arm.bones["Cuff.L"].parent.name == "hand_l"
    assert all(not b.name.startswith(("Display.", "MCH.", "FK.")) for b in arm.bones)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    assert bpy.ops.wm.xbone_fbx_import(filepath=animated, anim_offset=0) == {'FINISHED'}
    rig, = (obj for obj in bpy.context.scene.objects if obj.type == 'ARMATURE')
    skin, native = (bpy.context.scene.objects[name] for name in ("Skin", "Native"))
    assert skin.find_armature() == native.find_armature() == rig and rig.animation_data.action
    for i, weight in enumerate((.5, .25, .125)):
        assert abs(skin.vertex_groups["clavicle_l"].weight(i) - weight) < 1e-6
        assert abs(skin.vertex_groups["Branch.L"].weight(i) - (1 - weight)) < 1e-6
        assert abs(native.vertex_groups["Branch.L"].weight(i) - 1) < 1e-6
    assert set(rig.data.bones.keys()) == set(hierarchy)
    for frame, vertices in enumerate(expected, 1):
        bpy.context.scene.frame_set(frame)
        evaluated = skin.evaluated_get(bpy.context.evaluated_depsgraph_get())
        for vertex, reference in zip(evaluated.data.vertices, vertices, strict=True):
            near(evaluated.matrix_world @ vertex.co, reference)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    assert bpy.ops.wm.xbone_fbx_import(filepath=applied, anim_offset=0) == {'FINISHED'}
    skin = bpy.context.scene.objects["Skin"]
    assert skin.find_armature() and len(skin.data.vertices) == len(expected_weights)
    for i, weight in enumerate(expected_weights):
        assert abs(skin.vertex_groups["clavicle_l"].weight(i) - weight) < 1e-6
        assert abs(skin.vertex_groups["Branch.L"].weight(i) - (1 - weight)) < 1e-6
    for frame, vertices in enumerate(subdivided, 1):
        bpy.context.scene.frame_set(frame)
        evaluated = skin.evaluated_get(bpy.context.evaluated_depsgraph_get())
        for vertex, reference in zip(evaluated.data.vertices, vertices, strict=True):
            near(evaluated.matrix_world @ vertex.co, reference)
print("Custom shoulder, head and wrist attachments, live FK links and ring orientations passed")
