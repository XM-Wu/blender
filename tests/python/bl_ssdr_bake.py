# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise the public SSDR operator with two independently moving mesh islands."""

import bpy
import numpy as np


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.frame_start, scene.frame_end = 1, 5
coords = np.array([[0., 0., 0.], [.2, 0., 0.], [0., .2, 0.], [0., 0., .2]])
vertices = np.vstack([coords, coords + [1, 0, 0]])
faces = [(0, 1, 2), (0, 2, 3), (0, 3, 1), (1, 3, 2)]
mesh = bpy.data.meshes.new("Two islands")
mesh.from_pydata(vertices, [], faces + [tuple(i + 4 for i in face) for face in faces])
source = bpy.data.objects.new(mesh.name, mesh)
scene.collection.objects.link(source)
source.location = (.3, -.5, .1)
bpy.context.view_layer.objects.active = source
source.select_set(True)
source.shape_key_add(name="Basis")
key = source.shape_key_add(name="Motion")
for v in key.data:
    offset = (.08, 0, .04) if v.co.x > .5 else (0, -.2, .03)
    v.co = np.array(v.co) + offset
key.value = 0
key.keyframe_insert(data_path="value", frame=1)
key.value = 1
key.keyframe_insert(data_path="value", frame=5)
source.rotation_euler.z = .5
source.keyframe_insert(data_path="rotation_euler", frame=1)
source.rotation_euler.z = -.25
source.keyframe_insert(data_path="rotation_euler", frame=5)
scene.frame_set(3)
assert bpy.ops.object.bake_ssdr(bones=2, iterations=2, hide_source=False) == {'FINISHED'}
assert scene.frame_current == 3
rig = bpy.context.active_object
skin, = rig.children
assert len(rig.data.bones) == 2 and rig.animation_data.action
assert not skin.data.shape_keys and [m.type for m in skin.modifiers] == ['ARMATURE']
for frame in range(1, 6):
    scene.frame_set(frame)
    graph = bpy.context.evaluated_depsgraph_get()
    evaluated = source.evaluated_get(graph)
    expected = np.array([evaluated.matrix_world @ v.co for v in evaluated.data.vertices])
    actual = np.array([v.co[:] for v in skin.evaluated_get(graph).data.vertices])
    np.testing.assert_allclose(actual, expected, atol=2e-6)
print("PASS: evaluated SSDR armature reproduces both islands in world space")

# Exercise the actual editor region, leaving the rig active while baking its source.
import tempfile
from pathlib import Path
import ssdr_bake

area = next(a for a in bpy.context.screen.areas if a.type == 'PROPERTIES')
area.type = 'SSDR'
assert isinstance(area.spaces.active, bpy.types.SpaceSSDR)
region = next(r for r in area.regions if r.type == 'WINDOW')
cfg = scene.ssdr
assert len(cfg.results) == 1 and cfg.results[0].rig == rig
cfg.bones, cfg.iterations = 2, 2
cfg.scene_range, cfg.first, cfg.last = False, 2, 4
with bpy.context.temp_override(area=area, region=region):
    assert bpy.ops.ssdr.bake() == {'FINISHED'}
    item = cfg.results[1]
    assert (item.first, item.last, item.vertices) == (2, 4, 8)
    assert item.measured and item.peak < 2e-6 and item.rig != rig and item.action != rig.animation_data.action
    assert item.reference and len(item.reference.data.shape_keys.key_blocks) == 3
    assert source.hide_get() and skin.hide_get() and not item.skin.hide_get()
    assert bpy.ops.ssdr.preview(view='SOURCE') == {'FINISHED'}
    assert not source.hide_get() and item.skin.hide_get()
    assert bpy.ops.ssdr.preview(view='REFERENCE') == {'FINISHED'}
    assert source.hide_get() and item.skin.hide_get() and not item.reference.hide_get()
    assert bpy.ops.ssdr.preview(view='BAKE') == {'FINISHED'}
    # The embedded simulation remains the baseline even if the author moves the source.
    source.location.x += 2.
    assert bpy.ops.ssdr.measure() == {'FINISHED'} and item.peak < 2e-6
    source.location.x -= 2.
    bpy.ops.ssdr.set_frame(frame=3)
    bone = item.rig.pose.bones[item.edit_bone]
    bone.location.z += .07
    assert bpy.ops.ssdr.key_bone() == {'FINISHED'}
    assert bpy.ops.ssdr.measure() == {'FINISHED'}
    assert item.peak_frame == 3 and item.peak > .069
    assert bpy.ops.ssdr.key_bone(remove=True) == {'FINISHED'}
    curve = item.action.layers[0].strips[0].channelbag(item.rig.animation_data.action_slot).fcurves.find(
        bone.path_from_id("location"), index=2)
    assert [point.co.x for point in curve.keyframe_points] == [2., 4.]
    assert scene.frame_current == 3 and source.hide_get() and not item.skin.hide_get()
    # Abandon a job while sampling and another after the solver has started.
    for stop in ("Sampling mesh", "Fitting animation", "Storing reference", "Writing bone animation"):
        mesh_count = len(bpy.data.meshes)
        action_count = len(bpy.data.actions)
        job = ssdr_bake.bake_steps(bpy.context, source, range(2, 5), 2, 2, True, keep_reference=True)
        for stage, fraction in job:
            if stage == stop:
                break
        job.close()
        assert len(bpy.data.meshes) == mesh_count and len(cfg.results) == 2
        assert len(bpy.data.actions) == action_count
        assert scene.frame_current == 3 and source.hide_get()
    assert bpy.ops.ssdr.link_take() == {'FINISHED'} and len(cfg.results) == 2

with tempfile.TemporaryDirectory() as tempdir:
    path = str(Path(tempdir) / "ssdr-editor.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    assert any(a.type == 'SSDR' for a in bpy.context.screen.areas)
    cfg = bpy.context.scene.ssdr
    assert cfg.results[cfg.index].peak_frame == 3 and cfg.results[1].rig.animation_data.action == cfg.results[1].action
print("PASS: SSDR editor takes, preview, key editing, measured error, cancellation and file round trip")

# Close the source motion and bake it on a later lap. The temporary sampling
# process must leave the author's keys, NLA state and playhead intact.
scene = bpy.context.scene
cfg = scene.ssdr
source = cfg.source
key = source.data.shape_keys.key_blocks["Motion"]
for frame, value in ((1, 0.), (3, 1.), (5, 0.)):
    key.value = value
    key.keyframe_insert(data_path="value", frame=frame)
source.rotation_euler.z = .5
source.keyframe_insert(data_path="rotation_euler", frame=5)
scene.frame_set(3)
source_action = source.animation_data.action
previous = cfg.results[cfg.index]
previous_skin = previous.skin
cfg.first, cfg.last = 1, 5
cfg.loop, cfg.warmup, cfg.tolerance = True, 2, .0001
cancelled = ssdr_bake.bake_steps(bpy.context, source, range(1, 6), 2, 2, True,
                                 loop=True, warmup=2, tolerance=.0001)
assert next(cancelled)[0] == "Warming up loop"
cancelled.close()
assert scene.frame_current == 3 and len(cfg.results) == 2 and source.hide_get()
assert bpy.ops.ssdr.bake() == {'FINISHED'}
item = cfg.results[cfg.index]
assert item.warmup_laps >= 2 and item.phase_rms < cfg.tolerance and item.action.use_cyclic
assert scene.frame_current == 3 and source.animation_data.action == source_action
poses = []
for frame in (1, 3, 5, 7):
    scene.frame_set(frame)
    mesh = item.skin.evaluated_get(bpy.context.view_layer.depsgraph).data
    poses.append(np.array([v.co[:] for v in mesh.vertices]))
np.testing.assert_allclose(poses[0], poses[2], atol=2e-6)
np.testing.assert_allclose(poses[1], poses[3], atol=2e-6)
assert np.max(np.abs(poses[1]-poses[0])) > .01
cfg.destination = source_action
original_slots = [slot.identifier for slot in source_action.slots]
assert bpy.ops.ssdr.write_action() == {'FINISHED'}
assert item.rig.animation_data.action == source_action and source.animation_data.action == source_action
assert item.rig.animation_data.action_slot != source.animation_data.action_slot
scene.frame_set(3)
np.testing.assert_allclose([v.co[:] for v in item.skin.evaluated_get(bpy.context.view_layer.depsgraph).data.vertices],
                           poses[1], atol=2e-6)
assert bpy.ops.ssdr.write_action(remove=True) == {'FINISHED'}
assert item.rig.animation_data.action == item.action and [s.identifier for s in source_action.slots] == original_slots
assert bpy.ops.ssdr.write_action() == {'FINISHED'}
assets = [ob.name for ob in (item.rig, item.skin, item.reference)]
act_name = item.action.name
assert bpy.ops.ssdr.clear() == {'FINISHED'}
assert not any(n in bpy.data.objects for n in assets)
assert act_name not in bpy.data.actions and source.animation_data.action == source_action
assert [s.identifier for s in source_action.slots] == original_slots
assert bpy.data.objects.get(previous_skin.name) == previous_skin and len(cfg.results) == 2
print("PASS: cyclic Action, final-lap sampling, clear selected bake and preserve previous takes")
