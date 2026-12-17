# SPDX-License-Identifier: GPL-2.0-or-later
"""SSDR cloth library: shared bones across body actions, batch baking in background
processes, cached samples, revert, NLA mirroring and the Original/SSDR switch."""

import tempfile
from pathlib import Path

import bpy
import numpy as np

import _ssdr_library as lib


def make_action(rig, name, frames, poses, cyclic=False):
    action = bpy.data.actions.new(name)
    action.use_fake_user = True
    ad = rig.animation_data_create()
    ad.action = action
    for frame, (lift, swing) in zip(frames, poses):
        # Bone Z is across the skirt, where the cloth lags behind the pelvis.
        rig.pose.bones['pelvis'].location = (0, .3 * lift, lift)
        rig.pose.bones['pelvis'].keyframe_insert('location', frame=frame)
        rig.pose.bones['leg'].rotation_quaternion = (np.cos(swing / 2), np.sin(swing / 2), 0, 0)
        rig.pose.bones['leg'].keyframe_insert('rotation_quaternion', frame=frame)
    action.use_frame_range = True
    action.frame_start, action.frame_end = frames[0], frames[-1]
    action.use_cyclic = cyclic
    ad.action = None
    return action


def skin_world(skin):
    graph = bpy.context.evaluated_depsgraph_get()
    ev = skin.evaluated_get(graph)
    co = np.array([v.co[:] for v in ev.data.vertices])
    m = np.asarray(ev.matrix_world)
    return co @ m[:3, :3].T + m[:3, 3]


def cached_world(cset, clip, frame):
    data = lib.read_cache(lib.clip_cache(cset, clip))
    i = list(data['frames']).index(frame)
    rig = cset.rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
    m = np.asarray(rig.matrix_world @ rig.pose.bones[cset.bone].matrix)
    return data['positions'][i].astype(np.float64) @ m[:3, :3].T + m[:3, 3]


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = 30
tmp = tempfile.TemporaryDirectory()
blend = Path(tmp.name) / "ssdr-library.blend"

arm = bpy.data.armatures.new("Body")
rig = bpy.data.objects.new("Body", arm)
scene.collection.objects.link(rig)
bpy.context.view_layer.objects.active = rig
bpy.ops.object.mode_set(mode='EDIT')
pelvis = arm.edit_bones.new('pelvis')
pelvis.head, pelvis.tail = (0, 0, 1), (0, 0, 1.2)
leg = arm.edit_bones.new('leg')
leg.head, leg.tail, leg.parent = (0, 0, 1), (0, 0, .2), pelvis
foot = arm.edit_bones.new('foot')  # contact bone for travel; unkeyed in the first actions
foot.head, foot.tail = (.1, 0, 0), (.1, .1, 0)
bpy.ops.object.mode_set(mode='OBJECT')
for pb in rig.pose.bones:
    pb.rotation_mode = 'QUATERNION'

# A small skirt: the top row follows the pelvis, the rest is cloth.
bpy.ops.mesh.primitive_grid_add(x_subdivisions=5, y_subdivisions=5, size=.6, location=(0, -.2, .7),
                                rotation=(1.5708, 0, 0))
skirt = bpy.context.active_object
skirt.name = "Skirt"
bpy.ops.object.transform_apply()
top = max(v.co.z for v in skirt.data.vertices)
pin = skirt.vertex_groups.new(name="Pin")
body = skirt.vertex_groups.new(name="pelvis")
for v in skirt.data.vertices:
    body.add([v.index], 1., 'REPLACE')
    if abs(v.co.z - top) < 1e-5:
        pin.add([v.index], 1., 'REPLACE')
skirt.modifiers.new("Body", 'ARMATURE').object = rig
cloth = skirt.modifiers.new("Cloth", 'CLOTH')
cloth.settings.vertex_group_mass = "Pin"
cloth.settings.quality = 3
original_modifiers = [(m.name, m.type, m.show_viewport) for m in skirt.modifiers]

walk = make_action(rig, "Walk", [1, 5, 9], [(0, 0), (.15, .6), (0, 0)], cyclic=True)
jump = make_action(rig, "Jump", [1, 6, 12], [(0, 0), (.4, -.3), (.1, 0)])
turn = make_action(rig, "Turn", [1, 8], [(0, 0), (.2, .8)])
bpy.ops.wm.save_as_mainfile(filepath=str(blend))

bpy.context.view_layer.objects.active = skirt
assert bpy.ops.ssdr.set_add() == {'FINISHED'}
cfg = scene.ssdr
cset = cfg.sets[0]
assert cset.rig == rig and cset.bone == 'pelvis' and cset.prefix == "ssdr_skirt_" and cset.feet == "foot"
assert {c.name: c.loop for c in cset.clips} == {"Walk": True, "Jump": False, "Turn": False}
default = lib.cache_folder(cset)  # empty cache folder: the per-user cache
assert default.parent.parent == lib.user_cache() and cset.cache_dir == ""
cset.cache_dir = "//cache/"
cset.bones, cset.iterations, cset.workers = 12, 6, 2
cset.tolerance, cset.warmup = .05, 1
for clip in cset.clips:
    clip.preroll = 6
    clip.use = clip.name != "Turn"

frame = scene.frame_current
assert bpy.ops.ssdr.bake_batch() == {'FINISHED'}, [c.error for c in cset.clips]
clips = {c.name: c for c in cset.clips}
assert all(not c.error for c in cset.clips), [c.error for c in cset.clips]
assert lib.skin_ready(cset) and len(cset.armature.data.bones) == 12 and cset.skin_version == 1
assert all(b.name.startswith("ssdr_skirt_") for b in cset.armature.data.bones)
assert clips["Walk"].baked and clips["Jump"].baked and not clips["Turn"].baked
assert clips["Walk"].baked.use_cyclic and clips["Walk"].baked.frame_range[:] == (1, 9)
assert lib.clip_state(cset, clips["Walk"]) == 'BAKED' and lib.clip_state(cset, clips["Turn"]) == 'NONE'
# The cloth mesh, its simulation, the body actions and the playhead are untouched.
assert [(m.name, m.type, m.show_viewport) for m in skirt.modifiers] == original_modifiers
assert not skirt.hide_get() and scene.frame_current == frame and rig.animation_data.action is None
assert cset.skin.parent == cset.armature and cset.armature.parent == rig and cset.armature.parent_bone == 'pelvis'
samples = lib.read_cache(lib.clip_cache(cset, clips["Jump"]))
assert np.ptp(samples['positions'], axis=0).max() > .05, "The cloth must swing relative to the pelvis"
assert lib.read_cache(lib.clip_cache(cset, clips["Walk"]))['stats']['warmup'] >= 1
print("PASS: batch bake of two actions to one shared bone set, source untouched")

# A loop that never meets the tolerance is still baked, closed, and flagged.
cset.tolerance = 1e-9
cset.index = list(clips).index("Walk")
assert bpy.ops.ssdr.bake_batch(only_active=True) == {'FINISHED'}, clips["Walk"].error
walk_samples = lib.read_cache(lib.clip_cache(cset, clips["Walk"]))
assert not walk_samples['stats']['settled'] and clips["Walk"].note and clips["Walk"].baked
np.testing.assert_allclose(walk_samples['positions'][0], walk_samples['positions'][-1], atol=1e-6)
cset.tolerance = .05
assert bpy.ops.ssdr.bake_batch(only_active=True) == {'FINISHED'} and not clips["Walk"].note

# Display switch: SSDR skin follows whatever drives the rig.
assert bpy.ops.ssdr.toggle_view() == {'FINISHED'} and cset.view == 'SSDR'
assert skirt.hide_get() and not cset.skin.hide_get()
rig.animation_data.action = jump
for f in (1, 6, 12):
    scene.frame_set(f)
    assert cset.armature.animation_data.action == clips["Jump"].baked
    error = np.linalg.norm(skin_world(cset.skin) - cached_world(cset, clips["Jump"], f), axis=1).max()
    assert error < max(5 * clips["Jump"].peak, 1e-4), (f, error, clips["Jump"].peak)
# Rest pose of the bones reproduces the bind shape, so bone parenting lands in pelvis space.
rest = lib.read_cache(lib.cache_folder(cset) / "__bind__.npz")['positions'][0]
mesh_co = np.array([v.co[:] for v in cset.skin.data.vertices])
np.testing.assert_allclose(mesh_co, rest, atol=1e-5)
rig.animation_data.action = None
track = rig.animation_data.nla_tracks.new()
track.strips.new("Walk", 1, walk)
track.strips.new("Turn", 20, turn)
track.strips.new("Jump", 40, jump)
rig.animation_data.use_nla = True
scene.frame_set(3)
mirror = cset.armature.animation_data
assert mirror.use_nla and [s.action for s in mirror.nla_tracks[0].strips] == [clips["Walk"].baked, clips["Jump"].baked]
assert mirror.nla_tracks[0].strips[1].frame_start == 40
print("PASS: Original/SSDR switch, NLA and active action mirrored onto the SSDR bones")

# Previewing from the visible cloth must drive the body even with NLA tracks present.
previous = bpy.context.view_layer.objects.active
bpy.context.view_layer.objects.active = cset.skin
assert bpy.ops.anim_manager.select_action(action_uid=jump.session_uid, slot_handle=jump.slots[0].handle) == {'FINISHED'}
scene.frame_set(6)
assert rig.animation_data.action == jump and mirror.action == clips["Jump"].baked
assert any(not pb.matrix_basis.is_identity for pb in cset.armature.pose.bones)
assert bpy.ops.anim_manager.select_action(action_uid=0) == {'FINISHED'}
assert not rig.animation_data.action and not mirror.action and not mirror.use_nla
for f in (6, 8):
    scene.frame_set(f)
    graph = bpy.context.evaluated_depsgraph_get()
    evaluated = cset.armature.evaluated_get(graph)
    assert all(pb.matrix_basis.is_identity for pb in evaluated.pose.bones)
    np.testing.assert_allclose([v.co[:] for v in cset.skin.evaluated_get(graph).data.vertices], rest, atol=1e-5)
assert bpy.ops.anim_manager.restore_playback() == {'FINISHED'}
assert mirror.use_nla and mirror.nla_tracks[0].strips[0].action == clips["Walk"].baked
bpy.context.view_layer.objects.active = previous
print("PASS: Animation Manager None resets the SSDR skin and Restore Playback returns to NLA")

# Adding a new action later keeps the bones, the skin and the other bakes.
bones_before = [(b.name, b.head_local[:]) for b in cset.armature.data.bones]
walk_bake, jump_bake = clips["Walk"].baked, clips["Jump"].baked
lunge = make_action(rig, "Lunge", [1, 7], [(0, 0), (-.1, .5)])
assert bpy.ops.ssdr.clips_add() == {'FINISHED'}
clips = {c.name: c for c in cset.clips}
assert "Lunge" in clips
for c in cset.clips:
    c.use = c.name == "Lunge"
    c.preroll = 6
assert bpy.ops.ssdr.bake_batch() == {'FINISHED'}, clips["Lunge"].error
assert clips["Lunge"].baked and cset.skin_version == 1
assert [(b.name, b.head_local[:]) for b in cset.armature.data.bones] == bones_before
assert clips["Walk"].baked == walk_bake and clips["Jump"].baked == jump_bake
track.strips.new("Lunge", 60, lunge)
scene.frame_set(61)
assert clips["Lunge"].baked in [s.action for s in cset.armature.animation_data.nla_tracks[0].strips]
print("PASS: a new action is baked onto the existing bones without touching other bakes")

# Re-bake from cache, revert, clear, and re-simulate only what changed.
cache = lib.clip_cache(cset, clips["Jump"])
stamp = cache.stat().st_mtime_ns
for c in cset.clips:
    c.use = c.name == "Jump"
assert bpy.ops.ssdr.bake_batch() == {'FINISHED'}
assert cache.stat().st_mtime_ns == stamp, "Unchanged action must not be simulated again"
assert clips["Jump"].previous == jump_bake and clips["Jump"].baked != jump_bake
cset.index = list(clips).index("Jump")
assert bpy.ops.ssdr.clip_revert() == {'FINISHED'} and clips["Jump"].baked == jump_bake
assert bpy.ops.ssdr.clip_clear(only_active=True) == {'FINISHED'}
assert clips["Jump"].baked is None and clips["Jump"].previous == jump_bake
assert bpy.ops.ssdr.clip_revert() == {'FINISHED'} and clips["Jump"].baked == jump_bake
point = next(c for c in lib.channels(jump) if c.data_path.endswith("location") and c.array_index == 1).keyframe_points[1]
point.co.y += .1
lib._action_keys.clear()
assert lib.clip_state(cset, clips["Jump"]) == 'STALE'
assert bpy.ops.ssdr.bake_batch() == {'FINISHED'}
assert cache.stat().st_mtime_ns != stamp and lib.clip_state(cset, clips["Jump"]) == 'BAKED'
assert bpy.ops.ssdr.bake_batch(resimulate=True) == {'FINISHED'}
print("PASS: cached re-bake, revert, clear and changed-action re-simulation")

# Cancelling a batch kills its simulations and leaves the bakes as they were.
bake = clips["Jump"].baked
job = lib.bake_steps(bpy.context, cset, [clips["Jump"]], resimulate=True)
stage, _ = next(job)
assert stage == "Simulating cloth"
job.close()
assert clips["Jump"].baked == bake and not list(lib.cache_folder(cset).glob("*.partial.npz"))

# Exporters pose the SSDR bones for one action at a time.
assert lib.assign_for_action(scene, turn) == ["Skirt"]
assert lib.assign_for_action(scene, jump) == [] and cset.armature.animation_data.action == clips["Jump"].baked

# Rebuilding the shared bones re-bakes every simulated action.
cset.bones = 10
assert bpy.ops.ssdr.rebuild_skin() == {'FINISHED'}
assert cset.skin_version == 2 and len(cset.armature.data.bones) == 10
assert all(clips[n].baked and clips[n].baked.get("ssdr_skin_version") == 2 for n in ("Walk", "Jump", "Lunge"))
assert clips["Turn"].baked is None
print("PASS: cancellation, export posing and shared-bone rebuild")

bpy.ops.wm.save_as_mainfile(filepath=str(blend))
bpy.ops.wm.open_mainfile(filepath=str(blend))
scene = bpy.context.scene
cset = scene.ssdr.sets[0]
skirt = bpy.data.objects["Skirt"]
assert cset.view == 'SSDR' and len(cset.clips) == 4 and all(c.baked for c in cset.clips if c.name != "Turn")
scene.frame_set(41)
assert cset.armature.animation_data.nla_tracks[0].strips[1].action == cset.clips["Jump"].baked
assert bpy.ops.ssdr.toggle_view() == {'FINISHED'} and cset.view == 'ORIGINAL'
assert not skirt.hide_get() and cset.skin.hide_get()
assert [(m.name, m.type, m.show_viewport) for m in skirt.modifiers] == original_modifiers
print("PASS: file round trip and switch back to the original cloth")

# An in-place jog: the planted foot slides back 0.8 m in 4 frames at 30 fps, 6 m/s.
rig = bpy.data.objects["Body"]
jog = make_action(rig, "Jog", [1, 9], [(0, 0), (0, 0)], cyclic=True)
rig.animation_data.action = jog
for frame, y, z in ((1, .4, 0), (5, -.4, 0), (9, .4, 0), (7, 0, .25)):
    rig.pose.bones['foot'].location = (0, y, z)
    rig.pose.bones['foot'].keyframe_insert('location', frame=frame)
rig.animation_data.action = None
for curve in lib.channels(jog):
    for key in curve.keyframe_points:
        key.interpolation = 'LINEAR'
assert bpy.ops.ssdr.clips_add() == {'FINISHED'}
clips = {c.name: c for c in cset.clips}
for c in cset.clips:
    c.use = c.name == "Jog"
jog_clip = clips["Jog"]
assert jog_clip.loop and jog_clip.travel == 'FEET'


def jog_bake(mode, velocity=(0, 0, 0)):
    jog_clip.travel, jog_clip.travel_velocity = mode, velocity
    assert lib.clip_state(cset, jog_clip) != 'BAKED'
    assert bpy.ops.ssdr.bake_batch() == {'FINISHED'}, jog_clip.error
    assert jog_clip.baked and not jog_clip.error
    # Pelvis space: travel drops out, only its effect on the cloth stays. Bone Y is world Z here,
    # so world Y (the travel direction) is the bone's -Z.
    return lib.read_cache(lib.clip_cache(cset, jog_clip))['positions'].astype(np.float64).mean(axis=(0, 1))


feet = jog_bake('FEET')
assert 3.5 < jog_clip.travel_speed < 6.5 and 5 < jog_clip.travel_peak < 7, (jog_clip.travel_speed, jog_clip.travel_peak)
manual = jog_bake('MANUAL', (0, 6, 0))
assert abs(jog_clip.travel_speed - 6) < 1e-4 and abs(jog_clip.travel_peak - 6) < 1e-4
still = jog_bake('NONE')
assert jog_clip.travel_speed == 0 and jog_clip.travel_peak == 0
cset.air_drag = 0.
calm = jog_bake('MANUAL', (0, 6, 0))
cset.air_drag = 1.
trail = (manual - still)[2], (feet - still)[2], (calm - still)[2]
assert trail[0] > .05 and trail[1] > .03, f"the skirt must trail behind the travel: {trail}"
assert trail[0] > 2 * abs(trail[2]), f"still air, not Blender's air damping, makes the trail: {trail}"
print(f"PASS: simulation-only travel from feet and manual velocity, skirt trails {trail[0] * 1000:.0f} mm")
tmp.cleanup()

# Simple Solidify creates opposite faces separated by less than typical SSDR fitting error.
# Pairs must receive the exact same influences even on curved samples.
from types import SimpleNamespace
bpy.ops.mesh.primitive_grid_add(x_subdivisions=5, y_subdivisions=5, size=.6)
sheet = bpy.context.object
thickness = sheet.modifiers.new("Thickness", 'SOLIDIFY')
thickness.thickness = .0006
mesh = lib.evaluated_copy(bpy.context, sheet)
n = len(sheet.data.vertices)
assert lib.solidify_sheet_size(sheet, mesh) == n
rest = np.array([v.co[:] for v in mesh.vertices])
target = np.stack([rest, rest.copy(), rest.copy()])
target[1, :, 2] += rest[:, 1] ** 2
target[2, :, 2] -= rest[:, 0] ** 2
settings = SimpleNamespace(source=sheet, bones=4, iterations=3)
_, weights = lib.finish_steps(lib.fit_skin_steps(settings, mesh, rest, target))
assert weights.shape == (2 * n, 4)
np.testing.assert_array_equal(weights[:n], weights[n:])
np.testing.assert_allclose(weights.sum(axis=1), 1.)
assert lib.solidify_sheet_size(sheet, sheet.data) == 0
sheet.modifiers.new("Later subdivision", 'SUBSURF')
assert lib.solidify_sheet_size(sheet, mesh) == 0
bpy.data.meshes.remove(mesh)
print("PASS: paired Solidify skin weights and fallback for unrelated topology")
