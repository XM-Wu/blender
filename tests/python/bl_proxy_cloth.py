# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise the generated graph, the native solver and its saved dependencies."""
import tempfile
from pathlib import Path

import bpy
import numpy as np
from xblender_proxy_cloth import PHYSICS_PT_xcloth, proxy_solver

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.mesh.primitive_grid_add(x_subdivisions=19, y_subdivisions=19, size=1.)
obj = bpy.context.object
obj.name = "Sleeve"
scene = bpy.context.scene
region = obj.vertex_groups.new(name="Fabric")
pins = obj.vertex_groups.new(name="Seam")
region.add([v.index for v in obj.data.vertices if v.co.x > -.35], 1., 'REPLACE')
pins.add([v.index for v in obj.data.vertices if v.co.y > .45], 1., 'REPLACE')
obj.shape_key_add(name="Basis")
shape = obj.shape_key_add(name="Shoulder lift")
for p in shape.data:
    p.co.z += .1
for frame, value in ((1, 0.), (15, 1.)):
    shape.value = value
    shape.keyframe_insert(data_path="value", frame=frame)
scene.frame_set(1)
assert not obj.proxy_cloth.enabled and not PHYSICS_PT_xcloth.poll(bpy.context)
assert not bpy.ops.object.build_proxy_cloth.poll()
assert bpy.ops.object.add_proxy_cloth() == {'FINISHED'}
assert not bpy.ops.object.add_proxy_cloth.poll()
assert 'DEFAULT_CLOSED' in PHYSICS_PT_xcloth.bl_options
obj.proxy_cloth.enabled = False
assert not PHYSICS_PT_xcloth.poll(bpy.context) and bpy.ops.object.remove_proxy_cloth.poll()
assert bpy.ops.object.remove_proxy_cloth() == {'FINISHED'}
assert bpy.ops.object.add_proxy_cloth() == {'FINISHED'}
assert PHYSICS_PT_xcloth.poll(bpy.context) and bpy.ops.object.build_proxy_cloth.poll()
obj.proxy_cloth.region, obj.proxy_cloth.pins = region.name, pins.name


def positions(mesh_obj):
    data = mesh_obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    result = np.empty((len(data.vertices), 3), dtype=np.float32)
    data.vertices.foreach_get('co', result.ravel())
    return result


def cage_positions(obj):
    ev = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array(proxy_solver(ev).simulation_positions).reshape((-1, 3))


def simulate():
    proxy = obj
    ref = positions(obj)
    assert len(proxy.proxy_cloth.cage.vertices) < .8 * len(ref)
    for f in range(1, 31):
        scene.frame_set(f)
    deform = positions(obj) - ref
    assert np.isfinite(deform).all() and deform[:, 2].min() < -.05
    np.testing.assert_allclose(deform[ref[:, 0] < -.35, 2], .1, atol=.0001)
    np.testing.assert_allclose(deform[ref[:, 1] > .45, 2], .1, atol=.0001)
    scene.frame_set(1)


assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
simulate()
old = proxy_solver(obj)
old.settings.mass = .22
obj.proxy_cloth.region = "Missing"
try:
    bpy.ops.object.build_proxy_cloth()
except RuntimeError:
    pass
assert old == proxy_solver(obj)
obj.proxy_cloth.region = "Fabric"
obj.proxy_cloth.detail = 'COARSE'
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
assert len(bpy.data.objects) == 1
proxy = obj
assert proxy_solver(proxy).settings.solver_method == 'XPBD'
assert abs(proxy_solver(proxy).settings.mass - .22) < 1e-5
obj.proxy_cloth.show_proxy = True
assert obj.proxy_cloth.show_proxy
obj.proxy_cloth.wire_color = (.8, .25, .04)
np.testing.assert_allclose(obj.proxy_cloth.wire_color[:], (.8, .25, .04))
assert not any(o.data == obj.proxy_cloth.cage for o in bpy.data.objects)
obj.proxy_cloth.enabled = False
assert not PHYSICS_PT_xcloth.poll(bpy.context) and not bpy.ops.screen.play_proxy_cloth.poll()
assert not proxy_solver(obj).show_render
assert not proxy_solver(proxy).show_viewport
ref = positions(obj)
scene.frame_set(20)
np.testing.assert_allclose((positions(obj) - ref)[:, 2], .1, atol=.0001)
scene.frame_set(1)
with tempfile.TemporaryDirectory() as tmp:
    path = str(Path(tmp) / "cloth.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    obj = bpy.context.object
    scene = bpy.context.scene
    assert not obj.proxy_cloth.enabled and not PHYSICS_PT_xcloth.poll(bpy.context)
    assert bpy.ops.object.remove_proxy_cloth.poll() and not bpy.ops.object.add_proxy_cloth.poll()
    obj.proxy_cloth.enabled = True
    proxy = obj
    assert not proxy.hide_get() and obj.proxy_cloth.region == 'Fabric'
    assert abs(proxy_solver(proxy).settings.mass - .22) < 1e-5
    assert proxy_solver(obj).show_viewport and proxy_solver(obj).show_render
    simulate()
assert bpy.ops.object.remove_proxy_cloth() == {'FINISHED'}
assert not PHYSICS_PT_xcloth.poll(bpy.context) and bpy.ops.object.add_proxy_cloth.poll()
assert len(bpy.data.objects) == len(bpy.data.meshes) == 1 and not bpy.data.node_groups
assert obj.data.shape_keys and obj.vertex_groups.get("Seam")
print("PASS: reduced cloth, animated pins, painted boundary, rebuild, save/reload and removal")

# Two offset skins, different diagonals on the back, with a closed thickness rim.
def sheet_grid(size, z, start, reverse=False):
    vertices = [(i/(size-1), j/(size-1), z) for j in range(size) for i in range(size)]
    faces = []
    for j in range(size-1):
        for i in range(size-1):
            a = start + j*size+i
            b, c, d = a+1, a+size+1, a+size
            faces.extend(((a,d,b),(b,d,c)) if reverse else ((a,b,c),(a,c,d)))
    return vertices, faces


def cloth_object(verts, faces):
    data = bpy.data.meshes.new("Cloth shells")
    data.from_pydata(verts, [], faces)
    data.update()
    ob = bpy.data.objects.new("Cloth shells", data)
    scene.collection.objects.link(ob)
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    vg = ob.vertex_groups.new(name="Simulate")
    vg.add(list(range(len(verts))), 1., 'REPLACE')
    ob.proxy_cloth.enabled = True
    ob.proxy_cloth.region = vg.name
    ob.proxy_cloth.detail = 'ORIGINAL'
    return ob


size = 11
count = size**2
thick = .006
front, faces = sheet_grid(size, thick/2, 0)
back, second = sheet_grid(size, -thick/2, count, True)
rim = []
boundary = [*range(size), *range(2*size-1,count,size), *range(count-2,count-size-1,-1), *range(count-2*size,0,-size)]
for a,b in zip(boundary, boundary[1:]+boundary[:1]):
    rim.append((a,a+count,b+count,b))
cloth_obj = cloth_object(front+back, faces+second+rim)
pin = cloth_obj.vertex_groups.new(name="Pins on back")
pin.add(list(range(count,count+size)), 1., 'REPLACE')
cloth_obj.proxy_cloth.pins = pin.name
scene.frame_set(1)
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
bind = cloth_obj.proxy_cloth
proxy = cloth_obj
assert bind['paired_sheets'] == 1
assert len(proxy.proxy_cloth.cage.vertices) == count and len(proxy.proxy_cloth.cage.polygons) == len(faces)
np.testing.assert_allclose(cage_positions(proxy)[:,2], 0., atol=1.e-6)
assert len(cloth_obj.data.vertices) == 2*count
for frame in range(1, 25):
    scene.frame_set(frame)
pos = positions(cloth_obj)
gap = pos[:count] - pos[count:]
np.testing.assert_allclose(np.linalg.norm(gap, axis=1), thick, atol=1.e-4)
assert np.max(np.abs(gap[:,:2])) > thick*.25, 'Thickness should turn with the simulated sheet'
np.testing.assert_allclose(pos[count:count+size], back[:size], atol=.0001)
scene.frame_set(1)
cloth_obj.proxy_cloth.merge_layers = False
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
assert len(cloth_obj.proxy_cloth.cage.vertices) == 2*count

# Unequal tessellations need a face binding for vertices without a partner.
# A disconnected parallel panel beyond the gap remains a separate simulation island.
from _xblender_cloth_layers import cloth_binding
from collections import Counter
front, faces = sheet_grid(10, thick/2, 0)
back, second = sheet_grid(7, -thick/2, len(front), True)
third, far_faces = sheet_grid(7, -.25, len(front)+len(back), True)
verts = front+back+third
uneven = cloth_object(verts, faces+second+far_faces)
weights = np.ones(len(verts))
def binding(gap_limit):
    return cloth_binding(uneven, weights, None, np.array(verts), 'ORIGINAL', True, gap_limit)
region, _, _, ids, bary, _, sheets = binding(.01)
assert sheets == 1 and len(region.ids) == len(front)+len(third)
np.testing.assert_allclose(bary.sum(axis=1), 1., atol=1e-6)
reconstructed = (np.array(verts)[region.ids[ids]] * bary[:,:,None]).sum(axis=1)
np.testing.assert_allclose(reconstructed[:,:2], np.array(verts)[:,:2], atol=1e-5)
assert binding(.001)[-1] == 0
edge_users = Counter(tuple(sorted((a,b))) for face in region.faces for a,b in zip(face,np.roll(face,-1)))
assert max(edge_users.values()) == 2
print("PASS: single open proxy from a closed rim, rotating thickness, back-side pins, different tessellations and separate panels")

# Splitting the lining's seam vertices for UVs must not split its pairing vote.
seamed_back = []
seamed_faces = []
for face in second:
    start = len(front) + len(seamed_back)
    seamed_back.extend(back[v-len(front)] for v in face)
    seamed_faces.append((start,start+1,start+2))
seamed = cloth_object(front+seamed_back, faces+seamed_faces)
coords = np.array(front+seamed_back)
r, _, _, _, mapped_weights, _, pairs = cloth_binding(
    seamed, np.ones(len(coords)), None, coords, 'ORIGINAL', True, .01)
assert pairs == 1 and len(r.ids) == len(front)
np.testing.assert_allclose(mapped_weights.sum(axis=1), 1., atol=1e-6)
print("PASS: UV-split lining maps to the continuous outer sheet")

# A free patch falls on a static collider. The same XPBD simulation without
# contacts passes through it. Unrelated native cloth retains its original solver.
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.mesh.primitive_plane_add(size=4)
floor = bpy.context.object
floor.modifiers.new("Floor", 'COLLISION')
bpy.ops.mesh.primitive_grid_add(x_subdivisions=7, y_subdivisions=7, size=.6, location=(0, 0, .15))
patch = bpy.context.object
cloth = patch.modifiers.new("Test cloth", 'CLOTH')
assert cloth.settings.solver_method == 'IMPLICIT'
cloth.settings.solver_method = 'XPBD'
scene = bpy.context.scene
for collision in (True, False):
    cloth.collision_settings.use_collision = collision
    scene.frame_set(1)
    for f in range(2, 31):
        scene.frame_set(f)
    z = positions(patch)[:, 2] + patch.location.z
    assert np.isfinite(z).all()
    if collision:
        assert z.min() > -.025 and z.mean() < .1, z
    else:
        assert z.max() < -.1, z
print("PASS: XPBD ground contact and unconstrained fall")

# XPBD time is scene seconds: half a second of free fall drops as far at 24 fps as at 60 fps,
# close to g t^2 / 2, instead of 6.25 times farther at 60 fps.
cloth.collision_settings.use_collision = False
drops = {}
for fps in (24, 60):
    scene.render.fps = fps
    cloth.settings.quality = cloth.settings.quality  # Changing the frame rate keeps stale cache frames.
    scene.frame_set(1)
    start = positions(patch)[:, 2].mean()
    for f in range(2, 2 + fps // 2):
        scene.frame_set(f)
    drops[fps] = start - positions(patch)[:, 2].mean()
assert abs(drops[24] - drops[60]) < .05 * drops[60], drops
assert .9 < drops[60] < 1.3, drops
scene.render.fps = 24
cloth.collision_settings.use_collision = True
print(f"PASS: XPBD falls {drops[24]:.3f} m at 24 fps and {drops[60]:.3f} m at 60 fps in half a second")

cloth.collision_settings.use_collision = True
floor.location.z = 0
floor.keyframe_insert(data_path='location', frame=1)
floor.keyframe_insert(data_path='location', frame=20)
floor.location.z = .15
floor.keyframe_insert(data_path='location', frame=45)
for f in range(1, 46):
    scene.frame_set(f)
    z = positions(patch)[:, 2] + patch.location.z
    assert np.isfinite(z).all() and z.min() > floor.location.z - .025, (f, z.min())
assert z.mean() > .125
print("PASS: contact follows a moving collider through multiple XPBD substeps")

# A fitted garment can start well outside the body yet inside the generic
# 15 mm cloth shell. It should remain at rest until gravity or real contact acts.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.use_gravity = False
bpy.ops.mesh.primitive_plane_add(size=1)
body = bpy.context.object
body.modifiers.new("Body", 'COLLISION')
body.collision.thickness_outer = .001
bpy.ops.mesh.primitive_grid_add(x_subdivisions=9, y_subdivisions=9, size=.08, location=(0, 0, .005))
obj = bpy.context.object
obj.scale.x = 1.5
vg = obj.vertex_groups.new(name="Fabric")
vg.add(list(range(len(obj.data.vertices))), 1., 'REPLACE')
obj.proxy_cloth.enabled = True
obj.proxy_cloth.region, obj.proxy_cloth.detail = vg.name, 'ORIGINAL'
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
proxy = obj
cloth = proxy_solver(proxy)
assert proxy.proxy_cloth.auto_collision_distance and .001 <= cloth.collision_settings.distance_min < .003

def startup_travel():
    scene.frame_set(1)
    rest = cage_positions(proxy)
    peak = 0.
    for f in range(2, 11):
        scene.frame_set(f)
        peak = max(peak, float(np.linalg.norm(cage_positions(proxy) - rest, axis=1).max()))
    scene.frame_set(1)
    return peak

assert startup_travel() < .0001
proxy.proxy_cloth.auto_collision_distance = False
cloth.collision_settings.distance_min = .015
assert startup_travel() > .001
cloth.collision_settings.distance_min = .006
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
proxy = obj
assert not proxy.proxy_cloth.auto_collision_distance
assert abs(proxy_solver(proxy).collision_settings.distance_min - .006) < 1e-6
del proxy.proxy_cloth['auto_collision_distance']  # A legacy file with a custom margin.
from xblender_proxy_cloth import upgrade_proxies
upgrade_proxies(None)
assert not proxy.proxy_cloth.auto_collision_distance
assert abs(proxy_solver(proxy).collision_settings.distance_min - .006) < 1e-6
proxy.proxy_cloth.auto_collision_distance = True
assert startup_travel() < .0001
print("PASS: fitted proxy starts at rest; legacy and rebuilt custom collision distances are retained")

# Capsule authoring stays on the garment and must not allocate any scene resources.
import _xbone_collision as collision
import _xbone_collision_view as handles
from mathutils import Vector

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
bpy.ops.object.xbone_add(enter_editmode=True)
rig = bpy.context.object
joint = rig.data.edit_bones[0]
joint.name = "Thigh"
joint.head, joint.tail = (0., -.12, 0.), (0., .12, 0.)
child = rig.data.edit_bones.new("Knee")
child.head, child.tail = (0., .18, 0.), (0., .3, 0.)
child.parent = joint
rig.data.edit_bones.active = joint
bpy.ops.object.mode_set(mode='OBJECT')
assert bpy.ops.xbone.dynamics_edit(action='COLLIDER') == {'FINISHED'}
dyn = rig.xbone_dynamics.colliders[0]
assert dyn.bone == 'Thigh' and dyn.end == 'Knee'
vertices, faces = sheet_grid(7, 0., 0)
patch = cloth_object([((x - .5) * .04, (y - .5) * .04, .14) for x, y, _ in vertices], faces)
patch.modifiers.new("Cloth Rig", 'ARMATURE').object = rig
def counts():
    return tuple(len(ids) for ids in (bpy.data.objects, bpy.data.meshes, bpy.data.node_groups, bpy.data.collections))

before = counts()
assert bpy.ops.object.proxy_cloth_add_capsule() == {'FINISHED'}
assert counts() == before and bpy.context.object == patch
col = patch.proxy_cloth_capsules[0]
assert (col.bone, col.end, col.radius) == (dyn.bone, dyn.end, dyn.radius)
assert abs(col.radius - .06) < 1e-5 and abs(col.height - .3) < 1e-5
assert bpy.ops.object.proxy_cloth_capsule_list_edit(action='COPY') == {'FINISHED'}
copy = collision.cloth_selection(patch)
assert copy.collider_id != patch.proxy_cloth_capsules[0].collider_id and copy.radius == dyn.radius
copy.radius = .35
assert abs(patch.proxy_cloth_capsules[0].radius - .06) < 1e-5
assert bpy.ops.object.proxy_cloth_capsule_list_edit(action='REMOVE') == {'FINISHED'}
assert counts() == before and len(patch.proxy_cloth_capsules) == 1
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
col = collision.cloth_selection(patch)
col.radius = .09
col.separate_radii, col.end_radius = True, .1
assert bpy.ops.xbone.dynamics_adjust_capsule.poll()
ed = handles.CapsuleEdit(bpy.context, patch, col)
original = ed.snapshot()
ed.move('END', Vector((.02, .03, 0.)), Vector((1., 0., 0.)))
ed.set_radius(.11, end=True)
ed.record(original)
assert abs(col.end_radius - .11) < 1e-6 and abs(dyn.radius - .06) < 1e-5
ed.undo()
patch = ed.rig
rig = patch.proxy_cloth.capsule_armature
col = collision.cloth_selection(patch)
assert abs(col.end_radius - .1) < 1e-6
pose = rig.pose.bones['Thigh']
pose.keyframe_insert(data_path='location', frame=5)
pose.location.z += .045
pose.keyframe_insert(data_path='location', frame=10)
scene = bpy.context.scene
proxy = patch
cloth = proxy_solver(proxy)
patch.proxy_cloth.show_capsules = False
assert not bpy.ops.xbone.dynamics_adjust_capsule.poll()
for solver in ('XPBD', 'IMPLICIT'):
    cloth.settings.solver_method = solver
    for enabled in (True, False):
        cloth.collision_settings.use_collision = enabled
        scene.frame_set(1)
        for f in range(2, 11):
            scene.frame_set(f)
            if f == 5:
                settled = cage_positions(proxy)[:, 2].mean()
        z = cage_positions(proxy)[:, 2].mean()
        if enabled:
            assert .075 < settled < .12 and z > settled + .015, (solver, settled, z)
        else:
            assert z < 0., (solver, z)
cloth.collision_settings.use_collision = True
scene.frame_set(1)
before = counts()
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
assert counts() == before and len(patch.proxy_cloth_capsules) == 1
with tempfile.TemporaryDirectory() as tmp:
    path = str(Path(tmp) / "capsule-list.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    patch = bpy.context.object
    col = collision.cloth_selection(patch)
    assert col.end == "Knee" and abs(col.end_radius - .1) < 1e-6 and counts() == before
    rig = patch.proxy_cloth.capsule_armature
    rig.data.bones["Knee"].name = "Renamed Knee"
    assert col.end == "Renamed Knee"
print("PASS: entity-free capsule list, XBone initialization and handle undo, independent data, moving contact with both solvers, rebuild and reload")

# No vertex lies inside this capsule. Its surface intersects a coarse triangle
# between the vertices and affects only the garment which owns the list entry.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.use_gravity = False
triangle = [(-.4, -.3, .04), (.4, -.3, .04), (0., .6, .04)]
garments = []
for with_capsule in (False, True):
    garment = cloth_object(triangle, [(0, 1, 2)])
    assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
    if with_capsule:
        before = counts()
        assert bpy.ops.object.proxy_cloth_add_capsule() == {'FINISHED'} and counts() == before
        garment.proxy_cloth_capsules[0].radius = .08
    garments.append(garment)
scene.frame_set(1)
scene.frame_set(2)
np.testing.assert_allclose(positions(garments[0])[:, 2], .04, atol=1e-5)
assert positions(garments[1])[:, 2].mean() > .065
print("PASS: unrigged capsule supports the interior of a coarse cloth face and is isolated to its garment")

# The in-process player samples private render data. Background mode uses the
# same solver and cache without allocating an OS window.
import xblender_proxy_cloth as xcloth
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.frame_end = 14
verts, faces = sheet_grid(7, .25, 0)
owner = cloth_object(verts, faces)
initial_objects = set(bpy.data.objects)
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
assert set(bpy.data.objects) == initial_objects
cloth = proxy_solver(owner)
owner.proxy_cloth.simulation_mode = 'LIVE'
rest = positions(owner)
from unittest.mock import patch as patch_function
import subprocess

bpy.ops.mesh.primitive_cube_add()
detail = bpy.context.object
detail.name = "Render detail"
surface = detail.modifiers.new("Render Subdivision", 'SUBSURF')
surface.show_viewport = False
surface.render_levels = 1
material = bpy.data.materials.new("Preview image material")
detail.data.materials.append(material)
bpy.context.view_layer.objects.active = owner
source_objects = set(bpy.data.objects)
source_meshes = set(bpy.data.meshes)
source_path = bpy.data.filepath
source_dirty = bpy.data.is_dirty
calls = []
def save_callback(*_):
    calls.append(1)

bpy.app.handlers.save_pre.append(save_callback)
try:
    with patch_function.object(subprocess, 'Popen', side_effect=AssertionError("Preview started a process")):
        assert bpy.ops.object.proxy_cloth_preview() == {'FINISHED'}
        session = xcloth.mesh_player._session
        display = session.view.window.scene
        assert display != scene and bpy.context.scene == scene
        mesh = next(o.data for o in display.objects if o.name.startswith("Render detail"))
        assert len(mesh.polygons) == 24 and mesh.uv_layers and mesh.materials[0].name.startswith('Preview image material')
        out = next(o for o in display.objects if o.name.startswith('Cloth shells'))
        first_z = out.data.vertices[0].co.z
        for _ in range(session.end - session.start):
            session.tick(elapsed=session.period)
        assert out.data.vertices[0].co.z < first_z - .02
        session.tick(elapsed=session.period)
        assert session.frame == session.start and abs(out.data.vertices[0].co.z - first_z) < .0001
finally:
    bpy.app.handlers.save_pre.remove(save_callback)
    xcloth.mesh_player.shutdown()
assert not calls and bpy.data.filepath == source_path and scene.frame_current == 1
assert bpy.data.is_dirty == source_dirty
assert set(bpy.data.objects) == source_objects and set(bpy.data.meshes) == source_meshes
np.testing.assert_allclose(positions(owner), rest, atol=1e-5)
owner.proxy_cloth.enabled = False
assert xcloth._preview is None
np.testing.assert_allclose(positions(owner), rest, atol=1e-5)
owner.proxy_cloth.enabled = True
owner.proxy_cloth.simulation_mode = 'TIMELINE'
assert bpy.ops.object.proxy_cloth_preview() == {'FINISHED'}
scene.frame_set(8)
sample = positions(owner)
scene.frame_set(3)
for f in range(4, 9):
    scene.frame_set(f)
np.testing.assert_allclose(positions(owner), sample, atol=1e-5)
assert sample[:, 2].mean() < rest[:, 2].mean() - .08
assert bpy.ops.object.proxy_cloth_bake() == {'FINISHED'}
assert xcloth._preview is None and cloth.point_cache.is_baked
scene.frame_set(8)
np.testing.assert_allclose(positions(owner), sample, atol=1e-4)
owner.proxy_cloth.enabled = False
np.testing.assert_allclose(positions(owner), rest, atol=1e-5)
assert cloth.point_cache.is_baked
owner.proxy_cloth.enabled = True
scene.frame_set(7)
scene.frame_set(8)
np.testing.assert_allclose(positions(owner), sample, atol=1e-4)
with tempfile.TemporaryDirectory() as tmp:
    path = str(Path(tmp) / "baked-cloth.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    owner = bpy.context.object
    cache = proxy_solver(owner).point_cache
    assert cache.is_baked
    bpy.context.scene.frame_set(12)
    bpy.context.scene.frame_set(8)
    np.testing.assert_allclose(positions(owner), sample, atol=1e-4)
    with bpy.context.temp_override(point_cache=cache):
        assert bpy.ops.ptcache.free_bake() == {'FINISHED'}
    assert not cache.is_baked
print("PASS: independent render-mesh window, surface wire overlay, persistent view navigation, cached playback, timeline seeks and baked reload")

# The cloth handler runs before XBone's. During a timeline preview it poses the dynamic
# bones for the frame first, so the cloth never steps against the previous frame's pose.
import sys
owner = bpy.context.object
owner.proxy_cloth.simulation_mode = 'TIMELINE'
assert bpy.ops.object.proxy_cloth_preview() == {'FINISHED'}
handlers = [h.__module__ for h in bpy.app.handlers.frame_change_post]
assert handlers.index("xblender_proxy_cloth") < handlers.index("xbone_dynamics"), handlers
order = []
with patch_function.object(sys.modules["xbone_dynamics"], "timeline_frame", lambda *_: order.append("xbone")), \
        patch_function.object(xcloth.ClothPreview, "seek", lambda _self: order.append("cloth")):
    xcloth.preview_frame(bpy.context.scene)
assert order == ["xbone", "cloth"], order
xcloth.stop_preview()
print("PASS: timeline preview poses XBone dynamics before stepping the cloth")

# A simulation group from the bones a cloth replaces: their share of each vertex's skin weights.
bpy.ops.wm.read_factory_settings(use_empty=True)
arm = bpy.data.armatures.new("Body")
rig = bpy.data.objects.new("Body", arm)
bpy.context.scene.collection.objects.link(rig)
bpy.context.view_layer.objects.active = rig
bpy.ops.object.mode_set(mode='EDIT')
for name, z in (("spine", 0.), ("flap_1", -.2), ("flap_2", -.4)):
    bone = arm.edit_bones.new(name)
    bone.head, bone.tail = (0, 0, z), (0, 0, z - .2)
bpy.ops.object.mode_set(mode='OBJECT')
bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=5, size=1.)
flap = bpy.context.object
flap.modifiers.new("Body", 'ARMATURE').object = rig
groups = {n: flap.vertex_groups.new(name=n) for n in ("spine", "flap_1", "flap_2")}
flap.vertex_groups.new(name="Unrelated").add(range(len(flap.data.vertices)), 1., 'REPLACE')
expected = []
for v in flap.data.vertices:
    share = float(np.clip(.5 - v.co.y, 0., 1.))  # top row on the spine, bottom row on the flap bones
    groups["spine"].add([v.index], 1. - share, 'REPLACE')
    groups["flap_1"].add([v.index], .25 * share, 'REPLACE')
    groups["flap_2"].add([v.index], .75 * share, 'REPLACE')
    expected.append(share)
flap.proxy_cloth.enabled = True
try:
    bpy.ops.object.proxy_cloth_region_from_bones(prefix="none_")
    raise AssertionError("A prefix without bones made a region")
except RuntimeError as exc:
    assert "No bone" in str(exc)
assert bpy.ops.object.proxy_cloth_region_from_bones(prefix="flap_") == {'FINISHED'}
assert flap.proxy_cloth.region == "flap Cloth"
group = flap.vertex_groups["flap Cloth"]
got = [next((e.weight for e in v.groups if e.group == group.index), 0.) for v in flap.data.vertices]
np.testing.assert_allclose(got, expected, atol=1e-3)
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
print("PASS: region from bone weights normalizes the replaced bones' share of skin weights")

# A garment that rides on another proxy cloth: the leader publishes its displacement after its
# late Armature, and the follower's pinned part moves exactly with it before its own simulation.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
arm = bpy.data.armatures.new("Body")
rig = bpy.data.objects.new("Body", arm)
scene.collection.objects.link(rig)
bpy.context.view_layer.objects.active = rig
bpy.ops.object.mode_set(mode='EDIT')
bone = arm.edit_bones.new("chest")
bone.head, bone.tail = (0, 0, 0), (0, 0, .2)
bpy.ops.object.mode_set(mode='OBJECT')


def garment(name, size, z, cuts):
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=cuts, y_subdivisions=cuts, size=size, location=(0, 0, z))
    ob = bpy.context.object
    ob.name = name
    bpy.ops.object.transform_apply(location=True)
    ob.vertex_groups.new(name="chest").add(range(len(ob.data.vertices)), 1., 'REPLACE')
    ob.modifiers.new("Smooth", 'SUBSURF').levels = 0
    ob.modifiers.new("Body", 'ARMATURE').object = rig
    return ob


shirt = garment("Shirt", 1., 0., 13)
scarf = garment("Scarf", .3, .004, 7)
fabric = shirt.vertex_groups.new(name="Fabric")
fabric.add([v.index for v in shirt.data.vertices if v.co.y < .45], 1., 'REPLACE')
swing = scarf.vertex_groups.new(name="Swing")
swing.add([v.index for v in scarf.data.vertices if v.co.x > .05], 1., 'REPLACE')
for ob, group in ((shirt, fabric), (scarf, swing)):
    bpy.context.view_layer.objects.active = ob
    assert bpy.ops.object.add_proxy_cloth() == {'FINISHED'}
    ob.proxy_cloth.region = group.name
scarf.proxy_cloth.follow = shirt
try:
    bpy.ops.object.build_proxy_cloth()
    raise AssertionError("Followed an unbuilt cloth")
except RuntimeError as exc:
    assert "Build the proxy cloth to ride on first" in str(exc)
bpy.context.view_layer.objects.active = shirt
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
bpy.context.view_layer.objects.active = scarf
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
assert [m.name for m in scarf.modifiers][0] == "Ride On Cloth"
rest_scarf = positions(scarf)
pinned = np.array([v.co.x <= .05 for v in scarf.data.vertices])
scene.frame_set(1)
for f in range(2, 13):
    scene.frame_set(f)
dg = bpy.context.evaluated_depsgraph_get()
offset = shirt.evaluated_get(dg).data.attributes["proxy_cloth_offset"]
lead = np.array([a.vector for a in offset.data])
ids = np.stack([[a.value for a in scarf.data.attributes[k].data] for k in
                (".proxy_cloth_follow_0", ".proxy_cloth_follow_1", ".proxy_cloth_follow_2")], 1)
weights = np.array([a.vector for a in scarf.data.attributes[".proxy_cloth_follow_weights"].data])
expected = rest_scarf + (lead[ids] * weights[:, :, None]).sum(1)
moved = positions(scarf)
assert lead[:, 2].min() < -.05, lead[:, 2].min()
np.testing.assert_allclose(moved[pinned], expected[pinned], atol=2e-4)
assert (rest_scarf[pinned, 2] - moved[pinned, 2]).max() > .02
assert np.isfinite(moved).all() and moved[~pinned, 2].mean() < rest_scarf[~pinned, 2].mean() - .02
scarf.proxy_cloth.follow = None
assert bpy.ops.object.build_proxy_cloth() == {'FINISHED'}
assert "Ride On Cloth" not in scarf.modifiers and ".proxy_cloth_follow_0" not in scarf.data.attributes
print("PASS: a follower cloth rides on its leader's published displacement and unbinds on rebuild")

# A lining that continues past its outer layer and turns away, as at an opening, still pairs.
# Its continuation reattaches to the kept side with a consistent winding.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
from collections import Counter
from _xblender_cloth_layers import cloth_binding
size, count, thick = 9, 81, .0008
front, faces = sheet_grid(size, thick / 2, 0)
back, second = sheet_grid(size, -thick / 2, count, True)
turn = [(x, -.012, -.014) for x, _, _ in back[:size]]  # one row beyond the lining's y = 0 edge
start = 2 * count
for i in range(size - 1):
    a, b = count + i, count + i + 1
    second.append((b, start + i + 1, start + i))
    second.append((a, b, start + i))
verts = front + back + turn
lined = cloth_object(verts, faces + second)
weights = np.ones(len(verts))
region, partners, _, ids, bary, thickness, sheets = cloth_binding(
    lined, weights, None, np.array(verts), 'ORIGINAL', True, 0.)
assert sheets == 1, "The lining's continuation blocked the pairing"
assert len(region.ids) == count + size
edges = Counter(tuple(sorted((a, b))) for f in region.faces for a, b in zip(f, np.roll(f, -1)))
assert max(edges.values()) == 2
directed = Counter((a, b) for f in region.faces for a, b in zip(f, np.roll(f, -1)))
assert max(directed.values()) == 1, "Reattached faces wind against the kept side"
np.testing.assert_allclose(bary.sum(axis=1), 1., atol=1e-6)
print("PASS: a lining that turns away past its outer layer pairs and reattaches its continuation")
