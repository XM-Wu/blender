# SPDX-License-Identifier: GPL-2.0-or-later
"""Interchange with a Maya/ngSkinTools 2.4 export and all three transfer modes."""
import json
from pathlib import Path
import tempfile
from unittest.mock import patch

import bmesh
import bpy
import numpy as np
from bl_operators import skin_layers as skin


def make_mesh(name, points, faces, uvs):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, [], faces)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    mesh.uv_layers.new(name="map1").uv.foreach_set("vector", [c for loop in mesh.loops for c in uvs[loop.vertex_index]])
    obj.modifiers.new("Bind", 'ARMATURE').object = rig
    bpy.context.view_layer.objects.active = obj
    bpy.context.view_layer.update()
    return obj


def check(obj, expected, expected_mask):
    state = obj.skin_layers
    group, leaf, disabled = list(state.layers)[-3:]
    assert group.name == "Group" and group.is_group
    assert leaf.name == "Arm weights" and leaf.parent_key == disabled.parent_key == group.key
    assert not disabled.enabled and leaf.opacity == .75
    prefix = skin.layer_key(state, leaf) + "_"
    channel = obj.vertex_groups["Arm"].skin_channel
    np.testing.assert_allclose(skin.read_values(obj.data, prefix + str(channel)), expected, atol=1e-5)
    np.testing.assert_allclose(skin.read_values(obj.data, prefix + "mask"), expected_mask, atol=1e-5)
    return leaf


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.object.xbone_add(enter_editmode=True)
rig = bpy.context.object
root = rig.data.edit_bones.active
root.name = "Root"
arm = rig.data.edit_bones.new("Arm")
arm.head, arm.tail, arm.parent = (.2, -.4, .3), (.4, -.4, .3), root
bpy.ops.object.mode_set(mode='OBJECT')
source = make_mesh("Source", [(-.5, -.5, 0), (.5, -.5, 0), (-.5, .5, 0), (.5, .5, 0)],
                   [(0, 1, 2), (2, 1, 3)], [(0, 0), (1, 0), (0, 1), (1, 1)])
fixture = str(Path(__file__).with_name("skin_ngst2_quad.json"))
op = bpy.ops.paint.skin_import_layers
assert op(filepath=fixture, mode='vertexId') == {'FINISHED'}
check(source, [0, .3, .7, 1], [.1, .5, .7, .8])
sock = make_mesh("Sock", [(-.25, -.25, .3), (.5, -.5, 0), (-.5, .5, 0)], [(0, 1, 2)], [(0, 0)] * 3)
sock.modifiers.remove(sock.modifiers[0])
sock.skin_layers.transfer_source = source
map_object = bpy.ops.paint.skin_map_from_object
assert map_object() == {'FINISHED'} and skin.rig_modifier(sock).object == rig
assert "_skin_source" not in sock and not sock.skin_layers.layers
assert sock.vertex_groups["Arm"].weight(1) > 0
assert bpy.ops.paint.skin_source(layered=True) == {'FINISHED'}
sock.skin_layers.transfer_source = source
assert map_object() == {'FINISHED'}
assert len(sock.skin_layers.layers) < len(source.skin_layers.layers)
assert "Second" not in sock.skin_layers.layers
mapped_leaf = sock.skin_layers.layers["Arm weights"]
assert mapped_leaf.parent_key == sock.skin_layers.layers["Group"].key
prefix = skin.layer_key(sock.skin_layers, mapped_leaf) + "_"
np.testing.assert_allclose(skin.read_values(sock.data, prefix + str(sock.vertex_groups["Arm"].skin_channel)),
                           [.25, .3, .7], atol=1e-5)
np.testing.assert_allclose(skin.read_values(sock.data, prefix + "mask"), [.35, .5, .7], atol=1e-5)
# Native weights can be sampled without initializing layers on the source.
native = make_mesh("Native", [(-.5, -.5, 0), (.5, -.5, 0), (-.5, .5, 0)], [(0, 1, 2)], [(0, 0)] * 3)
native.vertex_groups.new(name="Arm").add([1], 1, 'REPLACE')
bpy.context.view_layer.objects.active = sock
sock.skin_layers.transfer_source = native
assert map_object() == {'FINISHED'} and not native.skin_layers.prefix
layer, = sock.skin_layers.layers
assert layer.name == native.name
key = skin.layer_key(sock.skin_layers, layer) + "_" + str(sock.vertex_groups["Arm"].skin_channel)
np.testing.assert_allclose(skin.read_values(sock.data, key), [.25, 1, 0], atol=1e-5)
bpy.context.view_layer.objects.active = source
with tempfile.TemporaryDirectory() as temp:
    path = str(Path(temp) / "roundtrip.json")
    assert bpy.ops.paint.skin_export_layers(filepath=path) == {'FINISHED'}
    data = json.loads(Path(path).read_text())
    assert data["mesh"]["vertPositions"] == json.loads(Path(fixture).read_text())["mesh"]["vertPositions"]
    assert any(i["path"] == "|Root|Arm" for i in data["influences"])
    assert op(filepath=path, mode='vertexId') == {'FINISHED'}
    assert len(source.skin_layers.layers) == 10  # existing five + imported five
    check(source, [0, .3, .7, 1], [.1, .5, .7, .8])
    dest = make_mesh("Destination", [(-.25, -.25, .3), (.5, -.5, 0), (-.5, .5, 0)], [(0, 1, 2)],
                     [(.75, .75), (0, 1), (1, 0)])
    assert op(filepath=path, mode='closestPoint') == {'FINISHED'}
    check(dest, [.25, .3, .7], [.35, .5, .7])
    assert op(filepath=path, mode='uvSpace') == {'FINISHED'}
    check(dest, [.75, .7, .3], [.70, .7, .5])
    assert op(filepath=fixture, mode='uvSpace', source_uv_mesh=source.name) == {'FINISHED'}
    check(dest, [.75, .7, .3], [.70, .7, .5])
    n = len(dest.skin_layers.layers)
    for invalid in (dict(filepath=path, mode='vertexId'), dict(filepath=fixture, mode='uvSpace')):
        try:
            result = op(**invalid)
        except RuntimeError:
            result = {'CANCELLED'}
        assert result == {'CANCELLED'} and len(dest.skin_layers.layers) == n
    data["layers"][-1]["parentId"] = 999
    Path(path).write_text(json.dumps(data))
    try:
        result = op(filepath=path, mode='closestPoint')
    except RuntimeError:
        result = {'CANCELLED'}
    assert result == {'CANCELLED'} and len(dest.skin_layers.layers) == n
    # Stacked UV islands: pick the spatially corresponding island even though
    # both source triangles have exactly the same UV coordinates.
    from bl_operators import skin_layers_io as io
    stacked = {"mesh": {"triangles": [0, 1, 2, 3, 4, 5],
                        "vertPositions": [0, 0, 0, 100, 0, 0, 0, 0, -100, 0, 100, 0, 100, 100, 0, 0, 100, -100]},
               "xblender": {"triangleUVs": [0, 0, 1, 0, 0, 1] * 2}}
    upper = make_mesh("Upper island", [(0, 0, 1), (1, 0, 1), (0, 1, 1)], [(0, 1, 2)], [(0, 0), (1, 0), (0, 1)])
    count, mapping = io.vertex_map(stacked, upper, 'uvSpace', 100, None)
    np.testing.assert_allclose(io.transfer([0, 0, 0, 1, 1, 1], count, mapping), 1)
    # A rejected mesh write cannot leave half the layers or initialize an empty target.
    plan = io.plan_import(json.loads(Path(fixture).read_text()), upper, 'closestPoint', 100, None)
    real_write = skin.write_values

    def interrupted(mesh, key, values):
        if key.endswith("_mask") and len(upper.skin_layers.layers) == 3:
            raise RuntimeError("test interrupted write")
        real_write(mesh, key, values)
    attr_names = set(upper.data.attributes.keys())
    with patch.object(skin, 'write_values', interrupted):
        try:
            io.append_layers(bpy.context, upper, plan)
        except RuntimeError as error:
            assert str(error) == "test interrupted write"
        else:
            assert False, "Expected an interrupted import"
    assert not upper.skin_layers.prefix and not upper.skin_layers.layers and not upper.vertex_groups
    assert attr_names == set(upper.data.attributes.keys())
    edited = make_mesh("Edit and reimport", [v.co[:] for v in source.data.vertices],
                       [p.vertices[:] for p in source.data.polygons], [(0, 0), (1, 0), (0, 1), (1, 1)])
    assert op(filepath=fixture, mode='vertexId') == {'FINISHED'}
    backup = str(Path(temp) / "before-edit.json")
    assert bpy.ops.paint.skin_export_layers(filepath=backup) == {'FINISHED'}
    initial_names = [layer.name for layer in edited.skin_layers.layers]
    bm = bmesh.new()
    bm.from_mesh(edited.data)
    bmesh.ops.poke(bm, faces=list(bm.faces))
    bm.to_mesh(edited.data)
    bm.free()
    assert skin.topology_error(edited) and len(edited.data.vertices) == 6
    locked_ops = (bpy.ops.paint.skin_layer_edit, bpy.ops.paint.skin_layer_drop,
                  bpy.ops.paint.skin_flood, bpy.ops.paint.skin_weight_edge, bpy.ops.paint.skin_pick,
                  bpy.ops.paint.skin_closest, bpy.ops.paint.skin_mirror, bpy.ops.paint.skin_bake,
                  bpy.ops.paint.skin_map_from_object, bpy.ops.paint.skin_layer_stroke)
    assert "_skin_source" in edited and skin.active_topology_error(edited)
    assert not any(op.poll() for op in locked_ops)
    assert bpy.ops.paint.skin_rebuild_layers.poll() and bpy.ops.paint.skin_import_layers.poll()
    current = str(Path(temp) / "after-edit.json")
    assert bpy.ops.paint.skin_export_layers(filepath=current) == {'FINISHED'}
    snapshot = json.loads(Path(current).read_text())
    assert len(snapshot["mesh"]["vertPositions"]) == 18
    assert all(len(node["mask"]) == 6 for node in snapshot["layers"])
    old_prefix = edited.skin_layers.prefix
    stale_plan = io.plan_import(json.loads(Path(backup).read_text()), edited, 'closestPoint', 100, None)
    before_attrs = set(edited.data.attributes.keys())
    with patch.object(skin, 'write_values', side_effect=RuntimeError("interrupted recovery")):
        try:
            io.append_layers(bpy.context, edited, stale_plan)
        except RuntimeError as error:
            assert str(error) == "interrupted recovery"
        else:
            assert False, "Expected a failed topology recovery"
    assert edited.skin_layers.prefix == old_prefix and skin.topology_error(edited)
    assert before_attrs == set(edited.data.attributes.keys())
    assert [l.name for l in edited.skin_layers.layers] == initial_names
    sibling = edited.copy()
    bpy.context.collection.objects.link(sibling)
    edited.skin_layers.index = initial_names.index("Arm weights")
    edited.data.use_paint_mask = True
    for face in edited.data.polygons:
        face.select = False
    assert not skin.paintable_vertices(edited.data).any()
    assert bpy.ops.paint.skin_source(layered=False) == {'FINISHED'}
    assert op(filepath=backup, mode='closestPoint') == {'FINISHED'}
    assert edited["_skin_source"] == edited.skin_layers.prefix
    assert not skin.active_topology_error(edited) and bpy.ops.paint.skin_layer_edit.poll()
    assert not skin.topology_error(edited) and edited.skin_layers.vertex_count == edited["_skin_vertex_count"] == 6
    assert not edited.data.use_paint_mask and skin.paintable_vertices(edited.data).all()
    assert skin.current_layer(edited.skin_layers).name == "Arm weights"
    assert skin.topology_error(sibling) and old_prefix in sibling.data.attributes
    assert [l.name for l in edited.skin_layers.layers] == initial_names
    def check_interpolated():
        x, y = np.array([v.co[:2] for v in edited.data.vertices]).T + .5
        check(edited, .3*x + .7*y, .1 + .4*x + .6*y - .3*np.maximum(0, x+y-1))
    check_interpolated()
    # Existing layers follow a reorder. An external file still needs matching vertex order.
    before_reorder = str(Path(temp) / "before-reorder.json")
    assert bpy.ops.paint.skin_export_layers(filepath=before_reorder) == {'FINISHED'}
    bm = bmesh.new()
    bm.from_mesh(edited.data)
    bm.verts.sort(key=lambda v: -v.index)
    bm.to_mesh(edited.data)
    bm.free()
    assert not skin.topology_error(edited)
    check_interpolated()
    try:
        op(filepath=before_reorder, mode='vertexId')
    except RuntimeError as error:
        assert "Vertex order cannot be verified" in str(error)
    else:
        raise AssertionError("Index import accepted a reordered mesh")
    edited.data.use_paint_mask_vertex = True
    for i, vertex in enumerate(edited.data.vertices):
        vertex.select = i == 0
    assert op(filepath=backup, mode='uvSpace', replace_existing=True) == {'FINISHED'}
    assert not skin.topology_error(edited)
    assert [l.name for l in edited.skin_layers.layers] == initial_names
    check_interpolated()
    assert edited.data.use_paint_mask_vertex and np.flatnonzero(skin.paintable_vertices(edited.data)).tolist() == [0]
    edited.data.vertices[0].select = False
    assert op(filepath=backup, mode='closestPoint', replace_existing=True)
    assert not edited.data.use_paint_mask_vertex == {'FINISHED'}
    assert [l.name for l in edited.skin_layers.layers] == initial_names

    # Invalidate an already drawn Skin Tools stack without switching modes or changing the count.
    assert not skin.active_topology_error(edited)
    stale = edited.skin_layers.prefix
    edited.data.attributes[stale].data[0].value = 0
    edited.data.update()
    bpy.context.view_layer.update()
    assert skin.active_topology_error(edited) and not bpy.ops.paint.skin_layer_edit.poll()
    arm_group = edited.vertex_groups["Arm"]
    arm_group.add([0], .625, 'REPLACE')
    native = skin.native_weights(edited, {arm_group.index: "Arm"})["Arm"]
    edited["_skin_muted"] = {str(arm_group.skin_channel): True}
    assert bpy.ops.paint.skin_rebuild_layers() == {'FINISHED'}
    assert list(edited.skin_layers.layers.keys()) == ["Base"]
    assert edited["_skin_source"] == edited.skin_layers.prefix != stale
    assert not skin.topology_error(edited) and "_skin_muted" not in edited
    assert not skin.active_topology_error(edited) and bpy.ops.paint.skin_layer_edit.poll()
    assert stale not in edited.data.attributes and old_prefix in sibling.data.attributes
    base = skin.layer_key(edited.skin_layers, skin.current_layer(edited.skin_layers))
    np.testing.assert_allclose(skin.read_values(edited.data, base + "_" + str(arm_group.skin_channel)), native)
    assert bpy.ops.paint.skin_source(layered=False) == {'FINISHED'}
    assert bpy.ops.paint.skin_source(layered=True) == {'FINISHED'}
# A mirrored garment has no authored vertices on its second side. Its evaluated
# channels must drive the opposite leg, even if only the first source group exists.
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.object.xbone_add(enter_editmode=True)
rig = bpy.context.object
left = rig.data.edit_bones.active
left.name = "Leg.L"
left.head, left.tail = (1, 0, 0), (1, 1, 0)
right = rig.data.edit_bones.new("Leg.R")
right.head, right.tail = (-1, 0, 0), (-1, 1, 0)
bpy.ops.object.mode_set(mode='OBJECT')
points = [(0, 0, 0), (1, 0, 0), (1, 1, 0)]
body = make_mesh("Body", points, [(0, 1, 2)], [(0, 0)] * 3)
body.vertex_groups.new(name="Leg.L").add([0, 1, 2], 1, 'REPLACE')
sock = make_mesh("Mirrored Sock", points, [(0, 1, 2)], [(0, 0)] * 3)
sock.modifiers.remove(sock.modifiers[0])
mirror = sock.modifiers.new("Mirror", 'MIRROR')
wrap = sock.modifiers.new("Body surface", 'SHRINKWRAP')
wrap.target = body
wrap.show_viewport = False
sock.skin_layers.transfer_source = body
assert map_object() == {'FINISHED'}
assert [m.type for m in sock.modifiers] == ['MIRROR', 'ARMATURE', 'SHRINKWRAP']
assert "Leg.R" in sock.vertex_groups and "_skin_source" not in sock
rig.pose.bones["Leg.L"].location.z = 1
rig.pose.bones["Leg.R"].location.z = 3
bpy.context.view_layer.update()
def garment_points():
    evaluated = sock.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return [(v.co.x, v.co.z) for v in evaluated.data.vertices]

weights_on = garment_points()
assert len(weights_on) == 5
for x, z in weights_on:
    assert abs(z - (3 if x < 0 else 1 if x > 0 else 2)) < 1e-5, (x, z)
mirror.use_mirror_vertex_groups = False
bpy.context.view_layer.update()
np.testing.assert_allclose([z for x, z in garment_points()], 1, atol=1e-5)
print("Skin layer IO, nearest-surface transfer and mirrored garment deformation passed")
