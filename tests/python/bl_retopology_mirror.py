# SPDX-License-Identifier: GPL-2.0-or-later
"""Native Retopo Mesh mirror evaluation, seam clamping, file persistence and application."""
from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
import json
from mathutils import Vector
from bl_operators import retopology_mirror as mirror


def evaluated(obj):
    bpy.context.view_layer.update()
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def near(a, b):
    return (Vector(a) - Vector(b)).length < 1e-5


def test():
    source = bpy.context.active_object
    src_coords = [v.co[:] for v in source.data.vertices]
    assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
    owner = bpy.context.active_object
    mesh = owner.data
    mesh.from_pydata([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)], [], [(0, 1, 2, 3)])
    mesh.update()
    obj_count, data_count = len(bpy.data.objects), len(bpy.data.meshes)

    assert not mirror.modifier(owner)
    assert bpy.ops.retopology.mirror_add() == {'FINISHED'}
    mod = mirror.modifier(owner)
    assert mod.type == 'MIRROR' and mod.use_axis[:] == (True, False, False)
    assert mod.use_clip and mod.use_mirror_merge
    assert not bpy.ops.retopology.mirror_add.poll()
    result = evaluated(owner)
    assert len(result.vertices) == 6 and len(result.polygons) == 2
    assert len(mesh.vertices) == 4 and len(mesh.polygons) == 1
    assert len(bpy.data.objects) == obj_count and len(bpy.data.meshes) == data_count
    assert any(near(v.co, (-1, 1, 0)) for v in result.vertices)
    assert [v.co[:] for v in source.data.vertices] == src_coords
    assert not mirror.base_face_at(owner, Vector((-.5, .5, 1)), Vector((0, 0, -1)))[0]
    assert mirror.base_face_at(owner, Vector((.5, .5, 1)), Vector((0, 0, -1)))[0]

    mod.use_axis[1] = True
    result = evaluated(owner)
    assert len(result.vertices) == 9 and len(result.polygons) == 4
    assert near(mirror.clip_context(owner).point(Vector((-.2, -.3, 0)), Vector((.3, .2, 0))), (0, 0, 0))
    mod.use_axis[1] = False
    mod.use_mirror_merge = False
    assert len(evaluated(owner).vertices) == 8
    mod.use_axis = (True, True, True)
    assert len(evaluated(owner).vertices) == 32
    mod.use_axis = (True, False, False)
    mod.use_mirror_merge = True
    mod.merge_threshold = .02
    assert near(mirror.clip_context(owner).point(Vector((.015, 8, 2))), (0, 8, 2))
    assert near(mirror.clip_context(owner).point(Vector((.22, 3, 0)), Vector((0, 4, 0))), (0, 3, 0))

    pivot = bpy.data.objects.new("Retopology Test Plane", None)
    bpy.context.collection.objects.link(pivot)
    owner.location = (3, -1, 4)
    owner.scale = (2, 3, .5)
    pivot.location = (7, 5, 2)
    pivot.rotation_euler.z = pi / 2
    mod.mirror_object = pivot
    evaluated(owner)
    from_plane = owner.matrix_world.inverted() @ pivot.matrix_world
    original = from_plane @ Vector((1, .75, 2))
    proposed = from_plane @ Vector((-1, .25, 3))
    expected = from_plane @ Vector((0, .25, 3))
    assert near(mirror.clip_context(owner).point(proposed, original), expected)
    assert near(mirror.clip_context(owner).point(from_plane @ Vector((.005, .25, 3))), expected)
    mod.use_clip = False
    assert near(mirror.clip_context(owner).point(proposed, original), proposed)
    mod.use_clip = True
    mod.show_viewport = False
    assert near(mirror.clip_context(owner).point(proposed, original), proposed)
    mod.show_viewport = True
    mod_name, obj_name, pivot_name = mod.name, owner.name, pivot.name
    with TemporaryDirectory() as folder:
        path = str(Path(folder) / "retopo-mirror.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
    owner = bpy.data.objects[obj_name]
    mod = mirror.modifier(owner)
    assert mod.name == mod_name and mod.mirror_object == bpy.data.objects[pivot_name]
    assert mod.use_clip and mod.use_mirror_merge and abs(mod.merge_threshold - .02) < 1e-6

    # A mesh-bound patch on the center seam needs that seam to remain a boundary.
    mod.mirror_object = None
    bpy.ops.object.mode_set(mode='RETOPOLOGY')
    from bl_operators import retopology_patch
    pending = retopology_patch.read_draft(owner)
    pending["lines"]["1"] = dict(nodes=["1", "2"], points=[owner.data.vertices[i].co[:] for i in (0, 3)],
                                 divisions=1, verts=[0, 3])
    pending.update(next_line=1, next_node=2, line="1")
    owner.retopo_patch_draft = json.dumps(pending)
    assert bpy.ops.retopology.mirror_apply() == {'CANCELLED'}
    assert mirror.modifier(owner) is not None and len(owner.data.vertices) == 4
    owner.retopo_patch_draft = ""
    assert bpy.ops.retopology.mirror_apply() == {'FINISHED'}
    assert mirror.modifier(owner) is None
    assert len(owner.data.vertices) == 6 and len(owner.data.polygons) == 2
    assert not owner.data.validate()
    assert owner.mode == 'RETOPOLOGY'

    # A complete symmetric mesh remains editable on both sides until Apply.
    # Bisect clips one input half on evaluation, then mirrors that half.
    assert bpy.ops.retopology.mirror_add() == {'FINISHED'}
    mod = mirror.modifier(owner)
    mod.use_bisect_axis[0] = True
    for flipped in (True, False):
        mod.use_bisect_flip_axis[0] = flipped
        result = evaluated(owner)
        assert len(result.vertices) == 6 and len(result.polygons) == 2
        assert len(owner.data.vertices) == 6


def test_trim():
    from bl_operators import retopology_patch as patch
    owner = bpy.context.object
    mesh = owner.data
    mesh.clear_geometry()
    mesh.from_pydata([(-1, 0, 0), (1, 0, 0), (1, 1, 0), (-1, 1, 0)], [], [(0, 1, 2, 3)])
    mesh.update()
    mod = mirror.modifier(owner)
    mod.use_bisect_axis[0] = True
    mod.use_bisect_flip_axis[0] = True
    draft = patch.read_draft(owner)
    key = patch.add_line(draft, ("a", "b"), [mesh.vertices[i].co for i in (0, 1)], 1, [0, 1])
    patch.persist(bpy.context, draft)
    original = owner.retopo_patch_draft
    assert bpy.ops.retopology.mirror_trim() == {'CANCELLED'}
    assert owner.retopo_patch_draft == original and mesh.vertices[1].co.x == 1
    line = draft['lines'][key]
    line.update(verts=[0, 3], points=[mesh.vertices[i].co[:] for i in (0, 3)])
    patch.persist(bpy.context, draft)
    assert bpy.ops.retopology.mirror_trim() == {'FINISHED'}
    assert len(mesh.polygons) == 1 and abs(mesh.polygons[0].area - 1) < 1e-6
    assert max(v.co.x for v in mesh.vertices) == 0 and not mesh.validate()
    ids = patch.read_draft(owner)['lines'][key]['verts']
    assert [mesh.vertices[i].co.x for i in ids] == [-1, -1]
    result = evaluated(owner)
    assert len(result.polygons) == 2 and len(result.vertices) == 6
    assert bpy.ops.retopology.mirror_trim() == {'CANCELLED'}


test()
test_trim()
print("PASS: native retopology mirror, evaluated symmetry, editable-side picking, clamping, .blend persistence, Apply")
