# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise Patch brush input, live feedback, cancellation and mirror clipping without a window."""
from math import pi
from types import SimpleNamespace
from unittest.mock import patch as replace

import bpy
from mathutils import Matrix, Vector
from bl_operators import retopology_mirror as mirror, retopology_patch as patch


class Chart:
    """An orthographic plane with a pixel coordinate system matching RelaxStroke."""
    view = SimpleNamespace(perspective_matrix=Matrix.Identity(4))
    matrix = Matrix.Identity(4)
    region = SimpleNamespace(width=200, height=200)
    targets = (True,)
    screen = staticmethod(lambda co: (co.xy + Vector((1, 1))) * 100)
    project = staticmethod(lambda co: Vector((*co.xy, 0)))
    normal = staticmethod(lambda co: Vector((0, 0, 1)))
    visible = staticmethod(lambda co: True)


class Stroke:
    # Drive the actual operator callbacks with synthetic region events in background mode.
    operator = patch.RETOPOLOGY_OT_patch_smooth
    invoke = operator.invoke
    modal = operator.modal
    close = operator.close
    cancel = operator.cancel
    dab = operator.dab
    smoothing_surface = operator.smoothing_surface
    sample_to = operator.sample_to


def event(x, y, kind="LEFTMOUSE", value="PRESS"):
    return SimpleNamespace(mouse_region_x=x, mouse_region_y=y, type=kind, value=value)


assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
owner = bpy.context.object
mesh = owner.data
ctx = SimpleNamespace(object=owner, scene=bpy.context.scene, screen=bpy.context.screen,
                      area=SimpleNamespace(tag_redraw=lambda: None),
                      region=SimpleNamespace(as_pointer=lambda: 1),
                      window_manager=SimpleNamespace(modal_handler_add=lambda op: None))
# Legacy Patch-only sizes remain available until a shared brush radius is chosen.
ctx.scene.retopo_patch_brush_radius = 19
assert ctx.scene.retopology_radius == 19
ctx.scene.retopology_radius = 24
assert ctx.scene.retopology_radius == 24
ctx.scene.retopo_patch_brush_strength = .75
chart = Chart()
draft = patch.read_draft(owner)
near = patch.add_line(draft, ('a', 'b'), [(x, y, 0) for x, y in
                      ((.25, 0), (.35, 0), (.45, .12), (.55, 0), (.65, 0))], 4)
far = patch.add_line(draft, ('c', 'd'), [(-.65, 0, 0), (-.5, .12, 0), (-.35, 0, 0)], 4)
draft['line'] = far
patch.persist(ctx, draft)
initial = owner.retopo_patch_draft

with replace.object(patch, 'surface_for', return_value=chart), replace.object(patch, 'active_tool', return_value=True):
    for cancel in (True, False):
        stroke = Stroke()
        assert stroke.invoke(ctx, event(145, 112)) == {'RUNNING_MODAL'}
        assert stroke.line == near
        live_points = patch._smooth_preview[1]['lines'][near]['points']
        after_press = live_points[2][1]
        assert after_press < .12 and owner.retopo_patch_draft == initial
        assert stroke.modal(ctx, event(156, 112, "MOUSEMOVE", "NOTHING")) == {'RUNNING_MODAL'}
        assert live_points[2][1] < after_press and owner.retopo_patch_draft == initial
        if cancel:
            assert stroke.modal(ctx, event(156, 112, "ESC")) == {'CANCELLED'}
            assert owner.retopo_patch_draft == initial
        else:
            assert stroke.modal(ctx, event(156, 112, value="RELEASE")) == {'FINISHED'}
        assert patch._stroke is None and patch._smooth_preview is None
    saved = patch.read_draft(owner)
    assert saved['line'] == far and saved['lines'][far]['points'] == [list(p) for p in draft['lines'][far]['points']]
    for idx in (0, -1):
        assert saved['lines'][near]['points'][idx] == list(draft['lines'][near]['points'][idx])
    assert saved['lines'][near]['points'][2][1] < .12 and len(mesh.vertices) == 0

    # Baked mesh overlaps the brush footprint of a guide. A stroke on the surface
    # should relax the mesh vertices and leave the guide alone.
    coords = [(x, y, 0) for y in (-.45, 0, .45) for x in (-.45, 0, .45)]
    coords[4] = (.15, .08, 0)
    mesh.from_pydata(coords, [], [(0, 1, 4, 3), (1, 2, 5, 4), (3, 4, 7, 6), (4, 5, 8, 7)])
    mesh.update()
    prior = [v.co.copy() for v in mesh.vertices]
    saved_text = owner.retopo_patch_draft
    for cancel in (True, False):
        stroke = Stroke()
        assert stroke.invoke(ctx, event(115, 108)) == {'RUNNING_MODAL'}
        assert stroke.line is None and mesh.vertices[4].co.length < prior[4].length
        assert stroke.modal(ctx, event(125, 108, "MOUSEMOVE", "NOTHING")) == {'RUNNING_MODAL'}
        if cancel:
            assert stroke.modal(ctx, event(125, 108, "ESC")) == {'CANCELLED'}
            assert [v.co for v in mesh.vertices] == prior
        else:
            assert stroke.modal(ctx, event(125, 108, value="RELEASE")) == {'FINISHED'}
            assert mesh.vertices[4].co.length < prior[4].length
        assert owner.retopo_patch_draft == saved_text

    # Rotated mirror object puts its local X plane along the owner's Y=0.
    # Surface projection in this synthetic fixture intentionally crosses the seam.
    reference = bpy.data.objects.new("Rotated reference", None)
    bpy.context.collection.objects.link(reference)
    reference.rotation_euler.z = pi / 2
    mod = owner.modifiers.new("Mirror", "MIRROR")
    mod.mirror_object = reference
    mod.use_clip = True
    bpy.context.view_layer.update()
    chart.mirror_clip = mirror.clip_context(owner)
    owner.retopo_patch_draft = ""
    for sign in (-1, 1):
        mesh.vertices[4].co = (.1, .15 * sign, 0)
        mesh.update()
        xy = chart.screen(mesh.vertices[4].co)
        with replace.object(chart, 'project', side_effect=lambda co: Vector((co.x, -.35 * sign, co.z))):
            stroke = Stroke()
            assert stroke.invoke(ctx, event(*xy)) == {'RUNNING_MODAL'}
            assert abs(mesh.vertices[4].co.y) < 1e-6
            assert stroke.modal(ctx, event(*xy, kind="ESC")) == {'CANCELLED'}
            assert abs(mesh.vertices[4].co.y - .15 * sign) < 1e-6

locked = {'verts': [0, 1, 2], 'points': [(0, 0, 0), (.1, .15, 0), (.2, 0, 0)]}
assert patch.brush_line_at({'lines': {'bound': locked}}, chart, Vector((110, 115)), 24) is None
assert not patch.smooth_line_dab(locked, chart, Vector((110, 115)), 24, 1)
print("PASS: Patch guide/mesh routing, live dabs, cancel, persistence, fixed endpoints and rotated mirror")
