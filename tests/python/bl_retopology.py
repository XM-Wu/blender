# SPDX-License-Identifier: GPL-2.0-or-later

from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
import bpy
import bmesh
from mathutils import Matrix, Vector
from bl_operators import retopology as tools
from bl_operators import retopology_pen as pen
import retopology_geometry as topology


class Plane(tools.Surface):
    """Identity projection for deterministic topology gestures in mesh space."""
    def __init__(self):
        pass

    def screen(self, co):
        return co.xy

    def hit(self, xy):
        return Vector((*xy, 0))

    def visible(self, co):
        return True

    def project(self, co):
        return self.hit(co.xy)

    def normal(self, co):
        return Vector((0, 0, 1))


class Front(tools.Surface):
    """Orthographic world XY view using the real evaluated multi-target queries."""
    def ray(self, xy):
        return self.inverse @ Vector((*xy, 20)), self.inverse.to_3x3() @ Vector((0, 0, -1))

    def screen(self, co):
        return (self.matrix @ co).xy


def run(tool, points, shift=False, ctrl=False, surface=None, **settings):
    if tool == 'PolyPen':
        mesh = output.data
        pen.append(mesh, pen.plan(mesh, plane, Vector(points[-1]), settings.get('pen_mode', 'MIXED')))
        return len(mesh.vertices), len(mesh.edges), len(mesh.polygons)
    bm = topology.from_mesh(output.data)
    try:
        if tool == 'Strokes':
            from bl_operators import retopology_strokes as strokes
            count = settings.get("bridge_rows", 1) if topology.selected_chain(bm)[0] else 3
            options = SimpleNamespace(method='FIXED', fixed=count, radius=12, world_length=.1, offset=0,
                                      twist=0, adapt=False, smoothing=0, spacing=0, circle=0)
            gesture=strokes.make_gesture(plane,output.data,list(map(Vector,points)))
            strokes.build(bm,plane,gesture,options)
        else:
            tools.edit(bm, surface or Plane(), tool, list(map(Vector, points)), shift, ctrl, 12, 4, **settings)
        topology.write_mesh(bm, output.data)
        assert len(bpy.data.meshes) == mesh_count and len(bpy.data.objects) == object_count
        return len(bm.verts), len(bm.edges), len(bm.faces)
    finally:
        bm.free()


def coordinates(obj):
    return [v.co[:] for v in obj.data.vertices]


from bl_ui.space_toolsystem_toolbar import VIEW3D_PT_tools_active
assert VIEW3D_PT_tools_active._tools['RETOPOLOGY'][0][0].idname == 'builtin.retopo_select'

first = bpy.context.active_object
first.name = "Back Target"
bpy.ops.mesh.primitive_cube_add(location=(1.5, 0, 1.5))
second = bpy.context.active_object
second.name = "Front Target"
second.scale = (1.0, 1.4, 0.5)
first.select_set(True)
bpy.context.scene.cursor.location = (7, 3, -2)
mesh_count = len(bpy.data.meshes) + 1
object_count = len(bpy.data.objects) + 1
assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
output = bpy.context.active_object
assert tools.is_retopo(output) and output.mode == bpy.context.mode == 'RETOPOLOGY'
assert output.location[:] == (7, 3, -2)
assert len(output.data.vertices) == len(output.data.edges) == len(output.data.polygons) == 0
assert {s.object for s in output.retopology_targets} == {first, second}
assert not tools.target_poll(output.retopology_targets[0], output)
original = [coordinates(obj) for obj in (first, second)]

area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
region = next(r for r in area.regions if r.type == 'WINDOW')
with bpy.context.temp_override(area=area, region=region):
    surface = Front(bpy.context)
    surface.view = SimpleNamespace(is_perspective=False)
    assert len(surface.targets) == 2
    for xy, name, height in [((-.5, 0), first.name, 1), ((.75, 0), second.name, 2), ((2, 0), second.name, 2)]:
        target, co = surface.pick(xy)
        assert target.obj.name == name and abs((surface.matrix @ co).z - height) < 1e-5
    co = surface.project(surface.inverse @ Vector((2, 0, 2.1)))
    assert (surface.matrix @ co - Vector((2, 0, 2))).length < 1e-5
    for y, expected_faces in [(-.5, 0), (.5, 4), (0, 8)]:
        assert run('Contours', [(-1.2, y), (1.2, y)], surface=surface)[2] == expected_faces
    assert all(abs((output.matrix_world @ v.co).x) <= 1.001 for v in output.data.vertices)
    assert run('Contours', [(1.1, 0), (2.9, 0)], surface=surface) == (16, 24, 8)
    idx = next(i for i, slot in enumerate(output.retopology_targets) if slot.object == second)
    bpy.ops.retopology.target_remove(index=idx)
    assert Front(bpy.context).pick((.75, 0))[0].obj.name == first.name
    bpy.ops.retopology.target_add()
    output.retopology_targets[-1].object = second
    second.hide_set(True)
    assert Front(bpy.context).pick((.75, 0))[0].obj.name == first.name
    second.hide_set(False)


def check_contour_sections():
    mesh = bpy.data.meshes.new("Contour sections")
    bm = bmesh.new()

    def section(origin, normal=(0, 0, 1), count=8):
        return topology.contour(mesh, Vector(origin), Vector(normal).normalized(), count)

    try:
        bmesh.ops.create_cube(bm, size=2)
        bmesh.ops.create_cube(bm, size=.2, matrix=Matrix.Translation((1.3, 0, 0)))
        # Exercise face filtering on a larger source. Only the open grid crosses X=6.01.
        bmesh.ops.create_grid(bm, x_segments=66, y_segments=66, size=1, matrix=Matrix.Translation((6, 0, 4)))
        bm.to_mesh(mesh)

        # The small cube has the closest cut vertices, but the stroke hits the
        # middle of the large cube's edge. A cut flush with its top also closes.
        for z in (0, 1):
            ring = section((1, 0, z))
            assert len(ring) == len({p[:] for p in ring}) == 8
            assert all(abs(p.z - z) < 1e-5 and abs(max(abs(p.x), abs(p.y)) - 1) < 1e-5 for p in ring)
            # Doubling the sample count keeps the same starting point and winding.
            assert section((1, 0, z), count=16)[::2] == ring
        assert min(p.x for p in section((1.2, 0, 0))) > 1.1

        # Neither an open chain nor an isolated tangent vertex defines a ring.
        for origin, normal in [((6.01, 0, 4), (1, 0, 0)), ((-1, 1, 1), (-1, 1, 1))]:
            try:
                section(origin, normal)
            except ValueError:
                pass
            else:
                raise AssertionError(f"Unexpected closed contour at {origin}")

        # Same mesh, plane and vertex count, but deformed coordinates.
        for vertex in mesh.vertices:
            if vertex.co.x < 1.1:
                vertex.co.y *= 1.5
        mesh.update()
        assert abs(max(p.y for p in section((1, 0, 0))) - 1.5) < 1e-5
    finally:
        bm.free()
        bpy.data.meshes.remove(mesh)


check_contour_sections()


def check_contour_extension():
    from bl_operators import retopology_contours as contours

    surface = Front(bpy.context)
    surface.view = SimpleNamespace(is_perspective=False)
    mesh = bpy.data.meshes.new("Contour extension")

    def draw(y, count=8):
        target, origin, normal = contours.cutting_plane(surface, (Vector((-1.2, y)), Vector((1.2, y))))
        bm = topology.from_mesh(mesh)
        try:
            cage = contours.Cage(bm, mesh)
            cage.section(surface, target, origin, normal)
            actual = cage.sample(surface, target, count)
            assert actual == 8, (y, actual)
            points, _, faces, selected = cage.preview(surface)
            cage.commit(surface)
            topology.write_mesh(bm, mesh)
            row = {points[i] for i in selected}
            assert len(row) == 8 and row == {v.co[:] for v in mesh.vertices if v.select}
            assert all(abs((surface.matrix @ Vector(co)).y - y) < 1e-5 for co in row)
            return row, {frozenset(points[i] for i in face) for face in faces}
        finally:
            bm.free()

    try:
        for selection in ('inserted', 'none', 'opposite'):
            mesh.clear_geometry()
            lower, _ = draw(-.875)
            end, _ = draw(-.125)
            # A stroke through the tube must still split it, even with an end selected.
            _, faces = draw(-.5, 12)
            assert not faces and len(mesh.polygons) == 16
            if selection == 'none':
                pen.set_selection(mesh, pen.selection(mesh), [set(), set(), set()])
                assert not any(pen.selection(mesh))
            elif selection == 'opposite':
                verts = {v.index for v in mesh.vertices if v.co[:] in lower}
                edges = {e.index for e in mesh.edges if set(e.vertices[:]) <= verts}
                pen.set_selection(mesh, pen.selection(mesh), [verts, edges, set()])

            # One edge length beyond the opening, match the nearer rim's eight
            # vertices, whether the inserted ring remains selected or not.
            row, preview = draw(.875, 12)
            assert len(mesh.polygons) == 24 and len(preview) == 8
            assert all(len(face) == 4 for face in preview) and set().union(*preview) == end | row
            assert preview == {frozenset(mesh.vertices[i].co[:] for i in face.vertices)
                               for face in mesh.polygons if any(mesh.vertices[i].select for i in face.vertices)}

        # Repair a previously disconnected ring. Do not create new vertices,
        # move either row or silently bridge across a large gap.
        mesh.clear_geometry()
        draw(-.875)
        draw(-.125)
        bm = topology.from_mesh(mesh)
        try:
            rim = topology.selected_chain(bm)[0]
            delta = surface.inverse.to_3x3() @ Vector((0, .5, 0))
            topology.select(bm, ())
            loose = topology.add_row(bm, [v.co + delta for v in rim], True, surface.normal)
            ends = list(contours.tube_ends(bm))
            target = surface.pick(Vector((0, .375)))[0]
            points = [v.co for v in loose]
            assert not contours.matching_end(ends, [p + delta * 10 for p in points], surface, target)
            assert not contours.matching_end(ends + ends, points, surface, target)
            before = [v.co[:] for v in bm.verts]
            contours.bridge_selected(bm, surface)
            assert before == [v.co[:] for v in bm.verts] and len(bm.faces) == 16
            assert all(e.is_contiguous for e in bm.edges if e.is_manifold)
            try:
                contours.bridge_selected(bm, surface)
            except ValueError:
                pass
            else:
                raise AssertionError("A second bridge would overlap the existing strip")
        finally:
            bm.free()
    finally:
        bpy.data.meshes.remove(mesh)


def check_contour_controls():
    from bl_operators import retopology_contours as contours

    class Pixels(Front):
        def ray(self, xy):
            return super().ray(xy / 100)

    class Gesture:
        operator = contours.RETOPOLOGY_OT_contour_draw
        invoke, modal, update, write, cancel = operator.invoke, operator.modal, operator.update, operator.write, operator.cancel
        poll = staticmethod(operator.poll)

    def event(x, y, kind='MOUSEMOVE', value='NOTHING', shift=False, ctrl=False):
        return SimpleNamespace(type=kind, value=value, mouse_region_x=x, mouse_region_y=y, shift=shift, ctrl=ctrl)

    ctx = bpy.context
    scene, mesh = ctx.scene, output.data
    mesh.clear_geometry()
    initial = scene.retopology_spans
    bpy.ops.wm.tool_set_by_id(name="builtin.retopo_contours")
    assert bpy.ops.retopology.contour_count(step=1) == {'FINISHED'}
    assert scene.retopology_spans == initial + 1
    surface = Pixels(ctx)
    surface.view = SimpleNamespace(is_perspective=False)
    timers = []

    def add_timer(interval, *, window):
        timer = SimpleNamespace(time_duration=0., time_step=interval)
        timers.append(timer)
        return timer

    proxy = SimpleNamespace(object=output, scene=scene, region=ctx.region, area=ctx.area, workspace=ctx.workspace,
                            mode=ctx.mode, region_data=ctx.region_data, window=ctx.window,
                            window_manager=SimpleNamespace(modal_handler_add=lambda op: None,
                                                           event_timer_add=add_timer, event_timer_remove=timers.remove))
    with patch.object(tools, 'Surface', return_value=surface), patch.object(
            topology, 'contour_section', wraps=topology.contour_section) as section:
        stroke = Gesture()
        assert stroke.invoke(proxy, event(-120, 0, 'LEFTMOUSE', 'PRESS', shift=True)) == {'RUNNING_MODAL'}
        stroke.modal(proxy, event(120, 24, shift=True))
        assert tools._PREVIEW['path'][-1] == Vector((120, 0))
        stroke.modal(proxy, event(120, 24, 'WHEELUPMOUSE', 'PRESS', shift=True, ctrl=True))
        assert len(tools._PREVIEW['contour'][0]) == initial + 2 and section.call_count == 1
        assert not mesh.vertices and scene.retopology_spans == initial + 1
        assert stroke.modal(proxy, event(120, 24, 'LEFTMOUSE', 'RELEASE', shift=True)) == {'FINISHED'}
        assert section.call_count == 1 and len(mesh.vertices) == scene.retopology_spans == initial + 2
        assert all(abs((output.matrix_world @ v.co).y) < 1e-5 for v in mesh.vertices)
        mesh.clear_geometry()
        stroke = Gesture()
        stroke.invoke(proxy, event(-25, -120, 'LEFTMOUSE', 'PRESS'))
        stroke.modal(proxy, event(-10, 120))
        stroke.modal(proxy, event(-10, 120, 'LEFT_SHIFT', 'PRESS', shift=True))
        assert tools._PREVIEW['path'][-1] == Vector((-25, 120))
        assert all(abs((output.matrix_world @ Vector(p)).x + .25) < 1e-5 for p in tools._PREVIEW['contour'][0])
        stroke.modal(proxy, event(-10, 120, 'LEFT_SHIFT', 'RELEASE'))
        assert tools._PREVIEW['path'][-1] == Vector((-10, 120))
        stroke.modal(proxy, event(-10, 120, 'WHEELDOWNMOUSE', 'PRESS', ctrl=True))
        assert stroke.modal(proxy, event(-10, 120, 'ESC', 'PRESS')) == {'CANCELLED'}
        assert tools._PREVIEW is None and not mesh.vertices and scene.retopology_spans == initial + 2

        # Several moves arrive in one frame. Blender's TIMER events have
        # neither a timer handle nor the modifiers of the last mouse event.
        with patch.object(contours, 'monotonic', return_value=10.):
            stroke = Gesture()
            stroke.invoke(proxy, event(-120, 0, 'LEFTMOUSE', 'PRESS'))
            stroke.modal(proxy, event(100, 20))
            calls = section.call_count
            stroke.modal(proxy, event(110, 22, shift=True))
            stroke.modal(proxy, event(120, 24, shift=True))
            assert len(timers) == 1 and section.call_count == calls
            tick = event(0, 0, 'TIMER')
            assert 'PASS_THROUGH' in stroke.modal(proxy, tick)
            assert len(timers) == 1 and section.call_count == calls
            timers[0].time_duration = timers[0].time_step
            assert 'PASS_THROUGH' in stroke.modal(proxy, tick)
            assert not timers and section.call_count == calls + 1
            assert stroke.sampled_end == Vector((120, 0))
            assert 'PASS_THROUGH' in stroke.modal(proxy, tick)
            assert section.call_count == calls + 1
            stroke.modal(proxy, event(115, 10))
            assert len(timers) == 1
            assert stroke.modal(proxy, event(115, 10, 'ESC', 'PRESS')) == {'CANCELLED'}
            assert not timers and tools._PREVIEW is None and not mesh.vertices

            stroke = Gesture()
            stroke.invoke(proxy, event(-120, 0, 'LEFTMOUSE', 'PRESS'))
            stroke.modal(proxy, event(100, 20))
            stroke.modal(proxy, event(120, 24, shift=True))
            assert len(timers) == 1
            assert stroke.modal(proxy, event(120, 24, 'LEFTMOUSE', 'RELEASE', shift=True)) == {'FINISHED'}
            assert not timers and tools._PREVIEW is None and len(mesh.vertices) == initial + 2
            assert all(abs((output.matrix_world @ v.co).y) < 1e-5 for v in mesh.vertices)
    scene.retopology_spans = initial
    bpy.ops.wm.tool_set_by_id(name="builtin.retopo_select")
    assert not bpy.ops.retopology.contour_count.poll()


with bpy.context.temp_override(area=area, region=region):
    check_contour_extension()
    check_contour_controls()

# Exercise the production incremental path using real Mesh RNA and pixel-space
# projection. Each proposal must describe the topology actually written.
output.data.clear_geometry()
plane = Plane()
plane.matrix = Matrix.Identity(4)
plane.inverse = Matrix.Identity(4)
plane.region = SimpleNamespace(width=200, height=200)
plane.view = SimpleNamespace(perspective_matrix=Matrix(((.01, 0, 0, -1), (0, .01, 0, -1),
                                                        (0, 0, 1, 0), (0, 0, 0, 1))))
# Pixel-space snap tests run against real Mesh/BMesh data. Check incidence as well as counts.
def fixture(points, edges=(), faces=(), selected=()):
    mesh = output.data
    mesh.clear_geometry()
    mesh.from_pydata([(x,y,0) for x,y in points], list(edges), list(faces))
    mesh.update()
    groups = pen.connected_selection(mesh, selected or ((),(),()))
    pen.set_selection(mesh, pen.selection(mesh), groups)
    return mesh


# Select walks the directional loop from the picked edge, including in vertex and face mode.
n = 5
points = [(20 + 35*x, 20 + 35*y) for y in range(n) for x in range(n)]
faces = [(i, i+1, i+n+1, i+n) for y in range(n-1) for x in range(n-1) for i in (y*n+x,)]
mesh = fixture(points, faces=faces)
row1, row2 = set(range(5, 10)), set(range(10, 15))
p1, p2 = Vector((72, 55)), Vector((72, 90))
for domain in ('VERT', 'EDGE'):
    bpy.context.scene.retopology_select_mode = {domain}
    assert pen.select_loop(bpy.context, plane, p2)
    assert pen.selection(mesh)[0] == row2 and len(pen.selection(mesh)[1]) == 4
    assert pen.select_loop(bpy.context, plane, p1, extend=True)
    assert pen.selection(mesh)[0] == row1 | row2
    # The first click reaches the click/drag operator before the second click
    # is classified as a double-click. Ctrl-double-click preserves the other row.
    pen.select(bpy.context, plane, [p2], False, track_double=True)
    assert pen.select_loop(bpy.context, plane, p2, deselect=True)
    assert pen.selection(mesh)[0] == row1

seed = next(e.index for e in mesh.edges if set(e.vertices) == {11, 12})
assert mesh.retopology_select_loop(seed, 4)
assert pen.selection(mesh)[2] == {1, 5, 9, 13}
assert not mesh.retopology_select_loop(len(mesh.edges), 2)
assert (len(mesh.vertices), len(mesh.edges), len(mesh.polygons)) == (25, 40, 16)

# The native endpoint follows clicks and chained shortest paths. A vertex
# path also selects its actual connecting edges, so Strokes can extrude it.
line = [(20, 20), (50, 20), (80, 20), (110, 20), (160, 90)]
mesh = fixture(line, edges=[(0,1), (1,2), (2,3)])
bpy.context.scene.retopology_select_mode = {'VERT'}
pen.select(bpy.context, plane, [Vector(line[0])], False)
for i in (2, 3):
    assert pen.select_path(bpy.context, plane, Vector(line[i]))
    assert pen.selection(mesh)[:2] == [set(range(i+1)), set(range(i))]
    assert bmesh.utils._mesh_path_anchor(mesh) == (0, i)
# No connection: Edit Mode toggles only the picked destination.
assert pen.select_path(bpy.context, plane, Vector(line[4]))
assert pen.selection(mesh)[:2] == [set(range(5)), {0,1,2}]
pen.select(bpy.context, plane, [Vector(line[0])], False)
assert pen.select_path(bpy.context, plane, Vector(line[3]))
assert run('Strokes', [(20, 60), (110, 60)]) == (9, 10, 3)
mesh = fixture(line, edges=[(0,1), (1,2), (2,3)])
bpy.context.scene.retopology_select_mode = {'VERT','EDGE'}
pen.select(bpy.context, plane, [Vector((35,20))], False)
# The original edge's domain wins even when picking directly on a vertex.
assert pen.select_path(bpy.context, plane, Vector(line[3]))
assert pen.selection(mesh)[:2] == [{0,1,2,3}, {0,1,2}]
assert pen.select_path(bpy.context, plane, Vector(line[0]))
assert not any(pen.selection(mesh))
# Shift-deselect the last clicked point: the earlier selected point becomes active.
bpy.context.scene.retopology_select_mode = {'VERT'}
pen.select(bpy.context, plane, [Vector(line[0])], False)
pen.select(bpy.context, plane, [Vector(line[3])], True)
pen.select(bpy.context, plane, [Vector(line[3])], True)
assert bmesh.utils._mesh_path_anchor(mesh) == (0, 0)
# Hidden elements and hidden routes are excluded from the native solver.
mesh.vertices[1].hide = True
assert not bmesh.utils._mesh_shortest_path(mesh, 0, 0, 3)
mesh = fixture([(x, y) for y in (10, 50) for x in (10, 50, 90, 130)],
               faces=[(0,1,5,4), (1,2,6,5), (2,3,7,6)])
assert bmesh.utils._mesh_shortest_path(mesh, 2, 0, 2) == (0,1,2)
mesh.polygons[1].hide = True
assert not bmesh.utils._mesh_shortest_path(mesh, 2, 0, 2)

# Dissolving a shared fold joins its faces and keeps the sheet covered.
strip = [(0,0),(20,0),(40,0),(0,20),(20,20),(40,20)]
faces = [(0,1,4,3),(1,2,5,4)]
mesh = fixture(strip, faces=faces)
fold = next(e.index for e in mesh.edges if set(e.vertices)=={1,4})
pen.set_selection(mesh,pen.selection(mesh),pen.connected_selection(mesh,[(),{fold},()]))
bpy.context.scene.retopology_select_mode = {'VERT','EDGE'}
area = sum(f.area for f in mesh.polygons)
assert bpy.ops.retopology.selection(action='DELETE') == {'FINISHED'}
assert len(mesh.polygons)==1 and abs(mesh.polygons[0].area-area)<1e-5
assert not mesh.validate()

mesh = fixture(strip, faces=faces, selected=((),(),{0,1}))
bpy.context.scene.retopology_select_mode = {'FACE'}
assert bpy.ops.retopology.selection(action='DISSOLVE') == {'FINISHED'}
assert len(mesh.polygons)==1 and abs(mesh.polygons[0].area-area)<1e-5
# Both adjacent faces can be removed, including the last face in a mesh.
mesh = fixture(strip, faces=faces, selected=((),(),{0,1}))
assert bpy.ops.retopology.selection(action='DELETE') == {'FINISHED'}
assert not mesh.polygons and not mesh.edges and not mesh.vertices
assert bpy.ops.retopology.selection(action='DELETE') == {'CANCELLED'}
# Removing one face leaves the neighboring quad and its shared boundary intact.
mesh = fixture(strip, faces=faces, selected=((),(),{0}))
keep = {mesh.vertices[i].co[:] for i in faces[1]}
assert bpy.ops.retopology.selection(action='DELETE') == {'FINISHED'}
assert len(mesh.polygons)==1 and len(mesh.edges)==4 and len(mesh.vertices)==4
assert {v.co[:] for v in mesh.vertices} == keep
assert not mesh.polygons[0].select and not mesh.validate()
mesh = fixture([(0,0),(20,0),(40,0)], edges=[(0,1),(1,2)], selected=({1},(),()))
bpy.context.scene.retopology_select_mode = {'VERT'}
assert bpy.ops.retopology.selection(action='DELETE') == {'FINISHED'}
assert (len(mesh.vertices),len(mesh.edges)) == (2,1)
mesh = fixture([(0,0),(20,0),(0,20)], faces=[(0,1,2)], selected=({0},(),()))
assert bpy.ops.retopology.selection(action='DELETE') == {'CANCELLED'}
assert len(mesh.polygons)==1
bpy.context.scene.retopology_select_mode = {'VERT','EDGE'}


def insert(mesh, xy, mode):
    proposal = pen.plan(mesh, plane, Vector(xy), mode)
    assert proposal is not None
    pen.append(mesh, proposal)
    assert not mesh.validate()


mesh = fixture([(20,20),(100,20)], selected=({0},(),()))
insert(mesh, (98,22), 'EDGE')
assert len(mesh.vertices) == 2 and {0,1} == set(mesh.edges[0].vertices)

square = [(20,20),(140,20),(140,140),(20,140)]
mesh = fixture(square, faces=[(0,1,2),(0,2,3)], selected=({1},(),()))
insert(mesh, (80,80), 'EDGE')
assert len(mesh.vertices) == 5 and len(mesh.polygons) == 3
mid = next(v.index for v in mesh.vertices if (v.co-Vector((80,80,0))).length < .01)
assert any(set(e.vertices)=={1,mid} for e in mesh.edges)
assert all(mid in f.vertices[:] for f in mesh.polygons)

mesh = fixture([(30,30),(110,30),(110,100)], edges=[(0,1)], selected=((),{0},()))
insert(mesh, (70,100), 'QUAD')
assert len(mesh.vertices)==4 and len(mesh.polygons[0].vertices)==4
assert 2 in mesh.polygons[0].vertices[:]

mesh = fixture([(30,30),(110,30),(110,100)], edges=[(0,1)], selected=((),{0},()))
insert(mesh, (111,99), 'QUAD')
assert len(mesh.vertices) == 4 and 2 in mesh.polygons[0].vertices[:]
assert (mesh.vertices[3].co - Vector((30,100,0))).length < .01
# A selected triangle gains a fourth corner without replacing its material/UV data.
mesh = fixture([(20,20),(120,20),(120,120),(20,120)], faces=[(0,1,2)], selected=((),(),{0}))
mesh.uv_layers.new(name="Original UV")
insert(mesh, (21,119), 'MIXED')
assert len(mesh.vertices)==4 and len(mesh.polygons)==1
assert set(mesh.polygons[0].vertices)=={0,1,2,3} and mesh.uv_layers.get("Original UV")


mesh = fixture([(30,30),(110,30),(30,100),(110,100)], edges=[(0,1),(2,3)], selected=((),{0},()))
insert(mesh, (70,100), 'QUAD')
assert len(mesh.vertices)==4 and len(mesh.edges)==4 and len(mesh.polygons[0].vertices)==4

mesh = fixture([(30,30),(60,30),(100,90),(160,90)], edges=[(0,1),(2,3)])
pen.weld_drag(mesh, 1, (2,-1,0), [{1},set(),set()])
assert len(mesh.vertices)==3 and len(mesh.edges)==2 and not mesh.validate()
mesh = fixture([(30,30),(60,30),(100,90),(160,90)], edges=[(0,1),(2,3)])
pen.weld_drag(mesh, 1, (-1,1,.5), [{1},set(),set()])
joint = next(v.index for v in mesh.vertices if (v.co-Vector((130,90,0))).length < .01)
assert sum(joint in e.vertices[:] for e in mesh.edges)==3 and not mesh.validate()
output.data.clear_geometry()

# An unmodified click on empty target surface clears the selection.
pen.append(output.data, pen.plan(output.data, plane, Vector((30, 30)), 'MIXED'))
pen.select(bpy.context, plane, [Vector((130, 30))], False)
assert len(output.data.vertices) == 1 and not any(pen.selection(output.data))
output.data.clear_geometry()
for i, xy in enumerate(((30, 30), (130, 30), (130, 130), (30, 130)), 1):
    proposal = pen.plan(output.data, plane, Vector(xy), 'MIXED')
    assert not proposal['complex']
    pen.append(output.data, proposal)
    assert len(output.data.vertices) == i
assert len(output.data.polygons) == 1 and len(output.data.polygons[0].vertices) == 4
assert not output.data.validate()
bpy.ops.retopology.select_mode(domain='EDGE')
pen.select(bpy.context, plane, [Vector((80, 30))], False)
assert [len(group) for group in pen.selection(output.data)] == [2, 1, 0]
proposal = pen.plan(output.data, plane, Vector((80, 5)), 'MIXED')
assert len(proposal['polygon']) == 3
pen.append(output.data, proposal)
assert len(output.data.polygons) == 2
bpy.ops.retopology.select_mode(domain='VERT')
pen.select(bpy.context, plane, [Vector((30, 30))], False)
pen.append(output.data, pen.plan(output.data, plane, Vector((5, 80)), 'EDGE'))
assert any(set(e.vertices) == {0, 5} for e in output.data.edges)
assert not output.data.validate()
output.data.clear_geometry()
output.data.from_pydata([(0,0,0), (100,0,0), (100,100,0), (0,100,0)], [], [(0,1,2,3)])
pen.set_selection(output.data, pen.selection(output.data), [set(),set(),set()])
assert run('Knife', [(0,50)]) == (5,5,1)
assert run('Knife', [(100,50)], knife_anchor_index=4) == (6,7,2)
assert not output.data.validate()
output.data.clear_geometry()
for p in [(0, 0), (50, 0), (50, 50), (0, 50)]:
    counts = run('PolyPen', [p])
assert counts == (4, 4, 1), counts
run('Select', [(25, 0)])
assert run('PolyPen', [(25, -50)], pen_mode='QUAD') == (6, 7, 2)
assert run('Loops', [(50, 25)]) == (8, 10, 3)
assert run('Knife', [(25, -60), (25, 60)]) == (12, 17, 6)
before = coordinates(output)
run('Tweak', [(25, 25), (28, 29)])
run('Relax', [(28, 29)])
assert coordinates(output) != before

output.data.clear_geometry()
assert run('Strokes', [(0, 0), (90, 0)]) == (4, 3, 0)
assert run('Strokes', [(90, 30), (0, 30)], bridge_rows=2) == (12, 17, 6)
run('Select', [(-1, -1), (91, 31)])
assert all(v.select for v in output.data.vertices)
assert bpy.ops.retopology.selection(action='DELETE') == {'FINISHED'}
assert len(output.data.polygons) > 0 and not output.data.validate()
output.data.clear_geometry()
assert run('PolyStrips', [(0, 0), (18, 2), (36, 2), (54, 1)])[2] >= 3
before = coordinates(output)
run('PolyStrips', [(27, 2), (27, 5)], shift=True)
assert coordinates(output) != before

output.data.clear_geometry()
perimeter = [(0, 0), (30, 0), (60, 0), (60, 30), (60, 60), (30, 60), (0, 60), (0, 30)]
output.data.from_pydata([(x, y, 0) for x, y in perimeter], [(i, (i + 1) % 8) for i in range(8)], [])
# The replacement Patch tool previews four geometry lines before committing.
from retopology_patch_geometry import solve, commit
from retopology_patch_graph import discover
lines = {}
for side in range(4):
    ids = [(2 * side + offset) % 8 for offset in range(3)]
    lines[side] = dict(nodes=(side, (side + 1) % 4), points=[output.data.vertices[i].co.copy() for i in ids],
                       divisions=2, verts=ids)
patches = [dict(sides=sides, pattern=0, enabled=True) for sides in discover(lines)]
preview = solve(lines, patches, project=plane.project, normal=plane.normal)
assert len(output.data.polygons) == 0
commit(output.data, preview)
assert len(output.data.polygons) >= 1
patch_faces = len(output.data.polygons)
assert not output.data.validate(verbose=True)
assert [coordinates(obj) for obj in (first, second)] == original
output_name, mesh_name = output.name, output.data.name
bpy.ops.object.mode_set(mode='EDIT')
assert bpy.context.edit_object == output
bpy.ops.object.mode_set(mode='OBJECT')
with TemporaryDirectory() as temp:
    path = str(Path(temp) / "retopology.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    output = bpy.data.objects[output_name]
    assert output.data.name == mesh_name and len(output.data.polygons) == patch_faces
    assert {s.object.name for s in output.retopology_targets} == {"Back Target", "Front Target"}
    assert len(bpy.data.meshes) == mesh_count and len(bpy.data.objects) == object_count
    bpy.ops.object.mode_set(mode='RETOPOLOGY')
    assert bpy.context.mode == 'RETOPOLOGY'
    bpy.ops.object.mode_set(mode='OBJECT')
    bpy.context.view_layer.objects.active = bpy.data.objects["Back Target"]
    assert bpy.ops.object.retopology_toggle() == {'CANCELLED'}
    bpy.ops.object.select_all(action='DESELECT')
    assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
    assert not len(bpy.context.active_object.retopology_targets)
print("PASS: Add empty Retopo Mesh, multi-target snapping, ten tools, mesh editing and save/reopen")



# An open loop on a curved quad grid must merge pairs across the seam in each row.
from bl_operators.retopology import dissolve_selected
for domains in ({'VERT'}, {'EDGE'}, {'VERT', 'EDGE'}):
    bm = bmesh.new()
    try:
        grid = [[bm.verts.new((x, y, .07 * x * x + .1 * y * y)) for x in range(5)] for y in range(8)]
        for lower, upper in zip(grid, grid[1:]):
            for x in range(4):
                bm.faces.new((lower[x], lower[x+1], upper[x+1], upper[x]))
        for lower, upper in zip(grid, grid[1:]):
            if 'EDGE' in domains:
                bm.edges.get((lower[2], upper[2])).select = True
        for row in grid:
            row[2].select = True
        assert dissolve_selected(bm, domains)
        assert len(bm.verts) == 32 and len(bm.faces) == 21
        assert all(len(face.verts) == 4 for face in bm.faces)
        assert all(bm.edges.get((row[1], row[3])) for row in grid)
    finally:
        bm.free()

# A triangle terminating a row: regular vertex dissolve would merge all three faces.
for smart in (False, True):
    bm = bmesh.new()
    try:
        lt, top, right, rb, lb, left, junction = [bm.verts.new((*xy,0)) for xy in
            [(-1,1),(1,1),(1,0),(1,-1),(-1,-1),(-1,0),(.45,.15)]]
        bm.faces.new((lt,left,junction,top))
        bm.faces.new((junction,right,top))
        bm.faces.new((left,lb,rb,right,junction))
        junction.select = True
        if smart:
            assert dissolve_selected(bm, {'VERT'})
            assert len(bm.faces)==2 and all(len(face.verts)==4 for face in bm.faces)
            assert bm.edges.get((left,right)) and all(v.is_valid for v in (lt,top,right,rb,lb,left))
        else:
            bmesh.ops.dissolve_verts(bm, verts=[junction],use_face_split=False,use_boundary_tear=False)
            assert len(bm.faces)==1 and len(next(iter(bm.faces)).verts)==6
    finally:
        bm.free()

# Islands sharing just a vertex are connected in vertex mode, but are two
# separate face islands. Hiding the connecting wire also disconnects a wire tip.
from bl_operators.retopology_select import linked_hits
mesh = bpy.data.meshes.new("Linked selection test")
mesh.from_pydata([(x,y,0) for x,y in [(0,0),(1,0),(1,1),(0,1),(2,1),(2,2),(1,2),(3,2)]],
                 [(5,7)], [(0,1,2,3),(2,4,5,6)])
mesh.update()
assert linked_hits(mesh,(2,0),{'FACE'})[2] == {0}
island = linked_hits(mesh,(0,0),{'VERT'})
assert island[0] == set(range(8)) and island[2] == {0,1}
wire = next(e for e in mesh.edges if e.is_loose)
wire.hide = True
assert linked_hits(mesh,(0,0),{'VERT'})[0] == set(range(7))
assert linked_hits(mesh,(0,7),{'VERT'})[0] == {7}

# Selected free wires (including their degree-one tips) can be removed in
# vertex and mixed selection without touching unrelated wire or faces.
for domains in ({'VERT'}, {'VERT','EDGE'}):
    bm=bmesh.new()
    try:
        vs=[bm.verts.new((i,0,0)) for i in range(6)]
        for a,b in ((0,1),(2,3),(4,5)):
            edge=bm.edges.new((vs[a],vs[b]))
            edge.select=('EDGE' in domains and a<4)
        for v in vs[:4]:
            v.select=True
        face=bm.faces.new([bm.verts.new(co) for co in ((0,1,0),(1,1,0),(1,2,0))])
        assert dissolve_selected(bm,domains)
        assert len(bm.verts)==5 and len(bm.edges)==4 and face.is_valid
        assert bm.edges.get((vs[4],vs[5])) is not None
    finally:
        bm.free()

# Cut all rails at the same oriented factors, including the closing face of a ring.
from bl_operators import retopology_loops as loops
from math import cos, sin, tau
for closed in (False, True):
    bm=bmesh.new()
    try:
        pairs=[]
        for i in range(6):
            xy=(cos(tau*i/6),sin(tau*i/6)) if closed else (i,0)
            pairs.append([bm.verts.new((*xy,z)) for z in (0,1)])
        for (a,b),(c,d) in zip(pairs, pairs[1:]+(pairs[:1] if closed else [])):
            bm.faces.new((a,c,d,b))
        ring=loops.trace(bm,bm.edges.get(pairs[0]),pairs[0][0])
        values=loops.factors(3,.1)
        loops.split(bm,ring,values,lambda co: co)
        assert len(bm.verts)==30 and len(bm.faces)==(24 if closed else 20)
        assert all(len(f.verts)==4 and f.calc_area()>0 for f in bm.faces)
        assert sum(e.select for e in bm.edges)==(18 if closed else 15)
        assert all(sum(abs(v.co.z-t)<1e-5 for v in bm.verts)==6 for t in values)
    finally:
        bm.free()

# Bevel a fold while preserving the vertex bindings of a separate Patch boundary.
import json
if bpy.context.object.mode != 'OBJECT':
    bpy.ops.object.mode_set(mode='OBJECT')
assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
bevel_obj = bpy.context.object
base = bevel_obj.data
base.from_pydata([(0,0,0),(1,0,0),(1,1,0),(0,1,0),(1,0,1),(1,1,1),
                  (3,0,0),(4,0,0),(3,1,0)], [], [(0,1,2,3),(2,1,4,5),(6,7,8)])
base.update()
edge = next(e for e in base.edges if set(e.vertices)=={1,2})
for e in base.edges:
    e.select = e.index == edge.index
for v in base.vertices:
    v.select = v.index in {1,2}
from bl_operators import retopology_patch as patch_tool
bevel_draft = patch_tool.read_draft(bevel_obj)
path_key = patch_tool.add_line(bevel_draft, ('u','v'), [base.vertices[i].co.copy() for i in (6,7)],1,[6,7])
bevel_obj.retopo_patch_draft = json.dumps(bevel_draft)
assert bpy.ops.retopology.bevel(offset=.1,segments=2)=={'FINISHED'}
assert bevel_obj.mode=='RETOPOLOGY' and len(base.polygons)>3 and not base.validate()
saved = patch_tool.read_draft(bevel_obj)['lines'][path_key]
assert [base.vertices[i].co[:] for i in saved['verts']]==[(3.,0.,0.),(4.,0.,0.)]

# The default retopology bevel uses the native percent convention (25 == 25%).
bpy.ops.object.mode_set(mode='OBJECT')
assert bpy.ops.object.retopo_mesh_add() == {'FINISHED'}
owner = bpy.context.object
mesh = owner.data
mesh.from_pydata([(0,0,0),(2,0,0),(2,1,0),(0,1,0),(2,0,3),(2,1,3)], [], [(0,1,2,3),(2,1,4,5)])
mesh.update()
for e in mesh.edges:
    e.select = set(e.vertices)=={1,2}
for v in mesh.vertices:
    v.select = v.index in {1,2}
bm=bmesh.new()
bm.from_mesh(mesh)
try:
    bmesh.ops.bevel(bm,geom=[v for v in bm.verts if v.select]+[e for e in bm.edges if e.select],
                    offset=25,offset_type='PERCENT',segments=2,profile=.5,affect='EDGES',loop_slide=True,material=-1)
    expected=sorted(tuple(round(c,6) for c in v.co) for v in bm.verts)
    # The solid and its modifier stack must see the preview while linked users keep the source.
    linked = bpy.data.objects.new("Linked Cage", mesh)
    bpy.context.collection.objects.link(linked)
    mirror = owner.modifiers.new("Preview Mirror", 'MIRROR')
    mirror.use_mirror_merge = False
    depsgraph = bpy.context.evaluated_depsgraph_get()
    material = bpy.data.materials.new("Cage Material")
    mesh.materials.append(material)
    bpy.context.view_layer.update()
    before = len(mesh.polygons)
    preview = bmesh._retopology_preview(owner, bm)
    bpy.context.view_layer.update()
    assert owner.data == mesh and len(mesh.polygons) == before
    evaluated_cage = owner.evaluated_get(depsgraph).data
    assert len(evaluated_cage.polygons) == 2 * len(bm.faces)
    assert evaluated_cage.materials[0] == material.evaluated_get(depsgraph)
    assert len(linked.evaluated_get(depsgraph).data.polygons) == before
    del preview
    bmesh._retopology_preview(owner, None)
    bpy.context.view_layer.update()
    assert len(owner.evaluated_get(depsgraph).data.polygons) == 2 * before
    owner.modifiers.remove(mirror)
    bpy.data.objects.remove(linked, do_unlink=True)
finally:
    bm.free()
assert bpy.ops.retopology.bevel(offset_pct=25,segments=2)=={'FINISHED'}
assert sorted(tuple(round(c,6) for c in v.co) for v in mesh.vertices)==expected
assert owner.mode=='RETOPOLOGY' and not mesh.validate()
print("PASS: retopology bevel defaults to native percentage on unequal adjacent edges")
