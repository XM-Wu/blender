# SPDX-License-Identifier: GPL-2.0-or-later
"""Bake a volumetric gel simulation and play it back from embedded mesh data."""

import itertools
import math
import time

import bmesh
import bpy
import numpy as np
from bpy.props import (
    BoolProperty, EnumProperty, FloatProperty, FloatVectorProperty, IntProperty, PointerProperty, StringProperty,
)
from bpy.app.handlers import persistent
from bpy_extras import view3d_utils
from mathutils import Matrix, Quaternion, Vector
from mathutils.bvhtree import BVHTree

from _xblender_mesh_collision import SceneContacts
from _xblender_gel_native import live_kernels
from _xblender_soft_body_region import SurfaceRegion, group_weights, region_slot
from _xblender_live import PreviewClock, publish_sample, redraw_preview_controls
from _xblender_gel import Gel, _ContactStepRejected, contact, prism_tets

CACHE_TAG = "_xblender_gel_cache"
LIVE_TAG = "_xblender_gel_live"
MUTED_CACHE_TAG = "_xblender_gel_muted_cache"
_live = None
_live_error = ""
_keymaps = []

# Density, shear (Pa), bulk (Pa), velocity damping, friction, skin smoothing.
MATERIALS = {
    'FIRM': ("Firm Slime", (1000., 18000., 100000., 2.6, .55, 0.)),
    'MEDIUM': ("Medium Slime", (1000., 8500., 70000., 2.6, .55, 0.)),
    'SOFT': ("Soft Slime", (1000., 4400., 48000., 2.6, .55, 0.)),
    'EXTRA_SOFT': ("Extra Soft Slime", (1000., 2300., 30000., 2.6, .55, 0.)),
    'GRIP': ("Lift and Sway Slime", (950., 13500., 80000., 1.65, .54, 0.)),
    'BALLOON': ("Balloon", (80., 3200., 22000., 7.5, .38, .82)),
    'HARD_RUBBER': ("Hard Rubber", (1050., 120000., 650000., 2.6, .65, .2)),
}
SOLVER_FIELDS = ('density', 'shear', 'bulk', 'damping', 'friction')
MATERIAL_FIELDS = (*SOLVER_FIELDS, 'surface_smoothing')


def transform(points, matrix):
    matrix = np.asarray(matrix)
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def barycentric(points, triangles):
    a = triangles[:, 1] - triangles[:, 0]
    b = triangles[:, 2] - triangles[:, 0]
    delta = points - triangles[:, 0]

    def dot(x, y):
        return np.einsum("ij,ij->i", x, y)

    aa, ab, bb = dot(a, a), dot(a, b), dot(b, b)
    da, db = dot(delta, a), dot(delta, b)
    det = aa * bb - ab * ab
    u = (bb * da - ab * db) / det
    v = (aa * db - ab * da) / det
    return np.column_stack((1 - u - v, u, v))


def ray_samples(vertices, faces, origin, directions):
    tree = BVHTree.FromPolygons(vertices, faces, all_triangles=True)
    hits = np.empty_like(directions)
    indices = np.empty(len(directions), dtype=np.int32)
    start = Vector(origin)
    for i, direction in enumerate(directions):
        point, _normal, index, _distance = tree.ray_cast(start, Vector(direction))
        if point is None:
            raise ValueError("Cannot sample the soft body surface from its center")
        hits[i] = point
        indices[i] = index
    triangles = faces[indices]
    return hits, triangles, barycentric(hits, vertices[triangles])


def smooth_shell(vertices, faces):
    """One Loop subdivision for transferring motion to the render surface."""
    count = len(vertices)
    oriented = faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
    edges, index = np.unique(np.sort(oriented, axis=1), axis=0, return_inverse=True)
    index = index.ravel()
    a, b = edges.T
    degree = np.bincount(edges.ravel(), minlength=count)
    beta = (.625 - (.375 + .25 * np.cos(2 * math.pi / degree)) ** 2) / degree
    stencil = np.zeros((count + len(edges), count))
    ids = np.arange(count)
    stencil[ids, ids] = 1 - degree * beta
    stencil[a, b], stencil[b, a] = beta[a], beta[b]
    mids = count + np.arange(len(edges))
    stencil[mids, a] = stencil[mids, b] = 3. / 8.
    np.add.at(stencil, (count + index, faces[:, [2, 0, 1]].ravel()), 1. / 8.)
    m, n, p = (count + index.reshape(-1, 3)).T
    i, j, k = faces.T
    refined = np.concatenate((np.column_stack((i, m, p)), np.column_stack((j, n, m)),
                              np.column_stack((k, p, n)), np.column_stack((m, n, p))))
    return stencil, refined


def pin_weights(obj, cfg):
    if not cfg.pin_group:
        return None
    return group_weights(obj, cfg.pin_group, "The pin group is missing")


def follows_skin(obj):
    if obj.volumetric_gel.region_group or (obj.parent and obj.parent_type == 'BONE'):
        return True
    # Match the exact index-preserving prefix used for the physics input.
    return any(mod.type == 'ARMATURE' and mod.object and mod.show_viewport
               for mod in list(obj.modifiers)[:region_slot(obj, include_cache=True)])


def simulation_input(context, obj):
    if not follows_skin(obj):
        return None
    prefix = list(obj.modifiers)[:region_slot(obj, include_cache=True)]
    deformers = {m.name for m in prefix if m.type not in {'NODES', 'COLLISION'}}
    if not deformers and not obj.data.shape_keys:
        return None
    # Sample the deform-only input, excluding the preview/cache itself and downstream
    # topology changes. Share the original mesh, shape keys, rig and animation.
    source = obj.copy()
    try:
        source.name = "Soft Body Input"
        source[LIVE_TAG] = True
        for mod in list(source.modifiers):
            if mod.name not in deformers:
                source.modifiers.remove(mod)
        follow = source.constraints.new('COPY_TRANSFORMS')
        follow.target = obj
        source.hide_render = source.hide_select = True
        context.scene.collection.objects.link(source)
        source.hide_set(True)
        return source
    except Exception:
        bpy.data.objects.remove(source, do_unlink=True)
        raise


def simulation_mesh(obj, rest, cfg, pinning, *, resolution=None):
    mesh = obj.data
    mesh.calc_loop_triangles()
    faces = np.array([face.vertices[:] for face in mesh.loop_triangles], dtype=np.int32)
    if len(faces) < 4 or not np.isfinite(rest).all():
        raise ValueError("The soft body needs a closed mesh with nonzero volume")
    edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    unique_edges, inverse, counts = np.unique(np.sort(edges, axis=1), axis=0, return_inverse=True, return_counts=True)
    if (len(np.unique(faces)) != len(rest) or np.any(counts != 2) or
            np.any(np.bincount(inverse.ravel(), np.sign(edges[:, 1] - edges[:, 0])))):
        raise ValueError("The soft body needs a closed, consistently wound surface without loose vertices")
    # The ray sampler needs one boundary; nested closed shells can have valid
    # edge incidence and winding while projecting onto the same directions.
    neighbors = [[] for _ in range(len(rest))]
    for a, b in unique_edges:
        neighbors[a].append(b)
        neighbors[b].append(a)
    visited = {0}
    pending = [0]
    while pending:
        for neighbor in neighbors[pending.pop()]:
            if neighbor not in visited:
                visited.add(neighbor)
                pending.append(neighbor)
    if len(visited) != len(rest):
        raise ValueError("Use one connected closed surface per soft body")
    local = rest - rest.mean(axis=0)
    tri = local[faces]
    signed = np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2]))
    if abs(signed.sum()) <= 1e-12 * np.ptp(local, axis=0).max() ** 3:
        raise ValueError("Soft body rest volume is zero")
    center = np.einsum("i,ij->j", signed, tri.sum(axis=1)) / (4 * signed.sum())
    offsets = local - center
    tri = offsets[faces]
    if np.any(np.sign(signed.sum()) * np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])) <= 0):
        raise ValueError("The entire soft body surface must be visible from its volume centroid")
    center += rest.mean(axis=0)

    ico = bmesh.new()
    try:
        bmesh.ops.create_icosphere(ico, subdivisions=int(resolution or cfg.resolution), radius=1.)
        ico.verts.index_update()
        directions = np.array([v.co[:] for v in ico.verts])
        shell_faces = np.array([[v.index for v in f.verts] for f in ico.faces])
    finally:
        ico.free()
    shell, skin_triangles, skin_weights = ray_samples(offsets, faces, np.zeros(3), directions)
    layers = 2
    nodes = np.concatenate([np.zeros((1, 3))] + [shell * (i / layers) for i in range(1, layers + 1)])
    pinned = np.zeros(len(nodes), dtype=bool)
    if pinning is not None:
        pinned[-len(shell):] = (pinning[skin_triangles] * skin_weights).sum(axis=1) > .5
    unit = offsets / np.linalg.norm(offsets, axis=1, keepdims=True)
    stencil, refined = smooth_shell(shell, shell_faces)
    _, attach, blend = ray_samples(stencil @ shell, refined, np.zeros(3), unit)
    surface = shell_faces + len(nodes) - len(shell)
    return (nodes + center, prism_tets(shell_faces, len(shell), layers), pinned, attach, blend,
            surface, stencil, skin_triangles, skin_weights)


def mode_changed(cfg, context):
    global _live_error
    obj = cfg.id_data
    was_running = _live is not None and _live.obj == obj
    if was_running:
        stop_live()
    if cfg.enabled and _live is None and obj.name in context.view_layer.objects and obj.mode == 'OBJECT':
        if (cfg.simulation_mode == 'TIMELINE' and not cache_modifier(obj)) or (
                was_running and cfg.simulation_mode == 'LIVE'):
            try:
                start_live(context, obj)
            except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                _live_error = str(exc)


class GelSettings(bpy.types.PropertyGroup):
    simulation_mode: EnumProperty(name="Simulation Mode", items=(
        ('LIVE', "Real Time", "Advance on the preview clock with the timeline paused"),
        ('TIMELINE', "Timeline", "Simulate at the scene frame rate")), default='LIVE', update=mode_changed)
    enabled: BoolProperty(name="Volumetric Soft Body")
    resolution: EnumProperty(name="Simulation Mesh", items=(('2', "Coarse", "85 nodes, 320 tetrahedra"),
                                                           ('3', "Fine", "325 nodes, 1280 tetrahedra")), default='3')
    timeline_samples: IntProperty(name="Timeline Samples per Frame", default=4, min=1, max=16, options=set(),
                                  description="Evaluate animated inputs and record this many soft body samples per frame")
    settle_frames: IntProperty(name="Settle Frames", description="Simulate this many frames before playback begins",
                                         default=0, min=0, max=10000)
    use_grab: BoolProperty(name="Mouse Grab", default=True)
    grab_radius: FloatProperty(name="Grab Radius", default=.22, min=.0001, subtype='DISTANCE')
    density: FloatProperty(name="Density", description="Mass per unit volume in kg/m³",
                           default=1000, min=1, soft_max=2000)
    shear: FloatProperty(name="Shear Modulus", description="Resistance to a change in shape, in Pa",
                         default=1800, min=1, soft_max=20000)
    bulk: FloatProperty(name="Bulk Modulus", description="Resistance to a change in volume, in Pa",
                        default=22000, min=10, soft_max=100000)
    volume_retention: FloatProperty(name="Volume Retention", subtype='PERCENTAGE', default=98., min=0., max=100.,
                                    description="Minimum target volume under pressure, as a percentage of rest volume")
    use_volume_retention: BoolProperty(name="Preserve Volume", default=True)
    damping: FloatProperty(name="Velocity Damping", description="Damping per second; attached soft bodies damp local deformation more than swinging motion",
                           default=2.0, min=0, soft_max=10)
    friction: FloatProperty(name="Contact Friction", default=.55, min=0, soft_max=1)
    surface_smoothing: FloatProperty(name="Skin Smoothing", default=0., min=0., max=1., subtype='FACTOR',
                                     description="Soften fine folds while preserving the overall deformation")
    ground_mode: EnumProperty(name="Ground Plane", items=(
        ('AUTO', "Automatic", "Use Ground Height only when no scene mesh has Collision enabled"),
        ('OFF', "Off", "Only collide with configured objects"),
        ('ON', "Always", "Use Ground Height together with collision objects")), default='AUTO')
    floor: FloatProperty(name="Ground Height", description="World-space Z of the contact plane",
                         default=0, subtype='DISTANCE')
    incline: PointerProperty(name="Inclined Plane", type=bpy.types.Object,
                            description="Stationary contact plane through this object's origin with local +Z facing up")
    region_group: StringProperty(name="Simulation Region",
                                 description="Simulate a weighted surface region attached to the mesh; leave empty to simulate the whole volume")
    region_proxy: EnumProperty(name="Region Proxy", items=(
        ('ORIGINAL', "Original Surface", "Use the painted triangles without welding or simplification"),
        ('BALANCED', "Balanced", "Weld matched seams and simplify thin triangles"),
        ('FAST', "Fast", "Use a coarser proxy for faster preview with less local detail")),
        default='BALANCED')
    region_depth: FloatProperty(name="Tissue Depth", subtype='DISTANCE', default=.03, min=.00001,
                                description="Depth of the attached tissue beneath the selected surface")
    pin_group: StringProperty(name="Pin Group", description="Fix surface nodes with interpolated weight above 0.5")
    pin_target: PointerProperty(name="Pin Target", type=bpy.types.Object,
                                description="Move the pin group relative to this object at the start of the bake")
    collider: PointerProperty(name="Capsule Collider", type=bpy.types.Object)
    start: FloatVectorProperty(name="Capsule Start", description="First endpoint in collider local coordinates",
                               subtype='TRANSLATION', default=(0, 0, 0))
    end: FloatVectorProperty(name="Capsule End", description="Second endpoint in collider local coordinates",
                             subtype='TRANSLATION', default=(0, 0, 1))
    radius: FloatProperty(name="Capsule Radius", description="World-space radius of the collision capsule",
                          default=.1, min=.0001, subtype='DISTANCE')


def input_samples(context, obj, cfg):
    graph = context.evaluated_depsgraph_get()
    matrix = obj.evaluated_get(graph).matrix_world.copy()
    if abs(matrix.to_3x3().determinant()) < 1e-12:
        raise ValueError("The soft body object has a singular transform")
    ends = None
    if cfg.collider:
        if cfg.collider == obj:
            raise ValueError("Choose a separate collider object")
        ends = transform(np.array((cfg.start[:], cfg.end[:])), cfg.collider.evaluated_get(graph).matrix_world)
    pin_matrix = None
    if cfg.pin_target:
        if obj == cfg.pin_target:
            raise ValueError("Choose a separate pin target")
        pin_matrix = cfg.pin_target.evaluated_get(graph).matrix_world.copy()
        if abs(pin_matrix.to_3x3().determinant()) < 1e-12:
            raise ValueError("The pin target has a singular transform")
    return matrix, ends, pin_matrix


def project_skin_contacts(positions, current, radius, floor, incline, edge_width=0.):
    if current is not None:
        _, n, d = contact(positions, *current)
        depth = radius - d
        push = np.maximum(depth, 0.)
        if edge_width > 0.:
            # A C1 transition removes the sharp normal break at the
            # capsule rim. The correction always stays outside the tool.
            push += np.maximum(edge_width - np.abs(depth), 0.) ** 2 / (4 * edge_width)
        positions += push[:, None] * n
    positions[:, 2] = np.maximum(positions[:, 2], floor)
    if incline is not None:
        positions += np.maximum(incline[1] - positions @ incline[0], 0)[:, None] * incline[0]


def pin_support_offset(points, floor, incline):
    # Translate the attachment as a unit. Flattening individual pins onto the
    # floor can leave even a completely pinned tetrahedron with zero volume.
    shift = np.zeros(3)
    if incline is not None:
        normal, height = incline
        shift = max(0., height - (points @ normal).min()) * normal
    shift[2] += max(0., floor - points[:, 2].min() - shift[2])
    return shift


def attachment_rotation(start, goal):
    if len(start) >= 3:
        u, sigma, vt = np.linalg.svd(start.T @ goal)
        if sigma[1] > 1e-10 * sigma[0]:
            u[:, -1] *= np.linalg.det(u @ vt)
            return (u @ vt).T
    return np.eye(3)


class LivePinSweep:
    """Bound kinematic motion while retaining the shape of rotating attachment patches."""

    def __init__(self, gel, target, seconds, driven=None):
        self.start = gel.x.copy() if target is None else gel.x[gel.pinned]
        if driven is not None:
            self.start = self.start[driven]
        self.target = self.start if target is None else target
        travel = np.linalg.norm(self.target - self.start, axis=1).max()
        budget = max(1.75 * gel.min_altitude, .4 * gel.contact_speed * seconds)
        self.limit = min(1., budget / max(travel, 1e-12))
        self.rotation = None

    def fit(self):
        if self.rotation is None:
            self.origin = self.start.mean(axis=0)
            self.dest = self.target.mean(axis=0)
            self.rotation = Matrix(attachment_rotation(self.start - self.origin,
                                                      self.target - self.dest)).to_quaternion()
            if self.rotation.w < 0.:
                self.rotation.negate()

    def carry(self, gel, floor, incline, meshes, capsule_bounds, skin):
        """Transport excess rigid motion only through space clear of contacts."""
        if self.limit >= 1.:
            return None
        self.fit()
        # Keep a bounded residual for the elastic solve even on a large jump.
        # Bound the arc length, not just the chord between attachment samples.
        angle = self.rotation.angle
        drift = self.dest - self.origin
        radius = np.linalg.norm(self.start - self.origin, axis=1).max()
        arc = np.linalg.norm(drift) + angle * radius
        budget = self.limit * np.linalg.norm(self.target - self.start, axis=1).max()
        if arc <= budget:
            return None
        fraction = 1. - .8 * budget / arc
        bounds = [(m.tree.low[1], m.tree.high[1]) for m in meshes.values()]
        if capsule_bounds is not None:
            bounds.append(capsule_bounds)
        points = gel.x if skin is None else np.concatenate((gel.x, skin))
        centered = points - self.origin
        radius = np.linalg.norm(centered, axis=1).max()
        low, high = points.min(0), points.max(0)
        axis = np.asarray(self.rotation.axis)
        axis_projection = np.sqrt(np.maximum(0., 1. - axis ** 2))

        def trial(t):
            turn = np.asarray(Quaternion().slerp(self.rotation, t).to_matrix(), dtype=float)
            shift = self.origin + drift * t - self.origin @ turn.T
            end = points @ turn.T + shift
            # Maximum deviation of the rotation arc from its chord.
            sag = radius * (1. - math.cos(.5 * t * angle))
            if min(low[2], end[:, 2].min()) - sag * axis_projection[2] < min(low[2], floor) - 1e-9:
                return None
            if incline is not None:
                n, h = incline
                start_height = (points @ n).min()
                normal_sag = sag * math.sqrt(max(0., 1. - (axis @ n) ** 2))
                if min(start_height, (end @ n).min()) - normal_sag < min(start_height, h) - 1e-9:
                    return None
            swept_low = np.minimum(low, end.min(0)) - sag * axis_projection
            swept_high = np.maximum(high, end.max(0)) + sag * axis_projection
            if any(np.all(swept_high > lo + 1e-9) and np.all(swept_low < hi - 1e-9) for lo, hi in bounds):
                return None
            return turn, shift

        transform = trial(fraction)
        if transform is None:
            # Approach an obstacle without skipping across it. Leave contact
            # and the rest of the motion to the ordinary swept solver.
            lo, hi = 0., fraction
            for _ in range(6):
                mid = .5 * (lo + hi)
                safe = trial(mid)
                if safe is None:
                    hi = mid
                else:
                    lo, transform = mid, safe
        if transform is not None:
            turn, shift = transform
            gel.x[:] = gel.x @ turn.T + shift
            velocity = np.average(gel.v, axis=0, weights=gel.mass)
            gel.v[:] = velocity + (gel.v - velocity) @ turn.T
        return transform

    def sample(self, start, goal, fraction):
        if fraction >= 1.:
            return goal
        if fraction <= 0. or np.array_equal(start, goal):
            return start
        # Linear interpolation collapses a rigid patch during a half-turn.
        # Separate its best-fit rotation from the residual skin deformation.
        self.fit()
        a = start - self.origin
        b = (goal - self.dest) @ np.asarray(self.rotation.to_matrix())
        turn = Quaternion().slerp(self.rotation, fraction)
        return (self.origin + fraction * (self.dest - self.origin) +
                (a + fraction * (b - a)) @ np.asarray(turn.to_matrix()).T)

    def support_offset(self, pins, floor, incline, meshes, seconds):
        shift = pin_support_offset(pins, floor, incline)
        if meshes:
            # Resolve a swept face hit as a translation of the pin patch, rather
            # than letting kinematic vertices thread through a finite collider.
            mobile = np.ones(len(pins), dtype=bool)
            for _ in range(3):
                moved = pins + shift
                projected = moved.copy()
                meshes.project(self.start, projected, None, mobile, 0., 1., seconds, 0.)
                delta = projected - moved
                distance2 = np.einsum('ij,ij->i', delta, delta)
                deepest = distance2.argmax()
                if distance2[deepest] <= 1e-18:
                    break
                shift += delta[deepest]
                shift += pin_support_offset(pins + shift, floor, incline)
        return shift

    def recover(self, gel, floor, incline, ends, radius, seconds):
        """Try to unload a jammed volume in the current attachment frame."""
        start = gel.x.copy()
        attached = gel.pinned.any()
        rest_pins = gel.rest[gel.pinned] if attached else gel.rest
        velocity = gel.v.copy()
        affected = gel.strained_nodes()
        rest_center = rest_pins.mean(axis=0)
        start_center = self.start.mean(axis=0)
        mobile = ~gel.pinned
        tolerance = 1e-6 * gel.min_altitude
        meshes = gel.mesh_contacts
        capsule_depth = gel._contact_depth(ends, radius) if ends is not None else 0.
        mesh_depth = meshes.residual(start, start, mobile, 1., 1., seconds) if meshes else 0.
        # Carry the free mass a short distance with the pins, then relax strain
        # toward the rigidly aligned rest shape. Recheck contacts and volumes
        # on each candidate; a blocked attachment must still be able to withdraw.
        for fraction in ((self.limit * .5, self.limit * .125, 0.) if attached else (0.,)):
            pins = self.sample(self.start, self.target, fraction)
            shift = self.support_offset(pins, floor, incline, meshes, seconds) if attached else np.zeros(3)
            pins = pins + shift
            center = pins.mean(axis=0)
            turn = attachment_rotation(self.start - start_center, pins - center)
            carried = (start - start_center) @ turn.T + center
            carried_v = velocity @ turn.T
            turn = attachment_rotation(rest_pins - rest_center, pins - center)
            relaxed = (gel.rest - rest_center) @ turn.T + center
            unloaded_count = -1
            for unload in itertools.chain((0., .25, .75), itertools.repeat(1.)):
                if unload == 1.:
                    # Unloading a shared vertex can uncover another folded
                    # neighbour. Continue only while the affected set grows.
                    count = np.count_nonzero(affected)
                    if count == unloaded_count:
                        break
                    unloaded_count = count
                gel.x[:] = carried
                gel.v[:] = carried_v
                if unload:
                    gel.x[affected] += unload * (relaxed[affected] - carried[affected])
                    gel.v[affected] *= 1. - unload
                if attached:
                    gel.x[gel.pinned] = pins
                gel._project_analytic_contacts(floor, incline, ends, np.zeros_like(ends) if ends is not None else None, radius)
                if meshes:
                    meshes.project(start, gel.x, gel.v, mobile, 1., 1., seconds, gel.friction)
                    if meshes.residual(start, gel.x, mobile, 1., 1., seconds) > mesh_depth + tolerance:
                        continue
                if ends is not None and gel._contact_depth(ends, radius) > capsule_depth + tolerance:
                    continue
                ratios = gel._volume_ratios()
                if ratios.min() >= (.08 if unload < 1. else .04):
                    return fraction, shift
                affected[gel.tets[ratios < .08].ravel()] = True
        gel.x[:] = start
        gel.v[:] = velocity
        gel.v[affected] *= .25
        return 0., np.zeros(3)


class Simulation:
    """One material state and skin binding for both baking and live preview."""

    def __init__(self, context, obj, cfg, source_obj=None):
        self.source_obj = source_obj
        scene = context.scene
        matrix, previous, pin_matrix = input_samples(context, obj, cfg)
        count = len(obj.data.vertices)
        source = np.empty(3 * count, dtype=np.float32)
        obj.data.vertices.foreach_get("co", source)
        source = source.reshape(-1, 3).astype(float)
        # Blender stores positions and scene acceleration in scene units. The
        # material law uses meters, Pa and kg/m³; convert back only for playback.
        meters = scene.unit_settings.scale_length if scene.unit_settings.system != 'NONE' else 1.
        world = transform(source, matrix) * meters
        weights = group_weights(obj, cfg.region_group, "The simulation region vertex group is missing") if cfg.region_group else None
        pinning = pin_weights(obj, cfg)
        self.region = None
        self.after_skin = follows_skin(obj)
        self.skin_pins = self.after_skin and weights is None and pinning is not None
        if self.after_skin:
            world = self.input_surface(context, source, matrix, meters)
        solid = None
        if weights is not None:
            self.region = SurfaceRegion(obj, weights, pinning, world, cfg.region_proxy)
            # On a closed solid the fixed end is a boundary condition. Pinning
            # an apex just beneath EVERY mobile face instead creates a stiff coating.
            if (cfg.region_proxy != 'ORIGINAL' and len(self.region.shells) == 1 and len(self.region.shells[0][0]) == count
                    and pin_matrix is None and source_obj is None and not obj.data.shape_keys):
                fixed = weights == 0
                if pinning is not None:
                    fixed |= pinning > .5
                try:
                    candidate = simulation_mesh(obj, world, cfg, fixed, resolution='2' if cfg.region_proxy == 'FAST' else cfg.resolution)
                except ValueError:
                    candidate = None  # Concave patches still use their local tissue mesh.
                if candidate is not None:
                    surface_pins = candidate[2][-len(candidate[-1]):]
                    if not surface_pins.all() and (not fixed.any() or surface_pins.any()):
                        solid = candidate
                        self.region = None
                        self.skin_pins = True
                        pinning = np.maximum(1. - weights, pinning if pinning is not None else 0.)
            if self.region:
                world = world[self.region.ids]
        self.contacts = SceneContacts(obj, meters)
        self.contacts.sample(context, 0.)
        floor = self.ground(cfg, meters)
        self.skin_previous = world.copy() if self.contacts.meshes else None

        if previous is not None:
            previous = previous * meters
        if not self.region and len(world) and world[:, 2].min() < floor - 1e-5 * meters:
            raise ValueError("Start with the soft body above the ground or lower Ground Height")
        incline = None
        if cfg.incline:
            if cfg.incline == obj:
                raise ValueError("Choose a separate object for the inclined plane")
            plane_matrix = cfg.incline.evaluated_get(context.evaluated_depsgraph_get()).matrix_world
            # Transform the plane normal as a covector (also handles sheared parent transforms).
            basis = np.asarray(plane_matrix.to_3x3())
            normal = np.linalg.solve(basis.T, (0., 0., 1.))
            normal /= np.linalg.norm(normal)
            if normal[2] <= 0:
                raise ValueError("The inclined plane's local +Z must face upward")
            offset = normal @ np.asarray(plane_matrix.translation) * meters
            if not self.region and cfg.incline.session_uid not in self.contacts.meshes and np.min(world @ normal) < offset - 1e-5 * meters:
                raise ValueError("Start with the soft body above the inclined plane")
            incline = normal, offset
        if self.region:
            region = self.region
            nodes = region.nodes(world, self.signed_depth(cfg, meters, matrix))
            tets, pinned, surface = region.tets, region.pinned, region.faces
            pinning = region.pin_weights
            explicit = np.r_[(pinning > .5) & (region.weights[:, 0] > 0.), np.zeros(len(surface), dtype=bool)]
            self.driven_pins = explicit[pinned]
        else:
            (nodes, tets, pinned, self.attach, self.weights, surface, self.stencil,
             self.skin_triangles, self.skin_bary) = solid or simulation_mesh(obj, world, cfg, pinning)
            explicit = pinned.copy()
            self.core_weights = None
            if self.after_skin and pin_matrix is None:
                bone_parent = obj.parent is not None and obj.parent_type == 'BONE'
                if pinning is None or (solid is not None and bone_parent and not explicit.any()):
                    # Carry the interior with the skeleton and leave the shell dynamic.
                    shell = nodes[-len(self.skin_triangles):]
                    pinned[:-len(shell)] = True
                    basis = np.column_stack((np.ones(len(shell)), shell - nodes[0]))
                    self.core_weights = np.linalg.lstsq(basis.T, [1., 0., 0., 0.], rcond=None)[0]
                elif not explicit.any() and solid is None:
                    raise ValueError("The pin group does not cover a simulation node; enlarge it or increase resolution")
        if pin_matrix is not None:
            if not np.any(explicit):
                raise ValueError("The pin target needs a pin group covering at least one simulation node")
            inv_target = pin_matrix.inverted()
            self.pin_local = transform(nodes[explicit] / meters, inv_target)
        if self.skin_pins or pin_matrix is not None:
            self.skin_mask = pinning > 0
            self.skin_weights = pinning[self.skin_mask, None]
            if pin_matrix is not None:
                self.skin_local = transform(world[self.skin_mask] / meters, inv_target)
        gel = Gel(nodes, tets, pinned, cfg.density, cfg.shear, cfg.bulk, cfg.damping, cfg.friction, surface)
        gel.kernels = live_kernels(gel)
        self.obj, self.cfg, self.scene = obj, cfg, scene
        self.source, self.world, self.meters = source, world, meters
        self.gel, self.previous, self.incline = gel, previous, incline
        self.preview_base = np.zeros_like(source) if self.after_skin else source
        self.region_base_velocity = None
        self.accepted_pose = world
        self.accepted_pin_skin = world[self.skin_mask] if pin_matrix is not None else None
        self.skin_filter = None
        self.material = tuple(getattr(cfg, field) for field in SOLVER_FIELDS)

    def input_surface(self, context, source, matrix, meters):
        if self.source_obj:
            mesh = self.source_obj.evaluated_get(context.evaluated_depsgraph_get()).data
            if len(mesh.vertices) != len(source):
                raise ValueError("The simulation region input topology changed")
            points = np.empty(3 * len(source), dtype=np.float32)
            mesh.vertices.foreach_get('co', points)
            source = points.reshape(-1, 3)
        if self.region and self.region.shells:
            self.shell_rest = transform(source.astype(np.float64, copy=False), matrix) * meters
            return self.shell_rest[self.region.ids]
        if self.region:
            source = source[self.region.ids]
        return transform(source.astype(np.float64, copy=False), matrix) * meters

    @staticmethod
    def signed_depth(cfg, meters, matrix):
        return math.copysign(cfg.region_depth * meters, matrix.to_3x3().determinant())

    def update_region(self, context, matrix, seconds, interactive):
        region, gel = self.region, self.gel
        surface = self.input_surface(context, self.source, matrix, self.meters)
        base_velocity = None
        if not np.array_equal(surface, self.world):
            rest = region.nodes(surface, self.signed_depth(self.cfg, self.meters, matrix))
            # Integrate relative to the moving skin. Transport the previous strain,
            # and convert world velocity into the new pose frame for this step.
            base_velocity = (rest - gel.rest) / seconds
            strain = gel.x - gel.rest
            velocity = gel.v
            if interactive:
                rotations = region.pose_rotations(gel.rest, rest)
                if rotations is not None:
                    strain = np.einsum('nij,nj->ni', rotations, strain)
                    previous = self.region_base_velocity if self.region_base_velocity is not None else 0.
                    velocity = previous + np.einsum('nij,nj->ni', rotations, velocity - previous)
            gel.set_rest_geometry(rest, *self.material)
            if interactive:
                # Bound the impulse from a discontinuous edit in the new skin pose.
                speed = np.linalg.norm(base_velocity, axis=1, keepdims=True)
                limit = min(.4 * gel.contact_speed, .45 * gel.min_altitude / seconds)
                base_velocity *= np.minimum(1., limit / np.maximum(speed, 1e-15))
            gel.x[:] = rest + strain
            gel.v[:] = velocity - base_velocity
            if interactive:
                bad = gel._volume_ratios() < .15
                if bad.any():
                    affected = np.zeros(len(rest), dtype=bool)
                    affected[gel.tets[bad].ravel()] = True
                    gel.relax_region(affected)
            self.world = surface
        self.region_base_velocity = base_velocity
        return self.gel.rest[self.gel.pinned].copy(), base_velocity

    def ground(self, cfg, meters):
        enabled = cfg.ground_mode == 'ON' or (cfg.ground_mode == 'AUTO' and not self.contacts.meshes)
        return cfg.floor * meters if enabled else -np.inf

    def relax_skin(self, positions, amount):
        if self.skin_filter is None:
            edges = np.empty(2 * len(self.obj.data.edges), dtype=np.int32)
            self.obj.data.edges.foreach_get("vertices", edges)
            edges = edges.reshape(-1, 2)
            a, b = edges.T
            row, col = np.r_[a, b], np.r_[b, a]
            degree = np.bincount(row, minlength=len(self.world))
            order = np.argsort(row, kind='stable')
            zero_mean = self.world - self.world.mean(axis=0)
            offsets = np.r_[0, degree.cumsum()].astype(np.int32)
            self.skin_filter = (col[order], offsets, 1. / degree[:, None],
                                zero_mean, np.linalg.pinv(zero_mean))
        adjacent, offsets, inv_degree, basis, fit = self.skin_filter
        # Only relax the non-affine detail of the contact-resolved skin.
        # Translation, rotation and uniform squash or expansion are reproduced.
        affine = basis @ (fit @ positions) + positions.mean(axis=0)
        detail = np.ascontiguousarray(positions - affine)
        passes = 8
        if not (self.gel.kernels and self.gel.kernels.relax_skin(detail, offsets, adjacent, amount, passes)):
            for _ in range(passes):
                average = np.add.reduceat(detail[adjacent], offsets[:-1], axis=0) * inv_degree
                detail += amount * (average - detail)
        return affine + detail

    def step(self, context, seconds, grab=None, *, interactive=False):
        obj, cfg, gel = self.obj, self.cfg, self.gel
        meters, incline = self.meters, self.incline
        matrix, current, pin_matrix = input_samples(context, obj, cfg)
        targets, base_velocity = None, None
        if self.region:
            targets, base_velocity = self.update_region(context, matrix, seconds, interactive)
        posed = self.world
        if self.after_skin and not self.region:
            posed = self.input_surface(context, self.source, matrix, meters)
            surface_motion = np.einsum("ij,ijk->ik", self.skin_bary, (posed - self.world)[self.skin_triangles])
            if pin_matrix is None:
                ns = len(surface_motion)
                if self.core_weights is None:
                    targets = (gel.rest[-ns:] + surface_motion)[gel.pinned[-ns:]]
                    if not len(targets):
                        targets = None
                else:
                    center_motion = self.core_weights @ surface_motion
                    layers = (len(gel.rest) - 1) // ns
                    core_motion = [center_motion[None, :]]
                    for layer in range(1, layers):
                        core_motion.append(center_motion + (surface_motion - center_motion) * (layer / layers))
                    targets = gel.rest[gel.pinned] + np.concatenate(core_motion)
        gel = self.gel
        retention = cfg.volume_retention * .01 if cfg.use_volume_retention else 0.
        gel.volume_retention = 0. if self.region else retention
        self.contacts.sample(context, seconds, gel, interactive)
        gel.mesh_contacts = self.contacts if self.contacts.meshes else None
        if cfg.incline and cfg.incline.session_uid in self.contacts.meshes:
            incline = None
        floor, radius = self.ground(cfg, meters), cfg.radius * meters
        gravity = np.array(self.scene.gravity) * meters if self.scene.use_gravity else np.zeros(3)
        material = tuple(getattr(cfg, field) for field in SOLVER_FIELDS)
        if material != self.material:
            gel.set_material(*material)
            self.material = material
        if cfg.collider and cfg.collider.session_uid in self.contacts.meshes:
            current = None
        if current is not None:
            current = current * meters
            if self.previous is None:
                self.previous = current.copy()
        pin_skin = None
        if pin_matrix is not None:
            pin_skin = transform(self.skin_local, pin_matrix) * meters
            driven = transform(self.pin_local, pin_matrix) * meters
            if self.region:
                if interactive:
                    motion = LivePinSweep(gel, driven, seconds, self.driven_pins)
                    driven = motion.sample(motion.start, driven, motion.limit)
                    pin_skin = motion.sample(self.accepted_pin_skin, pin_skin, motion.limit)
                targets[self.driven_pins] = driven
            else:
                targets = driven
            if not interactive and driven[:, 2].min() < floor - 1e-5 * meters:
                raise ValueError("The animated pins move below the ground")
            if not interactive and incline is not None and np.min(driven @ incline[0]) < incline[1] - 1e-5 * meters:
                raise ValueError("The animated pins move below the inclined plane")
        requested_pose = posed
        sweep = None
        accepted = 1.
        step_shift = np.zeros(3)
        if interactive and not self.region and targets is None and gel.pinned.any():
            targets = gel.rest[gel.pinned]
        if interactive and not self.region and targets is not None:
            # A user can move an anchor below the support plane and pull it back.
            shift = pin_support_offset(targets, floor, incline)
            if np.any(shift):
                targets = targets + shift
                if pin_skin is not None:
                    pin_skin = pin_skin + shift
                elif self.after_skin:
                    posed = posed + shift
                    surface_motion = surface_motion + shift
            sweep = LivePinSweep(gel, targets, seconds)
            if grab is None and sweep.limit < 1.:
                bounds = None
                if current is not None:
                    ends = np.concatenate((self.previous, current))
                    bounds = ends.min(0) - radius, ends.max(0) + radius
                carried = sweep.carry(gel, floor, incline, self.contacts.meshes, bounds, self.skin_previous)
                if carried is not None:
                    turn, shift = carried
                    if self.after_skin:
                        self.accepted_pose = self.accepted_pose @ turn.T + shift
                    if self.accepted_pin_skin is not None:
                        self.accepted_pin_skin = self.accepted_pin_skin @ turn.T + shift
                    sweep = LivePinSweep(gel, targets, seconds)

        def advance(refinement, fraction=1.):
            nonlocal accepted, step_shift
            pins = targets
            spring = grab
            if fraction < 1.:
                gel.v[gel.strained_nodes()] *= fraction
                if grab is not None:
                    ids, goals, weights = grab
                    spring = ids, gel.x[ids] + fraction * (goals - gel.x[ids]), weights
            if sweep is not None:
                accepted = fraction * sweep.limit
                pins = sweep.sample(sweep.start, targets, accepted)
                step_shift = sweep.support_offset(pins, floor, incline, gel.mesh_contacts, seconds)
                pins = pins + step_shift

            if interactive and current is not None:
                return gel.advance_live_collider(seconds, gravity, floor, self.previous, current, radius,
                                                 pins, incline, spring, refinement)
            gel.advance(seconds, gravity, floor, self.previous, current, radius, pins, incline,
                        spring, interactive=interactive, refinement=refinement)
            return current

        if self.region:
            # A bone can drive the attachment *inside* a collider, leaving no hard
            # contact solution for a thin tet. Load the material compliantly, then
            # resolve the visible surface against the exact collider below.
            n = len(self.world)
            predicted = gel.x[:n]
            projected = predicted.copy()
            project_skin_contacts(projected, current, radius, floor, incline)
            if gel.mesh_contacts:
                start = self.skin_previous if self.skin_previous is not None else predicted
                self.contacts.project(start, projected, None, ~gel.pinned[:n], 0., 1., seconds, cfg.friction)
            gap = projected - predicted
            depth = cfg.region_depth * meters
            length = np.linalg.norm(gap, axis=1, keepdims=True)
            load = gap * np.minimum(1., .35 * depth / np.maximum(length, 1e-20))
            acceleration = np.broadcast_to(gravity, gel.x.shape).copy()
            acceleration[:n] += (gel.shear / cfg.density / depth ** 2) * load
            mesh_contacts = gel.mesh_contacts
            gel.mesh_contacts = None
            try:
                if interactive:
                    fraction = gel.advance_live_region(seconds, acceleration, targets, grab)
                    if pin_skin is not None and fraction < 1.:
                        base = self.world[self.skin_mask]
                        pin_skin = base + fraction * (pin_skin - base)
                    if pin_skin is not None:
                        self.accepted_pin_skin = pin_skin
                else:
                    gel.advance(seconds, acceleration, -np.inf, None, None, 0., targets, grab=grab)
            finally:
                gel.mesh_contacts = mesh_contacts
            if base_velocity is not None:
                gel.v += base_velocity
        else:
            if interactive:
                try:
                    current = self.contacts.advance_live(gel, advance)
                except (_ContactStepRejected, FloatingPointError):
                    current = self.previous
                    if sweep is None:
                        LivePinSweep(gel, None, seconds).recover(gel, floor, incline, current, radius, seconds)
                    accepted = 0.
                if sweep is not None and accepted == 0.:
                    accepted, step_shift = sweep.recover(gel, floor, incline, current, radius, seconds)
            else:
                current = advance(1)
            if sweep is not None:
                if self.after_skin:
                    posed = sweep.sample(self.accepted_pose, posed, accepted) + step_shift
                    self.accepted_pose = posed
                    if accepted < 1. or np.any(step_shift):
                        surface_motion = np.einsum("ij,ijk->ik", self.skin_bary, (posed - self.world)[self.skin_triangles])
                if pin_skin is not None:
                    pin_skin = sweep.sample(self.accepted_pin_skin, pin_skin, accepted) + step_shift
                    project_skin_contacts(pin_skin, None, 0., floor, incline)
                    self.accepted_pin_skin = pin_skin
        if self.region:
            offset = gel.x[:len(self.world)] - self.world
            if cfg.surface_smoothing > 0.:
                offset = self.region.smooth_offsets(offset, cfg.surface_smoothing)
            positions = self.world + offset
        else:
            shell = (gel.x - gel.rest)[-self.stencil.shape[1]:]
            if self.after_skin:
                shell = shell - surface_motion
            positions = posed + np.einsum("ij,ijk->ik", self.weights, (self.stencil @ shell)[self.attach])
            if cfg.surface_smoothing > 0.:
                project_skin_contacts(positions, current, radius, floor, incline)
                if self.after_skin:
                    positions = posed + self.relax_skin(positions - posed, cfg.surface_smoothing)
                else:
                    positions = self.relax_skin(positions, cfg.surface_smoothing)
        if pin_matrix is not None and not self.skin_pins:
            positions[self.skin_mask] += self.skin_weights * (pin_skin - positions[self.skin_mask])
        project_skin_contacts(positions, current, radius, floor, incline, .22 * radius * cfg.surface_smoothing)
        if gel.mesh_contacts:
            if self.skin_previous is None:
                self.skin_previous = positions.copy()
            mobile = np.ones(len(positions), dtype=bool)
            if self.skin_pins or pin_matrix is not None:
                mobile[self.skin_mask] = self.skin_weights[:, 0] < 1.
            self.contacts.project(self.skin_previous, positions, None, mobile, 0., 1., seconds, cfg.friction)
            self.skin_previous = positions.copy()
        else:
            self.skin_previous = None
        self.previous = current
        if self.region:
            delta = np.zeros_like(self.source)
            if retention and self.region.open_faces.any():
                before = positions.copy()
                if self.region.retain_surface(positions, gel, retention):
                    project_skin_contacts(positions, current, radius, floor, incline)
                    if gel.mesh_contacts:
                        self.contacts.project(before, positions, None, ~gel.pinned[:len(positions)], 0., 1., seconds, cfg.friction)
            if cfg.pin_group:
                # Display smoothing and contact projection must respect the
                # same kinematic targets as the material, including moving pins.
                fixed = self.region.pin_weights > .5
                positions[fixed] = gel.x[:len(positions)][fixed]
                if self.skin_previous is not None:
                    self.skin_previous[fixed] = positions[fixed]
            ids = self.region.output_ids
            local = np.asarray(matrix.to_3x3().inverted()).T
            offsets = self.region.display_offsets(positions - self.world)
            if retention and self.region.shells:
                delta[ids] = offsets
                def project(previous, points, mobile):
                    fixed = points[~mobile].copy()
                    project_skin_contacts(points, current, radius, floor, incline)
                    if gel.mesh_contacts:
                        self.contacts.project(previous, points, None, mobile, 1., 1., seconds, cfg.friction)
                    points[~mobile] = fixed
                self.region.retain_shells(self.shell_rest, delta, retention, project)
                return (delta / meters) @ local
            delta[ids] = (offsets / meters) @ local
            return delta
        if self.after_skin:
            if self.skin_pins:
                goal = posed[self.skin_mask] if pin_matrix is None else pin_skin
                if sweep is not None:
                    project_skin_contacts(goal, None, 0., floor, incline)
                positions[self.skin_mask] += self.skin_weights * (goal - positions[self.skin_mask])
            return ((positions - requested_pose) / meters) @ np.asarray(matrix.to_3x3().inverted()).T
        return transform(positions / meters, matrix.inverted()) - self.source


def timeline_sample(context, sim, start, index, rate, seconds):
    """Advance by one physical sample at the evaluated scene time."""
    frame_offset, part = divmod(index, rate)
    scene = context.scene
    frame, sub = start + frame_offset, part / rate
    if scene.frame_current != frame or scene.frame_subframe != sub:
        scene.frame_set(frame, subframe=sub)
    return sim.step(context, seconds / rate)


def solve(context, obj, cfg):
    scene = context.scene
    start, end = scene.frame_start - cfg.settle_frames, scene.frame_end
    count = len(obj.data.vertices)
    rate = cfg.timeline_samples
    sample_count = (end - start) * rate + 1
    if count == 0 or sample_count < 1 or sample_count * count >= 2 ** 31:
        raise ValueError("Unsupported soft body mesh or bake range")
    scene.frame_set(start)
    source_obj = simulation_input(context, obj)
    try:
        sim = Simulation(context, obj, cfg, source_obj)
        seconds = scene.render.fps_base / scene.render.fps
        samples = np.empty((sample_count, count, 3), dtype=np.float32)
        samples[0].fill(0)
        for index in range(1, sample_count):
            samples[index] = timeline_sample(context, sim, start, index, rate, seconds)
            context.window_manager.progress_update(index / rate)
        return start, samples
    finally:
        if source_obj:
            bpy.data.objects.remove(source_obj, do_unlink=True)


def cache_modifier(obj):
    return next((m for m in obj.modifiers if m.type == 'NODES' and m.node_group and m.node_group.get(CACHE_TAG)), None)


def playback_group(group, cache, start, frames, count, rate=1):
    for io in ('INPUT', 'OUTPUT'):
        group.interface.new_socket(name="Geometry", in_out=io, socket_type='NodeSocketGeometry')

    def node(kind, label, x, y):
        n = group.nodes.new(kind)
        n.label = label
        n.location = (x, y)
        return n

    def bind(value, socket):
        if isinstance(value, (int, float)):
            socket.default_value = value
        else:
            group.links.new(value, socket)

    def operation(kind, op, a, b, x, y):
        n = node(kind, "", x, y)
        n.operation = op
        bind(a, n.inputs[0])
        bind(b, n.inputs[1])
        return n.outputs[0]

    src = node('NodeGroupInput', "Input mesh", 0, 400).outputs[0]
    info = node('GeometryNodeObjectInfo', "Baked displacements", 0, -250)
    info.inputs['Object'].default_value = cache
    pos = node('GeometryNodeInputPosition', "Displacement", 220, -350).outputs[0]
    index = node('GeometryNodeInputIndex', "Vertex", 400, -180).outputs[0]
    frame = node('GeometryNodeInputSceneTime', "Timeline", 0, 100).outputs['Frame']
    math_node = 'ShaderNodeMath'
    int_node = 'FunctionNodeIntegerMath'
    local = operation(math_node, 'SUBTRACT', frame, start, 200, 100)
    if rate != 1:
        local = operation(math_node, 'MULTIPLY', local, rate, 310, -60)
    local = operation(math_node, 'MAXIMUM', local, 0, 400, 100)
    local = operation(math_node, 'MINIMUM', local, frames - 1, 600, 100)
    lower = node('FunctionNodeFloatToInt', "First frame", 800, 150)
    lower.rounding_mode = 'FLOOR'
    bind(local, lower.inputs[0])
    first = lower.outputs[0]
    fraction = operation(math_node, 'SUBTRACT', local, first, 1020, 240)
    first = operation(int_node, 'MULTIPLY', first, count, 1000, 40)
    first = operation(int_node, 'ADD', first, index, 1200, 40)
    second = operation(int_node, 'ADD', first, count, 1400, -120)
    offsets = []
    for i, offset_index in enumerate((first, second)):
        sample = node('GeometryNodeSampleIndex', "Frame offset", 1630, 60 - 250 * i)
        sample.data_type = 'FLOAT_VECTOR'
        sample.domain = 'POINT'
        sample.clamp = True
        bind(info.outputs['Geometry'], sample.inputs['Geometry'])
        bind(pos, sample.inputs['Value'])
        bind(offset_index, sample.inputs['Index'])
        offsets.append(sample.outputs['Value'])
    mix = node('ShaderNodeMix', "Subframe interpolation", 1850, 100)
    mix.data_type = 'VECTOR'
    # Mix sockets have repeated names. The enabled sockets match the data type.
    for key, value in zip(('Factor', 'A', 'B'), (fraction, *offsets)):
        bind(value, next(s for s in mix.inputs if s.name == key and s.enabled))
    size = node('GeometryNodeAttributeDomainSize', "Validate vertex count", 1600, 440)
    bind(src, size.inputs['Geometry'])
    match = operation(math_node, 'COMPARE', size.outputs['Point Count'], count, 1830, 440)
    move = node('GeometryNodeSetPosition', "Apply soft body displacements", 2080, 320)
    bind(src, move.inputs['Geometry'])
    bind(match, move.inputs['Selection'])
    bind(next(s for s in mix.outputs if s.enabled), move.inputs['Offset'])
    out = node('NodeGroupOutput', "Mesh", 2300, 320)
    bind(move.outputs['Geometry'], out.inputs[0])


def discard_cache(group, cache):
    if group and not group.users:
        bpy.data.node_groups.remove(group)
    if (cache and cache.type == 'MESH' and cache.get(CACHE_TAG) and
            cache.users == len(cache.users_collection) <= 1):
        mesh = cache.data
        bpy.data.objects.remove(cache, do_unlink=True)
        if not mesh.users:
            bpy.data.meshes.remove(mesh)


def stored_object(group):
    return next((n.inputs['Object'].default_value for n in group.nodes if n.bl_idname == 'GeometryNodeObjectInfo'), None)


def install_cache(obj, start, samples):
    frames, count, _ = samples.shape
    name = obj.name + " - Soft Body Cache"
    mesh = bpy.data.meshes.new(name)
    cache = group = added = None
    mod = cache_modifier(obj)
    old = mod.node_group if mod else None
    old_cache = stored_object(old) if old else None
    try:
        mesh.vertices.add(frames * count)
        mesh.vertices.foreach_set("co", samples.ravel())
        mesh.update()
        cache = bpy.data.objects.new(name, mesh)
        cache[CACHE_TAG] = True
        cache.hide_render = True
        cache.hide_select = True
        obj.users_collection[0].objects.link(cache)
        cache.hide_set(True)
        group = bpy.data.node_groups.new("Volumetric Soft Body Playback", 'GeometryNodeTree')
        group[CACHE_TAG] = True
        playback_group(group, cache, start, frames, count, obj.volumetric_gel.timeline_samples)
        if mod is None:
            mod = added = obj.modifiers.new("Volumetric Soft Body", 'NODES')
        elif mod.name == "Volumetric Gel":
            mod.name = "Volumetric Soft Body"
        obj.modifiers.move(obj.modifiers.find(mod.name), region_slot(obj) if follows_skin(obj) else 0)
        mod.node_group = group
    except Exception:
        if added is not None:
            obj.modifiers.remove(added)
        discard_cache(group, cache)
        if cache is None and not mesh.users:
            bpy.data.meshes.remove(mesh)
        raise
    if old:
        discard_cache(old, old_cache)


def live_group(group, points, count, *, offsets=False, first_index=0):
    """Replace positions in the viewport only, after any baked displacements."""
    for io in ('INPUT', 'OUTPUT'):
        group.interface.new_socket(name="Geometry", in_out=io, socket_type='NodeSocketGeometry')
    nodes, link = group.nodes, group.links.new
    src = nodes.new('NodeGroupInput')
    info = nodes.new('GeometryNodeObjectInfo')
    info.inputs['Object'].default_value = points
    sample = nodes.new('GeometryNodeSampleIndex')
    sample.data_type = 'FLOAT_VECTOR'
    link(info.outputs['Geometry'], sample.inputs['Geometry'])
    link(nodes.new('GeometryNodeInputPosition').outputs[0], sample.inputs['Value'])
    index = nodes.new('GeometryNodeInputIndex').outputs[0]
    if first_index:
        subtract = nodes.new('FunctionNodeIntegerMath')
        subtract.operation = 'SUBTRACT'
        link(index, subtract.inputs[0])
        subtract.inputs[1].default_value = first_index
        index = subtract.outputs[0]
    # Outside a regional sample buffer, Sample Index returns a zero offset.
    sample.clamp = False
    link(index, sample.inputs['Index'])
    size = nodes.new('GeometryNodeAttributeDomainSize')
    link(src.outputs[0], size.inputs['Geometry'])
    match = nodes.new('ShaderNodeMath')
    match.operation = 'COMPARE'
    match.inputs[1].default_value = count
    link(size.outputs['Point Count'], match.inputs[0])
    move = nodes.new('GeometryNodeSetPosition')
    link(src.outputs[0], move.inputs['Geometry'])
    link(match.outputs[0], move.inputs['Selection'])
    link(sample.outputs['Value'], move.inputs['Offset' if offsets else 'Position'])
    link(move.outputs['Geometry'], nodes.new('NodeGroupOutput').inputs[0])


class LiveGel:
    STEP = 1 / 60

    def __init__(self, context, obj, *, compact_region=True):
        self.obj, self.layer = obj, context.view_layer
        self.wake_timer = None
        self.wake_window = None
        self.source_obj = simulation_input(context, obj)
        self.sim = Simulation(context, obj, obj.volumetric_gel, self.source_obj)
        self.binding = self.signature()
        self.grip = None
        count = len(self.sim.source)
        self.preview_slice = slice(0, count)
        if compact_region and self.sim.region and not self.sim.region.shells:
            ids = self.sim.region.output_ids
            self.preview_slice = slice(int(ids[0]), int(ids[-1]) + 1)
        initial = self.sim.preview_base[self.preview_slice]
        self.last_published = None
        mesh = bpy.data.meshes.new("Soft Body Preview Positions")
        self.points = self.group = None
        try:
            mesh.vertices.add(len(initial))
            mesh.vertices.foreach_set("co", np.asarray(initial, dtype=np.float32).ravel())
            mesh.update()
            self.points = bpy.data.objects.new("Soft Body Preview Positions", mesh)
            self.points[LIVE_TAG] = True
            self.points.hide_render = self.points.hide_select = True
            # Unlinked: the Geometry Nodes dependency evaluates these private positions.
            self.group = bpy.data.node_groups.new("Live Volumetric Soft Body", 'GeometryNodeTree')
            self.group[LIVE_TAG] = True
            live_group(self.group, self.points, count, offsets=self.sim.after_skin,
                       first_index=self.preview_slice.start)
            baked = cache_modifier(obj)
            slot = region_slot(obj, include_cache=True) if self.sim.after_skin else 0
            if baked and baked.show_viewport:
                obj[MUTED_CACHE_TAG] = baked.persistent_uid
                baked.show_viewport = False
            self.mod = obj.modifiers.new("Live Volumetric Soft Body", 'NODES')
            self.mod.node_group = self.group
            self.mod.show_render = False
            obj.modifiers.move(obj.modifiers.find(self.mod.name), slot)
        except Exception:
            clean_live_data()
            if self.points is None and not mesh.users:
                bpy.data.meshes.remove(mesh)
            raise
        self.clock = PreviewClock(self.STEP, 3)

    def signature(self):
        cfg = self.obj.volumetric_gel
        return (self.obj.data, cfg.resolution, cfg.region_group, cfg.region_proxy, cfg.region_depth,
                cfg.pin_group, cfg.pin_target, cfg.incline, cfg.collider)

    def grab_at(self, hit):
        """Pick a patch on the deformed surface, keeping its initial offset from the cursor."""
        sim = self.sim
        p = np.asarray(hit) * sim.meters
        ids = sim.gel.surface
        radii = np.linalg.norm(sim.gel.x[ids] - p, axis=1)
        radius = self.obj.volumetric_gel.grab_radius * sim.meters
        mask = (radii < radius) & ~sim.gel.pinned[ids]
        if not mask.any():
            if sim.region:
                return False
            closest = radii.argmin()
            if sim.gel.pinned[ids[closest]]:
                return False
            mask[closest] = True
        dist = radii[mask]
        weights = np.maximum(.12, 1. - (dist / max(radius, dist.min() + 1e-9)) ** 2)
        weights /= weights.max()
        self.grip = ids[mask], sim.gel.x[ids[mask]].copy() - p, weights
        self.pointer = p.copy()
        self.handle = p.copy()
        return True

    def check_setup(self, context):
        sim = self.sim
        if (context.scene != sim.scene or context.view_layer != self.layer or self.obj.mode != 'OBJECT' or
                self.signature() != self.binding or len(self.obj.data.vertices) != len(sim.source) or
                self.mod.node_group != self.group or not self.obj.volumetric_gel.enabled):
            raise ValueError("Soft body preview setup changed")

    def step(self, context, seconds, *, defer_output=False):
        self.check_setup(context)
        sim = self.sim
        if not self.obj.volumetric_gel.use_grab:
            self.grip = None
        spring = None
        if self.grip is not None:
            ids, offsets, weights = self.grip
            # Limit both target speed and spring extension. A speed cap alone
            # still lets the handle build unlimited tension against a floor or pin.
            extent = np.ptp(sim.gel.rest, axis=0).max()
            anchor = np.average(sim.gel.x[ids] - offsets, axis=0, weights=weights)
            pull = self.pointer - anchor
            goal = anchor + pull * min(1., .35 * extent / max(np.linalg.norm(pull), 1e-12))
            goal[2] = max(goal[2], sim.ground(sim.cfg, sim.meters) - offsets[:, 2].min())
            if sim.incline is not None:
                normal, height = sim.incline
                goal += max(0., height - np.min((goal + offsets) @ normal)) * normal
            motion = goal - self.handle
            self.handle += motion * min(1., 4 * extent * seconds / max(np.linalg.norm(motion), 1e-12))
            spring = ids, offsets + self.handle, weights
        with np.errstate(over='raise', invalid='raise', divide='raise'):
            positions = sim.step(context, seconds, spring, interactive=True)
            if not sim.after_skin:
                positions += sim.preview_base
        self.publish(positions, defer_output=defer_output)

    def publish(self, positions, *, defer_output=False):
        sample = np.array(positions[self.preview_slice], dtype=np.float32, order='C', copy=True)
        if self.last_published is not None and np.array_equal(self.last_published, sample):
            if not defer_output:
                self.layer.update()
            return
        mesh = self.points.data
        mesh.vertices.foreach_set("co", sample.ravel())
        publish_sample(mesh, self.layer, evaluate=not defer_output)
        self.last_published = sample

    def tick(self):
        _, steps, delay = self.clock.poll()
        if steps:
            self.step(bpy.context, steps * self.STEP, defer_output=not bpy.app.background)
        return delay

    def remove_wake_timer(self):
        if self.wake_timer is not None:
            try:
                wm = bpy.context.window_manager
                # Closing a window frees its timers on the native side.
                if wm and any(window == self.wake_window for window in wm.windows):
                    wm.event_timer_remove(self.wake_timer)
            except (ReferenceError, RuntimeError):
                pass
            self.wake_timer = None
            self.wake_window = None


def pause_playback(scene, *, restore):
    for win in bpy.context.window_manager.windows:
        if win.scene == scene and win.screen.is_animation_playing:
            with bpy.context.temp_override(window=win):
                if bpy.ops.screen.animation_cancel.poll():
                    bpy.ops.screen.animation_cancel(restore_frame=restore)
            break


class TimelineGel(LiveGel):
    """Follow scene time. On a seek, evaluate intermediate animated inputs in order."""

    def __init__(self, context, obj):
        scene = context.scene
        frame, sub = scene.frame_current, scene.frame_subframe
        self.first = scene.frame_start - obj.volumetric_gel.settle_frames
        try:
            scene.frame_set(self.first)
            # A rewind can rebuild the simulation at a different pose and patch.
            super().__init__(context, obj, compact_region=False)
        finally:
            scene.frame_set(frame, subframe=sub)
        self.sample_index = 0
        self.last = self.current = self.sim.preview_base
        self.displayed = None
        self.settings = None
        self.timing = None

    def parameters(self):
        cfg = self.obj.volumetric_gel
        return (tuple(getattr(cfg, field) for field in MATERIAL_FIELDS), cfg.use_volume_retention, cfg.volume_retention, cfg.ground_mode, cfg.floor,
                cfg.radius, tuple(cfg.start), tuple(cfg.end), self.sim.scene.use_gravity, tuple(self.sim.scene.gravity))

    def tick(self):
        context = bpy.context
        self.check_setup(context)
        scene = self.sim.scene
        frame, sub = scene.frame_current, scene.frame_subframe
        request = (frame, sub)
        first = scene.frame_start - self.obj.volumetric_gel.settle_frames
        rate = self.obj.volumetric_gel.timeline_samples
        timing = (first, scene.frame_end, scene.render.fps_base, scene.render.fps, rate)
        changed = self.timing is not None and self.timing != timing
        self.timing = timing
        self.first = first
        if self.displayed == request:
            if not changed and self.parameters() == self.settings:
                return 1 / 60
            changed = True
        sample_time = min(max((frame - first + sub) * rate, 0.), (scene.frame_end - first) * rate)
        target = math.ceil(sample_time)
        seconds = scene.render.fps_base / scene.render.fps
        deadline = time.monotonic() + .024
        try:
            if changed or target < self.sample_index:
                scene.frame_set(self.first)
                self.sim = Simulation(context, self.obj, self.obj.volumetric_gel, self.source_obj)
                self.last = self.current = self.sim.preview_base
                self.sample_index = 0
            while self.sample_index < target:
                index = self.sample_index + 1
                self.last = self.current
                self.current = self.sim.preview_base + timeline_sample(context, self.sim, first, index, rate, seconds)
                self.sample_index = index
                if time.monotonic() >= deadline:
                    break
        finally:
            if (scene.frame_current, scene.frame_subframe) != request:
                scene.frame_set(frame, subframe=sub)
        if self.sample_index == target:
            positions = self.current
            fraction = sample_time % 1.
            if fraction:
                positions = (1. - fraction) * self.last + fraction * self.current
            self.publish(positions)
            self.displayed = request
            self.settings = self.parameters()
        else:
            self.publish(self.current)
            self.displayed = None
        return .001 if self.sample_index < target else 1 / 60


class GelBake(LiveGel):
    """Accumulate timeline samples in order and commit the cache only on completion."""

    def __init__(self, context, obj, manual):
        scene = context.scene
        self.manual = manual
        self.committed = False
        self.return_frame = scene.frame_current, scene.frame_subframe
        self.rate = obj.volumetric_gel.timeline_samples
        self.start = scene.frame_start - obj.volumetric_gel.settle_frames
        self.total = (scene.frame_end - self.start) * self.rate
        count = len(obj.data.vertices)
        if count == 0 or self.total < 0 or (self.total + 1) * count >= 2 ** 31:
            raise ValueError("Unsupported soft body mesh or bake range")
        self.samples = np.empty((1 + self.total, count, 3), dtype=np.float32)
        self.samples[0].fill(0)
        self.index = 0
        self.displayed_sample = None
        cached = cache_modifier(obj)
        cached_end = cached.node_group.get("partial_end", self.start) if cached else self.start
        self.persisted_index = 0 if manual else max(0, round((cached_end - self.start) * self.rate))
        self.seconds = scene.render.fps_base / scene.render.fps
        try:
            scene.frame_set(self.start)
            super().__init__(context, obj)
        finally:
            scene.frame_set(self.return_frame[0], subframe=self.return_frame[1])

    def tick(self):
        context = bpy.context
        self.check_setup(context)
        scene = self.sim.scene
        request = scene.frame_current, scene.frame_subframe
        target = self.total
        if not self.manual:
            playing = any(w.scene == scene and w.screen.is_animation_playing for w in context.window_manager.windows)
            if not playing:
                self.persist_partial()
                if self.persisted_index:
                    cache_modifier(self.obj).show_viewport = True
                    self.mod.show_viewport = False
                return .05
            target = min(self.total, max(0, math.ceil((request[0] + request[1] - self.start) * self.rate)))
            if target <= self.persisted_index and self.persisted_index:
                # Geometry Nodes reads completed frames directly, including subframes.
                self.mod.show_viewport = False
                cache_modifier(self.obj).show_viewport = True
                return self.STEP
            if self.persisted_index:
                cache_modifier(self.obj).show_viewport = False
                self.mod.show_viewport = True
        deadline = time.monotonic() + .025
        while self.index < target:
            i = self.index + 1
            self.samples[i] = timeline_sample(context, self.sim, self.start, i, self.rate, self.seconds)
            self.index = i
            if time.monotonic() >= deadline:
                break
        index = min(self.index, target)
        if not self.manual and index == target and (scene.frame_current, scene.frame_subframe) != request:
            scene.frame_set(request[0], subframe=request[1])
        self.publish(self.sim.preview_base + self.samples[index])
        self.displayed_sample = index
        redraw_preview_controls()
        if self.index == self.total:
            install_cache(self.obj, self.start, self.samples)
            cache_modifier(self.obj).show_viewport = True
            self.committed = True
            stop_live(from_timer=True)
            return None
        return .001

    def persist_partial(self):
        if self.manual or self.index <= self.persisted_index:
            return
        install_cache(self.obj, self.start, self.samples[:self.index + 1])
        mod = cache_modifier(self.obj)
        mod.node_group["partial_end"] = self.start + self.index / self.rate
        mod.show_viewport = True
        self.mod.show_viewport = False
        self.persisted_index = self.index


def needs_timeline_cache(obj):
    mod = cache_modifier(obj)
    return not mod or "partial_end" in mod.node_group


def begin_bake(context, obj, manual):
    global _live, _live_error
    stop_live()
    if manual:
        pause_playback(context.scene, restore=False)
    try:
        _live = GelBake(context, obj, manual)
    except Exception:
        clean_live_data()
        raise
    _live_error = ""
    bpy.app.timers.register(live_tick, first_interval=.001)
    redraw_preview_controls()


@persistent
def on_playback(scene, *_):
    # Playback-pre precedes installation of Blender's animation timer.
    if isinstance(_live, GelBake):
        return
    if _live and _live.sim.scene == scene and not isinstance(_live, TimelineGel):
        def keep_paused():
            if _live and _live.sim.scene == scene and not isinstance(_live, TimelineGel):
                pause_playback(scene, restore=True)
            return None
        bpy.app.timers.register(keep_paused)
    elif not _live or isinstance(_live, TimelineGel):
        obj = _live.obj if _live else bpy.context.object
        if not (obj and obj.type == 'MESH' and obj.volumetric_gel.enabled and
                obj.volumetric_gel.simulation_mode == 'TIMELINE'):
            obj = next((o for o in bpy.context.view_layer.objects if o.type == 'MESH' and
                        o.volumetric_gel.enabled and o.volumetric_gel.simulation_mode == 'TIMELINE'
                        and o.mode == 'OBJECT' and needs_timeline_cache(o)), None)
        if (obj and obj.type == 'MESH' and obj.is_editable and obj.mode == 'OBJECT' and
                obj.volumetric_gel.enabled and obj.volumetric_gel.simulation_mode == 'TIMELINE' and
                needs_timeline_cache(obj)):
            def begin():
                global _live_error
                if ((_live is None or isinstance(_live, TimelineGel)) and bpy.context.scene == scene
                        and obj.volumetric_gel.simulation_mode == 'TIMELINE'):
                    try:
                        begin_bake(bpy.context, obj, False)
                    except (ValueError, RuntimeError, MemoryError) as exc:
                        _live_error = str(exc)
                return None
            bpy.app.timers.register(begin)


def clean_live_data():
    # Also handles duplicated modifiers and transient data restored by undo/autosave.
    for obj in list(bpy.data.objects):
        if obj.type == 'MESH' and obj.is_editable:
            muted_uid = obj.get(MUTED_CACHE_TAG)
            if muted_uid is not None:
                del obj[MUTED_CACHE_TAG]
            for mod in list(obj.modifiers):
                if mod.persistent_uid == muted_uid:
                    mod.show_viewport = True
                if mod.type == 'NODES' and mod.node_group and mod.node_group.get(LIVE_TAG):
                    obj.modifiers.remove(mod)
    for group in list(bpy.data.node_groups):
        if group.is_editable and group.get(LIVE_TAG) and not group.users:
            bpy.data.node_groups.remove(group)
    for obj in list(bpy.data.objects):
        if obj.is_editable and obj.get(LIVE_TAG) and obj.type == 'MESH' and obj.users == len(obj.users_collection):
            mesh = obj.data
            bpy.data.objects.remove(obj, do_unlink=True)
            if not mesh.users:
                bpy.data.meshes.remove(mesh)


def stop_live(from_timer=False):
    global _live
    if not from_timer and bpy.app.timers.is_registered(live_tick):
        bpy.app.timers.unregister(live_tick)
    if _live is not None:
        previous = _live
        _live = None
        previous.remove_wake_timer()
        if isinstance(previous, GelBake) and previous.persisted_index:
            cached = cache_modifier(previous.obj)
            if cached:
                cached.show_viewport = True
        clean_live_data()
        if isinstance(previous, GelBake) and previous.manual:
            frame, sub = previous.return_frame
            previous.sim.scene.frame_set(frame, subframe=sub)
        redraw_preview_controls()


def live_tick():
    global _live_error
    try:
        return _live.tick() if _live else None
    except (ReferenceError, RuntimeError, ValueError, MemoryError, FloatingPointError, np.linalg.LinAlgError) as exc:
        _live_error = str(exc)
        print("Volumetric Soft Body preview:", _live_error)
        stop_live(from_timer=True)
        return None


def start_live(context, obj):
    global _live, _live_error
    if _live:
        raise ValueError("A soft body preview is already running")
    _live_error = ""
    try:
        if obj.volumetric_gel.simulation_mode == 'TIMELINE':
            _live = TimelineGel(context, obj)
        else:
            pause_playback(context.scene, restore=False)
            _live = LiveGel(context, obj)
        bpy.app.timers.register(live_tick, first_interval=_live.STEP)
        if obj.volumetric_gel.simulation_mode == 'LIVE' and not bpy.app.background and context.window:
            # The window manager can otherwise sleep through an application timer's
            # deadline before the next draw. Only live_tick advances the simulation.
            _live.wake_timer = context.window_manager.event_timer_add(_live.STEP, window=context.window)
            _live.wake_window = context.window
    except Exception:
        if _live is None:
            clean_live_data()
        else:
            stop_live()
        raise
    redraw_preview_controls()


@persistent
def before_file(*_):
    global _resume_uid
    _resume_uid = None
    if isinstance(_live, GelBake):
        _live.persist_partial()
    stop_live()


@persistent
def after_load(*_):
    global _live_error
    _live_error = ""
    clean_live_data()
    for obj in bpy.data.objects:
        if obj.type == 'MESH' and obj.is_editable:
            mod = obj.modifiers.get("Volumetric Gel")
            if mod and mod.type == 'NODES' and mod.node_group and mod.node_group.get(CACHE_TAG):
                mod.name = "Volumetric Soft Body"


_resume_uid = None


@persistent
def before_undo(*_):
    global _resume_uid
    _resume_uid = _live.obj.session_uid if _live else None
    stop_live()


@persistent
def after_undo(*_):
    global _resume_uid, _live_error
    uid, _resume_uid = _resume_uid, None
    clean_live_data()
    if uid is not None:
        obj = next((o for o in bpy.context.view_layer.objects if o.session_uid == uid), None)
        if obj and obj.mode == 'OBJECT' and obj.volumetric_gel.enabled:
            try:
                start_live(bpy.context, obj)
            except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                _live_error = str(exc)


class GEL_OT_live(bpy.types.Operator):
    bl_idname = "object.volumetric_gel_live"
    bl_label = "Live Soft Body Simulation"
    running: BoolProperty()

    def execute(self, context):
        if not self.running:
            stop_live()
        else:
            obj = context.object
            if not obj or obj.type != 'MESH' or not obj.is_editable or obj.mode != 'OBJECT' or not obj.volumetric_gel.enabled:
                return {'CANCELLED'}
            try:
                start_live(context, obj)
            except (RuntimeError, ValueError, MemoryError, FloatingPointError, np.linalg.LinAlgError) as exc:
                self.report({'ERROR'}, str(exc))
                return {'CANCELLED'}
        return {'FINISHED'}


class GEL_OT_preset(bpy.types.Operator):
    bl_idname = "object.volumetric_gel_preset"
    bl_label = "Soft Body Material Preset"
    bl_options = {'UNDO'}
    material: EnumProperty(items=[(key, label, f"G {values[1] / 1000:g} kPa, K {values[2] / 1000:g} kPa")
                                  for key, (label, values) in MATERIALS.items()])

    @classmethod
    def poll(cls, context):
        obj = context.object
        return bool(obj and obj.type == 'MESH' and obj.is_editable and obj.volumetric_gel.enabled)

    def execute(self, context):
        cfg = context.object.volumetric_gel
        for field, value in zip(MATERIAL_FIELDS, MATERIALS[self.material][1]):
            setattr(cfg, field, value)
        return {'FINISHED'}


class GEL_OT_grab(bpy.types.Operator):
    bl_idname = "view3d.volumetric_gel_grab"
    bl_label = "Grab Soft Body"
    bl_options = {'INTERNAL'}

    @classmethod
    def poll(cls, context):
        return bool(_live and not isinstance(_live, (TimelineGel, GelBake)) and context.area and context.area.type == 'VIEW_3D' and
                    context.region and context.region.type == 'WINDOW' and
                    context.active_object == _live.obj and _live.obj.volumetric_gel.use_grab and
                    _live.grip is None and context.mode == 'OBJECT')

    @staticmethod
    def ray(context, event):
        region, view = context.region, context.region_data
        xy = (event.mouse_x - region.x, event.mouse_y - region.y)
        return (view3d_utils.region_2d_to_origin_3d(region, view, xy),
                view3d_utils.region_2d_to_vector_3d(region, view, xy))

    def invoke(self, context, event):
        origin, direction = self.ray(context, event)
        ok, hit, _, _, obj, _ = context.scene.ray_cast(context.evaluated_depsgraph_get(), origin, direction)
        if not ok or obj != _live.obj or not _live.grab_at(hit):
            return {'PASS_THROUGH'}
        self.session = _live
        self.hit = hit.copy()
        self.normal = context.region_data.view_rotation @ Vector((0., 0., -1.))
        context.window.cursor_modal_set('HAND')
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        self.session.grip = None
        context.window.cursor_modal_restore()

    def modal(self, context, event):
        if (self.session != _live or self.session.grip is None or
                event.type in {'WINDOW_DEACTIVATE', 'ESC', 'RIGHTMOUSE'} or
                (event.type == 'LEFTMOUSE' and event.value == 'RELEASE')):
            self.cancel(context)
            return {'FINISHED'}
        if event.type == 'MOUSEMOVE' and context.region_data:
            origin, direction = self.ray(context, event)
            dot = direction.dot(self.normal)
            if abs(dot) > 1e-7:
                point = origin + direction * ((self.hit - origin).dot(self.normal) / dot)
                self.session.pointer = np.asarray(point) * self.session.sim.meters
        return {'RUNNING_MODAL'}


def live_header(self, context):
    if isinstance(_live, GelBake) and context.scene == _live.sim.scene:
        draw_bake_progress(self.layout)
    elif _live and context.scene == _live.sim.scene:
        self.layout.operator(GEL_OT_live.bl_idname, text="Stop Soft Body Preview", icon='PAUSE').running = False


def draw_bake_progress(layout):
    job = _live
    row = layout.row(align=True)
    frame = job.start + job.index // job.rate
    row.progress(factor=job.index / max(1, job.total), type='BAR',
                 text=f"Bake {100 * job.index / max(1, job.total):.0f}%  ·  {frame} / {job.sim.scene.frame_end}")
    row.operator("object.cancel_soft_body_bake", text="Cancel Bake", icon='CANCEL')


class GEL_OT_cancel_bake(bpy.types.Operator):
    bl_idname = "object.cancel_soft_body_bake"
    bl_label = "Cancel Bake"

    def execute(self, context):
        if not isinstance(_live, GelBake):
            return {'CANCELLED'}
        pause_playback(_live.sim.scene, restore=False)
        stop_live()
        return {'FINISHED'}


class GEL_OT_edit(bpy.types.Operator):
    bl_idname = "object.volumetric_gel_edit"
    bl_label = "Edit Volumetric Soft Body"
    bl_description = "Simulate a closed volume or a weighted region of a mesh using tetrahedral finite elements"
    bl_options = {'REGISTER', 'UNDO'}
    action: EnumProperty(items=[(k, v, "") for k, v in (
        ('ADD', "Add"), ('REMOVE', "Remove"), ('CLEAR', "Clear Bake"), ('BAKE', "Bake"))])

    @classmethod
    def poll(cls, context):
        obj = context.object
        return bool(obj and obj.type == 'MESH' and obj.is_editable and context.mode == 'OBJECT')

    def invoke(self, context, event):
        if self.action != 'BAKE':
            return self.execute(context)
        try:
            begin_bake(context, context.object, True)
        except (ValueError, RuntimeError, MemoryError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.job = _live
        self.timer = context.window_manager.event_timer_add(.1, window=context.window)
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if _live is self.job and event.type == 'ESC' and event.value == 'PRESS':
            stop_live()
        if _live is self.job:
            return {'PASS_THROUGH'}
        context.window_manager.event_timer_remove(self.timer)
        return {'FINISHED'} if self.job.committed else {'CANCELLED'}

    def execute(self, context):
        obj = context.object
        cfg = obj.volumetric_gel
        if self.action == 'ADD':
            if not cfg.enabled and len(obj.data.vertices) and not cfg.is_property_set("floor"):
                bottom = min((obj.matrix_world @ Vector(corner)).z for corner in obj.bound_box)
                cfg.floor = min(0., bottom)
            cfg.enabled = True
            return {'FINISHED'}
        if not cfg.enabled:
            return {'CANCELLED'}
        if _live and _live.obj == obj:
            stop_live()
        if self.action != 'BAKE':
            mod = cache_modifier(obj)
            if mod:
                group = mod.node_group
                cache = stored_object(group)
                obj.modifiers.remove(mod)
                discard_cache(group, cache)
            if self.action == 'REMOVE':
                obj.property_unset("volumetric_gel")
            return {'FINISHED'}
        scene = context.scene
        pause_playback(scene, restore=False)
        frame, subframe = scene.frame_current, scene.frame_subframe
        context.window_manager.progress_begin(0, max(1, scene.frame_end - scene.frame_start + cfg.settle_frames))
        try:
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                start, samples = solve(context, obj, cfg)
            install_cache(obj, start, samples)
        except (ValueError, RuntimeError, MemoryError, FloatingPointError, np.linalg.LinAlgError) as exc:
            self.report({'ERROR'}, str(exc) or "Insufficient memory for soft body bake")
            return {'CANCELLED'}
        finally:
            scene.frame_set(frame, subframe=subframe)
            context.window_manager.progress_end()
        return {'FINISHED'}


class GEL_PT_physics(bpy.types.Panel):
    bl_label = "Volumetric Soft Body"
    bl_idname = "PHYSICS_PT_volumetric_gel"
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "physics"

    @classmethod
    def poll(cls, context):
        obj = context.object
        return bool(obj and obj.type == 'MESH' and obj.volumetric_gel.enabled)

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False
        obj = context.object
        cfg = obj.volumetric_gel
        values = tuple(getattr(cfg, name) for name in MATERIAL_FIELDS)
        label = next((name for name, parameters in MATERIALS.values() if np.allclose(parameters, values)),
                     "Custom Material")
        if isinstance(_live, GelBake):
            if not _live.manual and _live.persisted_index and not context.screen.is_animation_playing:
                layout.label(text=f"Cached through frame {_live.start + _live.persisted_index / _live.rate:g}")
                row = layout.row()
                row.operator(GEL_OT_edit.bl_idname, text="Bake Soft Body").action = 'BAKE'
                row.operator(GEL_OT_edit.bl_idname, text="Clear Bake").action = 'CLEAR'
                return
            draw_bake_progress(layout)
            return
        layout.prop(cfg, "simulation_mode", expand=True)
        row = layout.row()
        row.label(text="Material Preset")
        row.operator_menu_enum(GEL_OT_preset.bl_idname, "material", text=label, icon='PRESET')
        live = _live is not None and _live.obj == obj
        row = layout.row()
        timeline = cfg.simulation_mode == 'TIMELINE'
        baked = cache_modifier(obj)
        row.enabled = live or (_live is None and not (timeline and baked))
        start_text = ("Baked Timeline" if baked else "Start Timeline Preview") if timeline else "Start Live Simulation"
        row.operator(GEL_OT_live.bl_idname, text="Stop Soft Body Preview" if live else start_text,
                     icon='PAUSE' if live else 'PLAY').running = not live
        if not timeline:
            layout.prop(cfg, "use_grab")
            if cfg.use_grab:
                layout.prop(cfg, "grab_radius")
                if live:
                    layout.label(text="Drag the soft body with the left mouse button")
        if _live_error and not _live:
            layout.label(text=_live_error, icon='ERROR')
        setup = layout.column()
        setup.enabled = not live
        setup.prop_search(cfg, "region_group", obj, "vertex_groups")
        if cfg.region_group:
            setup.prop(cfg, "region_proxy")
        setup.prop(cfg, "region_depth" if cfg.region_group else "resolution")
        setup.prop(cfg, "settle_frames")
        if timeline:
            setup.prop(cfg, "timeline_samples")
        for prop in MATERIAL_FIELDS:
            layout.prop(cfg, prop)
        layout.prop(cfg, "use_volume_retention")
        if cfg.use_volume_retention:
            layout.prop(cfg, "volume_retention")
        layout.prop(cfg, "ground_mode")
        if cfg.ground_mode != 'OFF':
            layout.prop(cfg, 'floor')
        setup = layout.column()
        setup.enabled = not live
        setup.prop(cfg, 'incline')
        setup.prop_search(cfg, "pin_group", obj, "vertex_groups")
        setup.prop(cfg, "pin_target")
        setup.prop(cfg, "collider")
        if cfg.collider:
            for prop in ('start', 'end', 'radius'):
                layout.prop(cfg, prop)
        row = layout.row(align=True)
        row.enabled = timeline or not live
        row.operator(GEL_OT_edit.bl_idname, text="Bake Soft Body", icon='PHYSICS').action = 'BAKE'
        if cache_modifier(obj):
            row.operator(GEL_OT_edit.bl_idname, text="Clear Bake", icon='X').action = 'CLEAR'



classes = (GelSettings, GEL_OT_cancel_bake, GEL_OT_edit, GEL_OT_live, GEL_OT_preset, GEL_OT_grab, GEL_PT_physics)
handlers = ((bpy.app.handlers.animation_playback_pre, on_playback),
            (bpy.app.handlers.load_pre, before_file), (bpy.app.handlers.save_pre, before_file),
            (bpy.app.handlers.load_post, after_load), (bpy.app.handlers.undo_pre, before_undo),
            (bpy.app.handlers.redo_pre, before_undo), (bpy.app.handlers.undo_post, after_undo),
            (bpy.app.handlers.redo_post, after_undo))


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Object.volumetric_gel = PointerProperty(type=GelSettings)
    for callbacks, fn in handlers:
        callbacks.append(fn)
    bpy.types.VIEW3D_HT_header.prepend(live_header)
    kc = bpy.context.window_manager.keyconfigs.addon
    if kc:
        km = kc.keymaps.new(name="3D View", space_type='VIEW_3D')
        item = km.keymap_items.new(GEL_OT_grab.bl_idname, 'LEFTMOUSE', 'PRESS', head=True)
        _keymaps.append((km, item))


def unregister():
    global _live
    if hasattr(bpy.data, "objects"):
        stop_live()
    else:
        if bpy.app.timers.is_registered(live_tick):
            bpy.app.timers.unregister(live_tick)
        if _live is not None:
            _live.remove_wake_timer()
        _live = None
    for km, item in _keymaps:
        km.keymap_items.remove(item)
    _keymaps.clear()
    bpy.types.VIEW3D_HT_header.remove(live_header)
    for callbacks, fn in handlers:
        callbacks.remove(fn)
    del bpy.types.Object.volumetric_gel
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
