# SPDX-License-Identifier: GPL-2.0-or-later
"""Real-time secondary motion preview for XBone joint chains."""

import math
import traceback

import bpy
import numpy as np
from bpy.app.handlers import persistent
from bpy.app.translations import pgettext_data as data_, pgettext_iface as iface_, pgettext_rpt as rpt_
from bpy.props import BoolProperty, CollectionProperty, EnumProperty, FloatProperty, IntProperty, PointerProperty, StringProperty
from mathutils import Matrix, Quaternion, Vector

from _xblender_live import PreviewClock, publish_sample, redraw_preview_controls


STEP = 1.0 / 60.0
EPS = 1e-7
TARGET_TAG = "_xbone_preview_rotation_target_v1"
_session = None
_undo_preview = None


# Values are applied to the link terminating at a joint. The root is the anchor.
PARAMETERS = (
    ('stiffness', "Pose Stiffness", ""),
    ('bend_stiffness', "Bend Stiffness", ""),
    ('damping', "Damping", ""),
    ('swing', "Swing Limit", ""),
    ('radius', "Bone Radius", ""),
)
PROFILE_TAG = "_xbone_depth_curves"


class XBD_JointOverride(bpy.types.PropertyGroup):
    use_stiffness: BoolProperty()
    use_bend_stiffness: BoolProperty()
    use_damping: BoolProperty()
    use_swing: BoolProperty()
    use_radius: BoolProperty()
    stiffness: FloatProperty(name="Pose Stiffness", min=0, soft_max=240)
    bend_stiffness: FloatProperty(name="Bend Stiffness", subtype='FACTOR', min=0, max=1)
    damping: FloatProperty(name="Damping", min=0, soft_max=60)
    swing: FloatProperty(name="Swing Limit", subtype='ANGLE', min=0, max=math.pi)
    radius: FloatProperty(name="Bone Radius", subtype='DISTANCE', min=0)


class XBD_TerminalJoint(bpy.types.PropertyGroup):
    bone: StringProperty(name="Terminal Joint",
                         description="Include this joint and leave its outgoing links unsimulated by this chain")


class XBD_Chain(bpy.types.PropertyGroup):
    terminal_joints: CollectionProperty(type=XBD_TerminalJoint, name="Terminal Joints")
    depth_curves: PointerProperty(type=bpy.types.NodeTree, options={'HIDDEN'})
    curve_parameter: EnumProperty(name="Parameter", items=PARAMETERS, options=set())
    tuning_joint: StringProperty(name="Joint", options=set(),
                                 description="Leave empty to follow the active joint in the viewport")
    all_descendants: BoolProperty(name="Include All Descendants", default=False,
                                  description="Simulate every branch below the root bone")
    root: StringProperty(name="Root Bone")
    tip: StringProperty(name="Tip Bone")
    use_custom_gravity: BoolProperty(name="Override Gravity", default=False)
    gravity: FloatProperty(name="Gravity Strength", default=9.81, min=0, max=100)
    stiffness: FloatProperty(name="Pose Stiffness", default=24, min=0, max=240)
    bend_stiffness: FloatProperty(name="Bend Stiffness", subtype='FACTOR', default=0.5, min=0, max=1,
                                  description="Resistance to changes in the angle between adjacent segments")
    damping: FloatProperty(name="Damping", default=5, min=0, max=60)
    root_angle: FloatProperty(name="Root Swing Limit", subtype='ANGLE', default=math.radians(65), min=0, max=math.pi)
    tip_angle: FloatProperty(name="Tip Swing Limit", subtype='ANGLE', default=math.radians(85), min=0, max=math.pi)
    tip_stiffness: FloatProperty(name="Tip Stiffness Factor", default=0.4, min=0, max=2)
    radius: FloatProperty(name="Bone Radius", subtype='DISTANCE', default=0.025, min=0)


class XBD_Collider(bpy.types.PropertyGroup):
    bone: StringProperty(name="Attachment Bone")
    end: StringProperty(name="End Bone")
    shape: EnumProperty(name="Shape", items=(('SPHERE', "Sphere", ""), ('CAPSULE', "Capsule", "")))
    radius: FloatProperty(name="Radius", subtype='DISTANCE', default=0.15, min=0.0001)


class XBD_Settings(bpy.types.PropertyGroup):
    enabled: BoolProperty(default=False)
    chains: CollectionProperty(type=XBD_Chain)
    colliders: CollectionProperty(type=XBD_Collider)
    chain_index: IntProperty(min=0, options=set())
    collider_index: IntProperty(min=0, options=set())
    gravity: FloatProperty(name="Gravity Strength", default=9.81, min=0, max=100)


def is_xbone(obj):
    return bool(obj and obj.type == 'ARMATURE' and obj.data.is_xbone)


def chain_names(rig, chain):
    bone = rig.pose.bones.get(chain.tip)
    names = []
    while bone:
        names.append(bone.name)
        if bone.name == chain.root:
            if len(names) > 1:
                return names[::-1]
            break
        bone = bone.parent
    raise ValueError("The tip must be a descendant of the root bone")


def chain_state(rig, cfg):
    if not cfg.all_descendants:
        return ChainState(chain_names(rig, cfg))
    root = rig.pose.bones.get(cfg.root)
    if not root:
        raise ValueError("Choose a root bone for the simulated subtree")
    children = {}
    for bone in rig.pose.bones:
        if bone.parent:
            children.setdefault(bone.parent.name, []).append(bone.name)
    names, parents = [], []
    # A nested chain owns the outgoing links at its root. Its attachment
    # remains a terminal particle in the parent chain.
    roots = {chain.root for chain in rig.xbone_dynamics.chains}
    for entry in cfg.terminal_joints:
        if entry.bone:
            bone = rig.pose.bones.get(entry.bone)
            if bone is None or root not in bone.parent_recursive:
                raise ValueError(f"Terminal joint must be a descendant of {root.name}: {entry.bone}")
            roots.add(entry.bone)
    stack = [(root.name, -1)]
    while stack:
        name, parent = stack.pop()
        index = len(names)
        names.append(name)
        parents.append(parent)
        if parent == -1 or name not in roots:
            stack.extend((child, index) for child in reversed(children.get(name, ())))
    if len(names) < 2:
        raise ValueError("The root needs at least one child joint")
    return ChainState(names, parents)


def inherited_values(cfg, depths):
    """Evaluate the chain taper and independent curve multipliers once per depth."""
    mappings = []
    if cfg.depth_curves:
        for i, (key, _, _) in enumerate(PARAMETERS):
            node = cfg.depth_curves.nodes.get(key)
            if node and node.bl_idname == 'ShaderNodeFloatCurve' and not node.mute:
                mappings.append((i, node.mapping))
    root, tip = cfg.root_angle, cfg.tip_angle
    stiffness, taper = cfg.stiffness, cfg.tip_stiffness
    bend, damping, radius = cfg.bend_stiffness, cfg.damping, cfg.radius
    values = {}
    for x in set(depths):
        v = [stiffness * (1 + x * (taper - 1)), bend, damping, root + x * (tip - root), radius]
        for i, mapping in mappings:
            factor = mapping.evaluate(mapping.curves[0], x)
            v[i] *= max(0., min(2., factor))
        v[1] = min(1., v[1])
        v[3] = min(math.pi, v[3])
        values[x] = tuple(v)
    return values


def tuned_values(inherited, bone):
    if bone and bone.is_property_set("xbone_dynamics_override"):
        tuning = bone.xbone_dynamics_override
        return tuple(getattr(tuning, key) if getattr(tuning, "use_" + key) else value
                     for (key, _, _), value in zip(PARAMETERS, inherited))
    return inherited


def closest_pair(a, b, c, d):
    """Closest points on two finite segments; c == d represents a sphere."""
    u, v, w = b - a, d - c, a - c
    uu, vv, uv = u.length_squared, v.length_squared, u.dot(v)
    if uu < EPS * EPS:
        return 0, a, c + v * max(0, min(1, w.dot(v) / vv)) if vv > EPS * EPS else c
    denom = uu * vv - uv * uv
    s = max(0, min(1, (uv * w.dot(v) - vv * w.dot(u)) / denom)) if denom > EPS * uu * vv else 0
    t = max(0, min(1, (uv * s + w.dot(v)) / vv)) if vv > EPS * EPS else 0
    s = max(0, min(1, (uv * t - w.dot(u)) / uu))
    return s, a + u * s, c + v * t


def direction_limited(direction, axis, limit):
    angle = axis.angle(direction, 0.0)
    if angle <= limit:
        return direction
    rotation = axis.rotation_difference(direction)
    return Quaternion(rotation.axis, limit) @ axis


def project_chain_lengths(points, lengths, axes):
    """Solve the linearized distance constraints together, with a pinned first joint.

    Neighboring constraints share just one particle, so the mass-weighted gradient
    matrix is tridiagonal. A forward elimination and backward substitution transmit
    tension along even a densely subdivided chain in linear time.
    """
    directions, diagonal, impulse = [], [], []
    for i, length in enumerate(lengths):
        edge = points[i + 1] - points[i]
        distance = edge.length
        direction = edge / distance if distance > EPS else axes[i]
        rhs = length - distance
        diag = 1.0 if i == 0 else 2.0
        if i:
            coupling = -directions[-1].dot(direction)
            factor = coupling / diagonal[-1]
            diag -= factor * coupling
            rhs -= factor * impulse[-1]
        directions.append(direction)
        diagonal.append(diag)
        impulse.append(rhs)
    following = 0.
    for i in reversed(range(len(lengths))):
        rhs = impulse[i]
        if i + 1 < len(lengths):
            rhs += directions[i].dot(directions[i + 1]) * following
        following = rhs / diagonal[i]
        offset = directions[i] * following
        points[i + 1] += offset
        if i:
            points[i] -= offset


def project_bend(points, grandparent, parent, child, rest_angle, rest_normal, relaxation):
    """Project the three-point angle toward the authored bend, keeping joint zero pinned."""
    left = points[parent] - points[grandparent]
    right = points[child] - points[parent]
    a, b = left.length, right.length
    if min(a, b) <= EPS:
        return
    left /= a
    right /= b
    normal = left.cross(right)
    sine = normal.length
    angle = math.atan2(sine, left.dot(right))
    error = angle - rest_angle
    if abs(error) < 1e-5:
        return
    if sine <= EPS:
        normal = rest_normal - left * rest_normal.dot(left)
        if normal.length <= EPS:
            normal = left.orthogonal()
    normal.normalize()
    g0 = normal.cross(left) / a
    g2 = normal.cross(right) / b
    g1 = -g0 - g2
    norm = g1.length_squared + g2.length_squared
    if grandparent:
        norm += g0.length_squared
    step = -relaxation * error / norm
    if grandparent:
        points[grandparent] += step * g0
    points[parent] += step * g1
    points[child] += step * g2


def segment_contact(direction, parent, length, axis, limit, colliders, bone_radius):
    for _ in range(6):
        corrected = False
        for c, d, radius in colliders:
            t, point, center = closest_pair(parent, parent + direction * length, c, d)
            normal = point - center
            depth = radius + bone_radius - normal.length
            if depth <= EPS or t < EPS:
                continue
            tangent = normal - direction * normal.dot(direction)
            if tangent.length < EPS:
                tangent = direction.orthogonal()
            direction = (direction + tangent.normalized() * depth / (t * length)).normalized()
            direction = direction_limited(direction, axis, limit)
            corrected = True
        if not corrected:
            break
    return direction


def joint_rotation(source, target):
    """One pose rotation must account for every outgoing link of a joint."""
    if len(source) == 1:
        a, b = source[0], target[0]
        return a.rotation_difference(b) if min(a.length, b.length) > EPS else Quaternion()
    a, b = np.asarray(source), np.asarray(target)
    u, singular, vt = np.linalg.svd(a.T @ b)
    if singular[0] <= EPS ** 2:
        return Quaternion()
    if singular[1] <= singular[0] * 1e-7:
        return Vector(u[:, 0]).rotation_difference(Vector(vt[0]))
    u[:, -1] *= np.linalg.det(u @ vt)
    return Matrix((u @ vt).T).to_quaternion()


class ChainState:
    def __init__(self, names, parents=None):
        self.names = names
        self.positions = []
        self.previous = []
        self.anchor = None
        self.outputs = []
        self.topology(parents if parents is not None else list(range(-1, len(names) - 1)))

    def topology(self, parents):
        self.parents = parents
        self.children = [[] for _ in parents]
        depth = [0] * len(parents)
        height = [0] * len(parents)
        for j, p in enumerate(parents[1:], 1):
            self.children[p].append(j)
            depth[j] = depth[p] + 1
        for j in reversed(range(1, len(parents))):
            p = parents[j]
            height[p] = max(height[p], height[j] + 1)
        self.fractions = [depth[p] / max(1, depth[p] + height[j]) for j, p in enumerate(parents[1:], 1)]
        self.drivers = [i for i, kids in enumerate(self.children) if kids]
        # Use the existing tridiagonal solve along each uninterrupted run.
        # The shared junction is also corrected by the bidirectional edge projections.
        self.runs = []
        for p in self.drivers:
            if p and len(self.children[p]) == 1:
                continue
            for j in self.children[p]:
                run = [p, j]
                while len(self.children[j]) == 1:
                    j = self.children[j][0]
                    run.append(j)
                self.runs.append(run)

    def reset(self, pose):
        if not self.names and len(self.parents) != len(pose):
            self.topology(list(range(-1, len(pose) - 1)))
        self.positions = [p.copy() for p in pose]
        self.previous = [p.copy() for p in pose]
        self.anchor = pose[0].copy()

    def segment_values(self, cfg, rig=None):
        values = inherited_values(cfg, self.fractions)
        return [None] + [tuned_values(values[x], rig.pose.bones[self.names[j]] if rig else None)
                         for j, x in enumerate(self.fractions, 1)]

    def advance(self, pose, cfg, gravity, colliders, space=None, values=None):
        old = self.positions
        count = len(pose)
        rest = [Vector()] + [pose[j] - pose[p] for j, p in enumerate(self.parents[1:], 1)]
        lengths = [v.length for v in rest]
        axes = [v.normalized() for v in rest]
        normals = [axes[p].cross(axes[j]) for j, p in enumerate(self.parents)]
        angles = [math.atan2(normals[j].length, axes[p].dot(axes[j])) for j, p in enumerate(self.parents)]
        limits = [0.]
        if values is None:
            values = self.segment_values(cfg)
        relaxation = [0.]
        passes = 8
        predicted = [pose[0].copy()]
        for j in range(1, count):
            p = self.parents[j]
            stiffness, bend, damping, limit, _ = values[j]
            velocity = (old[j] - self.previous[j]) * math.exp(-damping * STEP)
            parent = pose[0] if p == 0 else old[p]
            acceleration = gravity + stiffness * (parent + rest[j] - old[j])
            predicted.append(old[j] + velocity + acceleration * STEP**2)
            limits.append(limit)
            relaxation.append(1 - (1 - bend) ** (1 / passes))

        for sweep in range(passes):
            if sweep % 4 == 0:
                for run in self.runs:
                    # Vector items are shared with predicted; the solver updates them in place.
                    project_chain_lengths([predicted[j] for j in run], [lengths[j] for j in run[1:]],
                                          [axes[j] for j in run[1:]])
            indices = range(1, count) if sweep % 2 == 0 else reversed(range(1, count))
            for j in indices:
                p = self.parents[j]
                edge = predicted[j] - predicted[p]
                axis = edge.normalized() if edge.length > EPS else axes[j]
                if lengths[j] > EPS:
                    axis = direction_limited(axis, axes[j], limits[j])
                correction = edge - axis * lengths[j]
                if p:
                    correction *= .5
                    predicted[p] += correction
                predicted[j] -= correction
                if p and relaxation[j] and min(lengths[p], lengths[j]) > EPS:
                    project_bend(predicted, self.parents[p], p, j, angles[j], normals[j], relaxation[j])

        for p in self.drivers:
            parent = predicted[p]
            kids = self.children[p]
            desired = []
            for j in kids:
                edge = predicted[j] - parent
                direction = edge.normalized() if edge.length > EPS else axes[j]
                if lengths[j] > EPS:
                    direction = direction_limited(direction, axes[j], limits[j])
                    direction = segment_contact(direction, parent, lengths[j], axes[j], limits[j], colliders, values[j][4])
                desired.append(direction * lengths[j])

            if len(kids) == 1 and space is None:
                predicted[kids[0]] = parent + desired[0]
                continue
            # A branch rotates as a single frame, so its opening angle and every
            # child pivot agree with what the evaluated skeleton can actually draw.
            local = [space[1] @ rest[j] if space else rest[j] for j in kids]
            targets = [space[1] @ v if space else v for v in desired]
            turn = joint_rotation(local, targets)
            if len(kids) > 1:
                for _ in range(4):
                    # Correct the shared rotation, not an individual child position.
                    adjusted = False
                    for j, v in zip(kids, local):
                        if lengths[j] <= EPS:
                            continue
                        world_edge = space[0] @ (turn @ v) if space else turn @ v
                        direction = direction_limited(world_edge.normalized(), axes[j], limits[j])
                        direction = segment_contact(direction, parent, world_edge.length, axes[j], limits[j],
                                                    colliders, values[j][4])
                        if (direction - world_edge.normalized()).length > 1e-5:
                            dest = space[1] @ direction if space else direction
                            turn = (turn @ v).rotation_difference(dest) @ turn
                            adjusted = True
                    if not adjusted:
                        break
                # Conflicting contacts can leave an earlier sibling outside
                # its swing cone. Keep the largest admissible shared rotation.
                def within_limits(rotation):
                    for j, v in zip(kids, local):
                        if lengths[j] > EPS:
                            edge = space[0] @ (rotation @ v) if space else rotation @ v
                            if axes[j].angle(edge, 0.) > limits[j] + 1e-5:
                                return False
                    return True

                if not within_limits(turn):
                    lo, hi = 0., 1.
                    identity = Quaternion()
                    for _ in range(12):
                        mid = .5 * (lo + hi)
                        if within_limits(identity.slerp(turn, mid)):
                            lo = mid
                        else:
                            hi = mid
                    turn = identity.slerp(turn, lo)
            for j, v in zip(kids, local):
                predicted[j] = parent + (space[0] @ (turn @ v) if space else turn @ v)
        self.previous, self.positions = old, predicted


def preview_driver(owner, path, index, state, source_path):
    # Plain property drivers also evaluate in files opened with auto-execution disabled.
    fc = owner.driver_add(path, index)
    fc.driver.type = 'AVERAGE'
    var = fc.driver.variables.new()
    var.type = 'SINGLE_PROP'
    var.targets[0].id = state
    var.targets[0].data_path = source_path
    return fc


class Preview:
    def __init__(self, rig, scene, layer):
        self.rig = rig
        self.state = None
        self.influence_drivers = []
        self.had_animation_data = rig.animation_data is not None
        self.layer = layer
        self.scene = scene
        self.clock = PreviewClock(STEP, 4)
        self.frame = self.scene.frame_current
        cfg = rig.xbone_dynamics
        if not cfg.chains:
            raise ValueError("Add a bone chain before starting the simulation")
        self.chains = [chain_state(rig, chain) for chain in cfg.chains]
        moving = {}
        for index, chain in enumerate(self.chains):
            for i in chain.drivers:
                name = chain.names[i]
                if name in moving:
                    raise ValueError(f"Two chains would drive the same bone: {name}")
                moving[name] = index
        # Group independent chains in one evaluation pass, regardless of list order.
        depths = [0] * len(self.chains)
        ancestors = [rig.pose.bones[c.names[0]].parent_recursive for c in self.chains]
        for i in sorted(range(len(depths)), key=lambda i: len(ancestors[i])):
            depths[i] = max((depths[moving[b.name]] + 1 for b in ancestors[i] if b.name in moving),
                            default=0)
        self.depths = depths
        self.order = sorted(range(len(depths)), key=depths.__getitem__)
        for col in cfg.colliders:
            for name in ([col.bone, col.end] if col.shape == 'CAPSULE' else [col.bone]):
                bone = rig.pose.bones.get(name)
                if not bone or any(b.name in moving for b in bone.parent_recursive):
                    raise ValueError("Choose a collider bone outside the simulated chain")

    def install(self):
        # Updating normal transform/constraint RNA sends editor notifications which
        # invalidate gizmo picking between hover and press. Drive both passes from
        # one private input ID, tagging only its evaluation when publishing a sample.
        self.state = bpy.data.objects.new("XBone Preview State", None)
        self.state[TARGET_TAG] = True
        for chain, depth in zip(self.chains, self.depths):
            enabled = f"enabled_{depth}"
            self.state[enabled] = 0.0
            for i in chain.drivers:
                name = chain.names[i]
                # Unlinked targets are evaluated through the constraint relation.
                target = bpy.data.objects.new("XBone Preview Rotation", None)
                target[TARGET_TAG] = True
                target.rotation_mode = 'QUATERNION'
                con = self.rig.pose.bones[name].constraints.new('COPY_ROTATION')
                slot = f"rotation_{len(self.influence_drivers)}"
                chain.outputs.append((name, con, target, slot))
                con.name = data_("XBone Dynamics Preview")
                con.target = target
                con.owner_space = 'POSE'
                self.state[slot] = [1.0, 0.0, 0.0, 0.0]
                self.influence_drivers.append(preview_driver(con, "influence", -1, self.state, f'["{enabled}"]'))
                for axis in range(4):
                    preview_driver(target, "rotation_quaternion", axis, self.state, f'["{slot}"][{axis}]')

    def tick(self, steps):
        rig = self.rig
        if rig.mode == 'EDIT' or self.layer.objects.get(rig.name) != rig:
            raise ValueError("The armature is no longer available for preview")
        if steps > 1 and self.depths[self.order[-1]]:
            for _ in range(steps):
                self.tick(1)
            return
        for depth in set(self.depths):
            self.state[f"enabled_{depth}"] = 0.0
        publish_sample(self.state, self.layer, redraw=False)
        evaluated = rig.evaluated_get(self.layer.depsgraph)
        world = evaluated.matrix_world.copy()
        inverse = world.to_3x3().inverted_safe()
        bones = evaluated.pose.bones
        cfg = rig.xbone_dynamics
        colliders = [(world @ bones[c.bone].head,
                      world @ bones[c.end if c.shape == 'CAPSULE' else c.bone].head,
                      c.radius) for c in cfg.colliders]
        jumped = abs(self.scene.frame_current - self.frame) > 1
        self.frame = self.scene.frame_current
        depth = 0
        for index in self.order:
            if self.depths[index] != depth:
                self.state[f"enabled_{depth}"] = 1.0
                publish_sample(self.state, self.layer, redraw=False)
                bones = rig.evaluated_get(self.layer.depsgraph).pose.bones
                depth = self.depths[index]
            chain, settings = self.chains[index], cfg.chains[index]
            pose = [world @ bones[n].head for n in chain.names]
            reach = sum((pose[j] - pose[p]).length for j, p in enumerate(chain.parents[1:], 1))
            if not chain.positions or jumped or (pose[0] - chain.anchor).length > max(2 * reach, EPS):
                chain.reset(pose)
            gravity = Vector((0, 0, -(settings.gravity if settings.use_custom_gravity else cfg.gravity)))
            values = chain.segment_values(settings, rig) if steps else None
            for _ in range(steps):
                chain.advance(pose, settings, gravity, colliders, (world.to_3x3(), inverse), values)
            chain.anchor = pose[0].copy()
            for i, (name, _, _, slot) in zip(chain.drivers, chain.outputs):
                kids = chain.children[i]
                src = [inverse @ (pose[j] - pose[i]) for j in kids]
                dst = [inverse @ (chain.positions[j] - chain.positions[i]) for j in kids]
                self.state[slot] = list(joint_rotation(src, dst) @ bones[name].matrix.to_quaternion())
        self.state[f"enabled_{depth}"] = 1.0
        publish_sample(self.state, self.layer)

    def close(self):
        for fc in self.influence_drivers:
            try:
                self.rig.animation_data.drivers.remove(fc)
            except (ReferenceError, RuntimeError, AttributeError):
                pass
        for chain in self.chains:
            for name, con, target, _ in chain.outputs:
                try:
                    self.rig.pose.bones[name].constraints.remove(con)
                except (ReferenceError, KeyError, RuntimeError):
                    pass
                try:
                    bpy.data.objects.remove(target, do_unlink=True)
                except ReferenceError:
                    pass
        try:
            if self.state:
                bpy.data.objects.remove(self.state, do_unlink=True)
        except ReferenceError:
            pass
        try:
            anim = self.rig.animation_data
            if not self.had_animation_data and anim and not (anim.drivers or anim.action or anim.nla_tracks):
                self.rig.animation_data_clear()
            self.layer.update()
        except ReferenceError:
            pass  # The view layer may have been removed while previewing.


def advance_timer():
    if _session is None:
        return None
    try:
        elapsed, steps, delay = _session.clock.poll()
        if elapsed > .5:
            for chain in _session.chains:
                chain.positions.clear()
        if steps:
            _session.tick(steps)
        return delay
    except Exception:
        traceback.print_exc()
        stop_preview(from_timer=True)
        return None


def stop_preview(*, from_timer=False):
    global _session
    preview, _session = _session, None
    if preview:
        if not from_timer and bpy.app.timers.is_registered(advance_timer):
            bpy.app.timers.unregister(advance_timer)
        try:
            preview.close()
        finally:
            redraw_preview_controls()


def start_preview(preview):
    global _session
    _session = preview
    try:
        preview.install()
        preview.tick(0)
        bpy.app.timers.register(advance_timer, first_interval=STEP)
    except Exception:
        stop_preview()
        raise
    redraw_preview_controls()


@persistent
def before_change(*_):
    global _undo_preview
    _undo_preview = None
    stop_preview()


@persistent
def before_undo(*_):
    global _undo_preview
    _undo_preview = None
    if _session:
        # Undo may replace every RNA object. Keep only IDs and solver-owned vectors.
        particles = {(tuple(c.names), tuple(c.parents)): (c.positions, c.previous, c.anchor) for c in _session.chains}
        _undo_preview = (_session.rig.session_uid, _session.scene.session_uid, _session.layer.name,
                         _session.frame, particles, _session.had_animation_data)
        stop_preview()


def clean_restored_targets():
    # Undo snapshots taken while interacting with the rig can retain preview IDs.
    targets = {obj for obj in bpy.data.objects if obj.get(TARGET_TAG)}
    if targets:
        for obj in bpy.data.objects:
            if is_xbone(obj):
                if obj.animation_data:
                    for fc in list(obj.animation_data.drivers):
                        if any(t.id in targets for v in fc.driver.variables for t in v.targets):
                            obj.animation_data.drivers.remove(fc)
                for bone in obj.pose.bones:
                    for con in list(bone.constraints):
                        if con.type == 'COPY_ROTATION' and con.target in targets:
                            bone.constraints.remove(con)
        for obj in targets:
            bpy.data.objects.remove(obj, do_unlink=True)


@persistent
def after_undo(*_):
    global _undo_preview
    saved, _undo_preview = _undo_preview, None
    clean_restored_targets()
    if not saved:
        return
    rig_uid, scene_uid, layer_name, frame, particles, had_anim = saved
    scene = next((s for s in bpy.data.scenes if s.session_uid == scene_uid), None)
    layer = scene.view_layers.get(layer_name) if scene else None
    rig = next((o for o in layer.objects if o.session_uid == rig_uid), None) if layer else None
    if not is_xbone(rig) or rig.mode == 'EDIT' or not rig.xbone_dynamics.enabled:
        return
    try:
        preview = Preview(rig, scene, layer)
        if scene.frame_current == frame:
            for chain in preview.chains:
                state = particles.get((tuple(chain.names), tuple(chain.parents)))
                if state:
                    chain.positions, chain.previous, chain.anchor = state
        anim = rig.animation_data
        if not had_anim and anim and not (anim.action or anim.drivers or anim.nla_tracks):
            preview.had_animation_data = False
        start_preview(preview)
    except ValueError:
        # Undo may remove the chain, a joint, or a collider required by the preview.
        return


class XBD_OT_edit(bpy.types.Operator):
    bl_idname = "xbone.dynamics_edit"
    bl_label = "Edit XBone Dynamics"
    bl_options = {'UNDO', 'INTERNAL'}
    action: EnumProperty(items=[
        ('ENABLE', "Add XBone Dynamics", ""), ('DISABLE', "Remove XBone Dynamics", ""),
        ('CHAIN', "Add Bone Chain", ""), ('REMOVE_CHAIN', "Remove Bone Chain", ""),
        ('TERMINAL', "Add Terminal Joint", ""), ('REMOVE_TERMINAL', "Remove Terminal Joint", ""),
        ('COLLIDER', "Add Collider", ""), ('REMOVE_COLLIDER', "Remove Collider", ""),
    ])
    index: IntProperty()

    @classmethod
    def description(cls, context, properties):
        items = bpy.ops.xbone.dynamics_edit.get_rna_type().properties["action"].enum_items
        return bpy.app.translations.pgettext_tip(items[properties.action].name)

    @classmethod
    def poll(cls, context):
        return bool(is_xbone(context.object) and context.object.is_editable and _session is None)

    def execute(self, context):
        rig = context.object
        cfg = rig.xbone_dynamics
        if self.action in {'ENABLE', 'DISABLE'}:
            cfg.enabled = self.action == 'ENABLE'
        if self.action == 'CHAIN' or (self.action == 'ENABLE' and not cfg.chains):
            c = cfg.chains.add()
            cfg.chain_index = len(cfg.chains) - 1
            c.all_descendants = True
            bone = context.active_pose_bone or rig.data.bones.active
            if bone:
                c.root = bone.name
                while len(bone.children) == 1:
                    bone = bone.children[0]
                c.tip = bone.name
        elif self.action in {'TERMINAL', 'REMOVE_TERMINAL'}:
            chain = current_chain(context)
            if not chain or not chain.all_descendants:
                return {'CANCELLED'}
            entries = chain.terminal_joints
            if self.action == 'REMOVE_TERMINAL':
                if not 0 <= self.index < len(entries):
                    return {'CANCELLED'}
                entries.remove(self.index)
            else:
                bone = rig.data.bones.active
                root = rig.data.bones.get(chain.root)
                used = {entry.bone for entry in entries}
                entry = entries.add()
                if root and bone and root in bone.parent_recursive and bone.name not in used:
                    entry.bone = bone.name
        elif self.action == 'COLLIDER':
            cfg.colliders.add()
            cfg.collider_index = len(cfg.colliders) - 1
        elif self.action == 'REMOVE_CHAIN':
            if not 0 <= self.index < len(cfg.chains):
                return {'CANCELLED'}
            curves = cfg.chains[self.index].depth_curves
            cfg.chains.remove(self.index)
            if curves and curves.is_editable and not curves.users and curves.get(PROFILE_TAG):
                bpy.data.node_groups.remove(curves)
            cfg.chain_index = max(0, min(self.index, len(cfg.chains) - 1))
        elif self.action == 'REMOVE_COLLIDER':
            if not 0 <= self.index < len(cfg.colliders):
                return {'CANCELLED'}
            cfg.colliders.remove(self.index)
            cfg.collider_index = max(0, min(self.index, len(cfg.colliders) - 1))
        return {'FINISHED'}


CHAIN_PRESETS = {
    'CHEST': dict(stiffness=92, bend_stiffness=.09, damping=8.5, tip_stiffness=.70,
                  root_angle=math.radians(22), tip_angle=math.radians(32), radius=.012, gravity=0),
    'SKIRT': dict(stiffness=34, bend_stiffness=.53, damping=9, tip_stiffness=.35,
                  root_angle=math.radians(95), tip_angle=math.radians(110), radius=.008, gravity=8),
    'TAIL': dict(stiffness=65, bend_stiffness=.82, damping=10, tip_stiffness=.65,
                 root_angle=math.radians(23), tip_angle=math.radians(38), radius=.015, gravity=0),
}


class XBD_OT_chain_preset(bpy.types.Operator):
    bl_idname = "xbone.dynamics_chain_preset"
    bl_label = "Apply Chain Preset"
    bl_options = {'REGISTER', 'UNDO'}

    preset: EnumProperty(items=(
        ('CHEST', "Segmented Chest Rebound", ""),
        ('SKIRT', "Front Skirt Drape", ""),
        ('TAIL', "Tail Follow", ""),
    ))

    @classmethod
    def poll(cls, context):
        rig = context.object
        if not is_xbone(rig) or not rig.is_editable:
            return False
        cfg = rig.xbone_dynamics
        return cfg.enabled and 0 <= cfg.chain_index < len(cfg.chains)

    def execute(self, context):
        cfg = context.object.xbone_dynamics
        chain = cfg.chains[cfg.chain_index]
        chain.use_custom_gravity = True
        for name, value in CHAIN_PRESETS[self.preset].items():
            setattr(chain, name, value)
        return {'FINISHED'}


def mirrored_joints(rig, state, terminal_joints=()):
    from xbone_rigging.guide_symmetry import counterpart

    bones = rig.data.bones
    pairs = {}
    names = dict.fromkeys(state.names)
    # Keep explicit stops below another boundary when mirroring the settings.
    for entry in terminal_joints:
        if entry.bone and entry.bone not in names:
            bone = bones[entry.bone]
            path = []
            while bone.name not in names:
                path.append(bone.name)
                bone = bone.parent
            names.update(dict.fromkeys(reversed(path)))
    for name in names:
        src = bones[name]
        parent = bones[pairs[src.parent.name]] if src.parent and src.parent.name in pairs else None
        flipped = counterpart(name, 'L') or counterpart(name, 'R') or bpy.utils.flip_name(name)
        dst = bones.get(flipped) if flipped != name else None
        if dst is None:
            # Guide extrusion can give the two sides unrelated numbered joint names.
            reflected = src.head_local.copy()
            reflected.x *= -1
            candidates = parent.children if parent else bones
            matches = [b for b in candidates if b != src and b.use_deform == src.use_deform
                       and (b.head_local - reflected).length < 1e-5]
            dst = matches[0] if len(matches) == 1 else None
        if dst is None or (parent and dst.parent != parent) or dst.name in pairs.values():
            raise ValueError(f"No unique matching joint on the opposite side for {name}")
        pairs[name] = dst.name
    return pairs


class XBD_OT_mirror_chain(bpy.types.Operator):
    bl_idname = "xbone.dynamics_mirror_chain"
    bl_label = "Mirror Chain"
    bl_description = "Add the opposite bone chain with a copy of its settings and joint overrides"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return _session is None and XBD_OT_chain_preset.poll(context)

    def execute(self, context):
        rig = context.object
        cfg = rig.xbone_dynamics
        src = cfg.chains[cfg.chain_index]
        try:
            state = chain_state(rig, src)
            stops = src.terminal_joints if src.all_descendants else ()
            pairs = mirrored_joints(rig, state, stops)
        except ValueError as exc:
            self.report({'WARNING'}, str(exc))
            return {'CANCELLED'}
        dst = cfg.chains.add()
        dst.root = pairs[src.root]
        dst.tip = pairs.get(src.tip, "")
        dst.all_descendants = src.all_descendants
        for entry in stops:
            dst.terminal_joints.add().bone = pairs.get(entry.bone, "")
        try:
            if set(chain_state(rig, dst).names) != {pairs[name] for name in state.names}:
                raise ValueError("The opposite subtree has different branches")
            Preview(rig, context.scene, context.view_layer)
        except ValueError as exc:
            cfg.chains.remove(len(cfg.chains) - 1)
            self.report({'WARNING'}, str(exc))
            return {'CANCELLED'}
        for field in ('use_custom_gravity', 'gravity', 'stiffness', 'bend_stiffness', 'damping',
                      'root_angle', 'tip_angle', 'tip_stiffness', 'radius', 'curve_parameter'):
            setattr(dst, field, getattr(src, field))
        dst.tuning_joint = pairs.get(src.tuning_joint, "")
        if src.depth_curves:
            dst.depth_curves = src.depth_curves.copy()
        for name in state.names:
            source, target = rig.pose.bones[name], rig.pose.bones[pairs[name]]
            target.property_unset("xbone_dynamics_override")
            if source.is_property_set("xbone_dynamics_override"):
                for key, _, _ in PARAMETERS:
                    for field in (key, "use_" + key):
                        setattr(target.xbone_dynamics_override, field,
                                getattr(source.xbone_dynamics_override, field))
        cfg.chain_index = len(cfg.chains) - 1
        return {'FINISHED'}


class XBD_OT_start(bpy.types.Operator):
    bl_idname = "xbone.dynamics_start"
    bl_label = "Start Live Simulation"

    @classmethod
    def poll(cls, context):
        rig = context.object
        return bool(is_xbone(rig) and rig.mode != 'EDIT' and rig.xbone_dynamics.enabled and _session is None)

    def execute(self, context):
        try:
            start_preview(Preview(context.object, context.scene, context.view_layer))
        except Exception as error:
            self.report({'ERROR'}, rpt_(str(error)))
            return {'CANCELLED'}
        return {'FINISHED'}


class XBD_OT_stop(bpy.types.Operator):
    bl_idname = "xbone.dynamics_stop"
    bl_label = "Stop Simulation"
    bl_description = "Stop the live simulation and restore the current animated pose"

    @classmethod
    def poll(cls, context):
        return _session is not None

    def execute(self, context):
        stop_preview()
        return {'FINISHED'}


class DynamicsPanel:
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "physics"

    @classmethod
    def poll(cls, context):
        return is_xbone(context.object) and context.object.xbone_dynamics.enabled


class XBD_PT_physics(DynamicsPanel, bpy.types.Panel):
    bl_idname = "PHYSICS_PT_xbone_dynamics"
    bl_label = "XBone Dynamics"

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        rig = context.object
        if _session and _session.rig == rig:
            layout.operator("xbone.dynamics_stop", icon='PAUSE')
        else:
            layout.operator("xbone.dynamics_start", icon='PLAY')
        layout.prop(rig.xbone_dynamics, "gravity")


class XBD_UL_chains(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        label = item.root if item.all_descendants else " → ".join(n for n in (item.root, item.tip) if n)
        layout.label(text=label or iface_("Chain {index}").format(index=index + 1),
                     icon='BONE_DATA', translate=False)


class XBD_UL_colliders(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        label = item.bone or iface_("Collider {index}").format(index=index + 1)
        layout.label(text=label, icon='MESH_UVSPHERE' if item.shape == 'SPHERE' else 'MESH_CAPSULE',
                     translate=False)


def dynamics_list(layout, cfg, prop, index_prop, list_type, add, remove):
    items = getattr(cfg, prop)
    index = getattr(cfg, index_prop)
    row = layout.row()
    row.template_list(list_type, "", cfg, prop, cfg, index_prop, rows=2)
    buttons = row.column(align=True)
    buttons.operator("xbone.dynamics_edit", text="", icon='ADD').action = add
    sub = buttons.row(align=True)
    sub.enabled = index < len(items)
    op = sub.operator("xbone.dynamics_edit", text="", icon='REMOVE')
    op.action, op.index = remove, index
    return items[index] if index < len(items) else None


class XBD_PT_chains(DynamicsPanel, bpy.types.Panel):
    bl_idname = "PHYSICS_PT_xbone_chains"
    bl_label = "Bone Chains"
    bl_parent_id = "PHYSICS_PT_xbone_dynamics"

    def draw(self, context):
        layout = self.layout
        rig = context.object
        chain = dynamics_list(layout, rig.xbone_dynamics, "chains", "chain_index",
                              "XBD_UL_chains", 'CHAIN', 'REMOVE_CHAIN')
        if chain is None:
            return
        layout.operator_menu_enum(XBD_OT_chain_preset.bl_idname, "preset", text="Presets", icon='PRESET')
        layout.operator(XBD_OT_mirror_chain.bl_idname, icon='MOD_MIRROR')
        layout.use_property_split = True
        anchors = layout.column()
        anchors.enabled = _session is None
        anchors.prop_search(chain, "root", rig.data, "bones")
        anchors.prop(chain, "all_descendants")
        if not chain.all_descendants:
            anchors.prop_search(chain, "tip", rig.data, "bones")
        else:
            header = anchors.row(align=True)
            header.label(text="Terminal Joints")
            header.operator("xbone.dynamics_edit", text="", icon='ADD').action = 'TERMINAL'
            for index, entry in enumerate(chain.terminal_joints):
                row = anchors.row(align=True)
                row.prop_search(entry, "bone", rig.data, "bones", text="")
                remove = row.operator("xbone.dynamics_edit", text="", icon='REMOVE')
                remove.action, remove.index = 'REMOVE_TERMINAL', index
        layout.prop(chain, "use_custom_gravity")
        if chain.use_custom_gravity:
            layout.prop(chain, "gravity")
        for key in ('stiffness', 'tip_stiffness', 'bend_stiffness', 'damping', 'root_angle', 'tip_angle', 'radius'):
            layout.prop(chain, key)


def current_chain(context):
    rig = context.object
    if is_xbone(rig):
        cfg = rig.xbone_dynamics
        if 0 <= cfg.chain_index < len(cfg.chains):
            return cfg.chains[cfg.chain_index]
    return None


def tuning_target(context, chain):
    rig = context.object
    if chain.tuning_joint:
        bone = rig.pose.bones.get(chain.tuning_joint)
    else:
        active = rig.data.bones.active
        bone = rig.pose.bones.get(active.name) if active else None
    if bone is None:
        return None, None
    if _session and _session.rig == rig:
        state = _session.chains[rig.xbone_dynamics.chain_index]
    else:
        try:
            state = chain_state(rig, chain)
        except ValueError:
            return bone, None
    try:
        j = state.names.index(bone.name)
    except ValueError:
        return bone, None
    return bone, state.fractions[j - 1] if j else None


class XBD_OT_depth_curve(bpy.types.Operator):
    bl_idname = "xbone.dynamics_depth_curve"
    bl_label = "Edit Depth Curve"
    bl_options = {'UNDO', 'INTERNAL'}
    action: EnumProperty(items=(('ENABLE', "Enable", ""), ('DISABLE', "Disable", ""),
                                ('UNLINK', "Make Single User", "")))

    @classmethod
    def poll(cls, context):
        return bool(current_chain(context) and context.object.is_editable)

    def execute(self, context):
        chain = current_chain(context)
        tree = chain.depth_curves
        if tree is None:
            if self.action != 'ENABLE':
                return {'CANCELLED'}
            tree = bpy.data.node_groups.new(".XBone Depth Curves", 'ShaderNodeTree')
            tree[PROFILE_TAG] = True
            chain.depth_curves = tree
        elif tree.users > 1 or not tree.is_editable:
            tree = tree.copy()
            chain.depth_curves = tree
        if self.action == 'UNLINK':
            return {'FINISHED'}
        key = chain.curve_parameter
        node = tree.nodes.get(key)
        if node is None:
            if self.action == 'DISABLE':
                return {'CANCELLED'}
            node = tree.nodes.new('ShaderNodeFloatCurve')
            node.name = key
            mapping = node.mapping
            mapping.clip_max_y = 2.
            mapping.initialize()
            for point in mapping.curves[0].points:
                point.location = (point.location.x, 1.)
            mapping.update()
            mapping.reset_view()
        node.mute = self.action == 'DISABLE'
        return {'FINISHED'}


class XBD_OT_joint_override(bpy.types.Operator):
    bl_idname = "xbone.dynamics_joint_override"
    bl_label = "Toggle Joint Override"
    bl_description = "Switch this parameter between its chain value and a value stored on this pose bone"
    bl_options = {'UNDO', 'INTERNAL'}
    parameter: EnumProperty(items=PARAMETERS)

    @classmethod
    def poll(cls, context):
        return bool(current_chain(context) and context.object.is_editable)

    def execute(self, context):
        chain = current_chain(context)
        bone, depth = tuning_target(context, chain)
        if depth is None:
            return {'CANCELLED'}
        override = bone.xbone_dynamics_override
        key = self.parameter
        flag = "use_" + key
        if not getattr(override, flag) and not override.is_property_set(key):
            index = next(i for i, p in enumerate(PARAMETERS) if p[0] == key)
            setattr(override, key, inherited_values(chain, [depth])[depth][index])
        setattr(override, flag, not getattr(override, flag))
        return {'FINISHED'}


class ChainTuningPanel(DynamicsPanel):
    bl_parent_id = "PHYSICS_PT_xbone_chains"
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        return super().poll(context) and current_chain(context) is not None


class XBD_PT_depth_curves(ChainTuningPanel, bpy.types.Panel):
    bl_idname = "PHYSICS_PT_xbone_depth_curves"
    bl_label = "Depth Curves"

    def draw(self, context):
        chain = current_chain(context)
        layout = self.layout
        layout.prop(chain, "curve_parameter")
        tree = chain.depth_curves
        node = tree.nodes.get(chain.curve_parameter) if tree else None
        enabled = node is not None and not node.mute
        layout.operator("xbone.dynamics_depth_curve", text="Use Depth Curve", depress=enabled,
                        icon='CHECKBOX_HLT' if enabled else 'CHECKBOX_DEHLT').action = 'DISABLE' if enabled else 'ENABLE'
        if enabled:
            shared = tree.users > 1 or not tree.is_editable
            if shared:
                layout.operator("xbone.dynamics_depth_curve", text="Make Curves Single User", icon='DUPLICATE').action = 'UNLINK'
            layout.label(text="Root to tip  ·  Multiplier 0–2×")
            col = layout.column()
            col.enabled = not shared
            col.template_curve_mapping(node, "mapping")


class XBD_PT_joint_overrides(ChainTuningPanel, bpy.types.Panel):
    bl_idname = "PHYSICS_PT_xbone_joint_overrides"
    bl_label = "Joint Overrides"

    def draw(self, context):
        chain = current_chain(context)
        layout = self.layout
        layout.prop_search(chain, "tuning_joint", context.object.data, "bones")
        bone, depth = tuning_target(context, chain)
        if bone is None:
            layout.label(text="Choose a joint or select one in the viewport")
            return
        layout.label(text=bone.name, icon='BONE_DATA', translate=False)
        if depth is None:
            layout.label(text="Choose a joint below the simulated root")
            return
        layout.label(text=iface_("Incoming link  ·  Depth {depth:.0%}").format(depth=depth), translate=False)
        inherited = inherited_values(chain, [depth])[depth]
        override = bone.xbone_dynamics_override
        for (key, label, _), value in zip(PARAMETERS, inherited):
            enabled = getattr(override, "use_" + key)
            row = layout.row(align=True)
            row.operator("xbone.dynamics_joint_override", text="",
                         icon='CHECKBOX_HLT' if enabled else 'CHECKBOX_DEHLT').parameter = key
            if enabled:
                row.prop(override, key, text=label)
            else:
                if key == 'swing':
                    value = f"{math.degrees(value):.1f}°"
                elif key == 'radius' and context.scene.unit_settings.system != 'NONE':
                    units = context.scene.unit_settings
                    value = bpy.utils.units.to_string(units.system, 'LENGTH', value * units.scale_length, precision=3)
                else:
                    value = f"{value:.3g}"
                row.label(text=f"{iface_(label)}   {value}", translate=False)


class XBD_PT_colliders(DynamicsPanel, bpy.types.Panel):
    bl_idname = "PHYSICS_PT_xbone_colliders"
    bl_label = "Colliders"
    bl_parent_id = "PHYSICS_PT_xbone_dynamics"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout
        rig = context.object
        collider = dynamics_list(layout, rig.xbone_dynamics, "colliders", "collider_index",
                                 "XBD_UL_colliders", 'COLLIDER', 'REMOVE_COLLIDER')
        if collider is None:
            return
        layout.use_property_split = True
        anchors = layout.column()
        anchors.enabled = _session is None
        anchors.prop(collider, "shape")
        anchors.prop_search(collider, "bone", rig.data, "bones")
        if collider.shape == 'CAPSULE':
            anchors.prop_search(collider, "end", rig.data, "bones")
        layout.prop(collider, "radius")


def header_stop(self, context):
    if _session and context.scene == _session.scene:
        self.layout.operator("xbone.dynamics_stop", icon='PAUSE')


classes = (XBD_JointOverride, XBD_TerminalJoint, XBD_Chain, XBD_Collider, XBD_Settings, XBD_OT_edit, XBD_OT_chain_preset, XBD_OT_start, XBD_OT_stop, XBD_UL_chains, XBD_UL_colliders,
           XBD_OT_mirror_chain, XBD_OT_depth_curve, XBD_OT_joint_override, XBD_PT_physics, XBD_PT_chains,
           XBD_PT_depth_curves, XBD_PT_joint_overrides, XBD_PT_colliders)
handlers = ((bpy.app.handlers.save_pre, before_change), (bpy.app.handlers.load_pre, before_change),
            (bpy.app.handlers.undo_pre, before_undo), (bpy.app.handlers.redo_pre, before_undo),
            (bpy.app.handlers.undo_post, after_undo), (bpy.app.handlers.redo_post, after_undo))


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Object.xbone_dynamics = PointerProperty(type=XBD_Settings)
    bpy.types.PoseBone.xbone_dynamics_override = PointerProperty(type=XBD_JointOverride)
    for callbacks, fn in handlers:
        callbacks.append(fn)
    bpy.types.VIEW3D_HT_header.prepend(header_stop)


def unregister():
    stop_preview()
    bpy.types.VIEW3D_HT_header.remove(header_stop)
    for callbacks, fn in handlers:
        callbacks.remove(fn)
    del bpy.types.PoseBone.xbone_dynamics_override
    del bpy.types.Object.xbone_dynamics
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)


if __name__ == "__main__" and not hasattr(bpy.types.Object, "xbone_dynamics"):
    register()
