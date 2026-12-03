# SPDX-License-Identifier: GPL-2.0-or-later
"""Real-time secondary motion preview for XBone joint chains."""

import math
import traceback
import uuid
from contextlib import contextmanager
from typing import NamedTuple

import bpy
import numpy as np
from bpy.app.handlers import persistent
from bpy.app.translations import pgettext_data as data_, pgettext_iface as iface_, pgettext_rpt as rpt_
from bpy.props import BoolProperty, CollectionProperty, EnumProperty, FloatProperty, FloatVectorProperty, IntProperty, PointerProperty, StringProperty
from mathutils import Matrix, Quaternion, Vector

from _xblender_live import PreviewClock, publish_sample, redraw_preview_controls
from _xblender_mesh_collision import SceneContacts
import _xbone_collision as collision
import _xbone_collision_view as collision_view
import _xbone_native as native
import _xbone_lateral as lateral
import _xbone_position_follow as position_follow


STEP = 1.0 / 60.0
EPS = 1e-7
MAX_CHAIN_SUBSTEPS = 4
# Target a gravity displacement of at most 1/80 of a link per Verlet step.
# Earth gravity is the reference for moving short chains even when gravity is off.
LINK_TRAVEL_FRACTION = 1.0 / 80.0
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


class _ChainParameters:
    depth_curves: PointerProperty(type=bpy.types.NodeTree, options={'HIDDEN'})
    curve_parameter: EnumProperty(name="Parameter", items=PARAMETERS, options=set())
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
    use_axial_elasticity: BoolProperty(name="Longitudinal Elasticity", default=False)
    max_stretch: FloatProperty(name="Maximum Stretch", subtype='PERCENTAGE', default=15., min=0., max=100.,
                               description="Maximum extension as a percentage of the animated link length")
    max_compression: FloatProperty(name="Maximum Compression", subtype='PERCENTAGE', default=10., min=0., max=95.,
                                   description="Maximum shortening as a percentage of the animated link length")
    limit_backward_drift: BoolProperty(name="Limit Backward Drift", default=False)
    backward_distance: FloatProperty(
        name="Backward Allowance", subtype='DISTANCE', min=0.,
        description="Maximum distance a simulated joint may move behind its animated position "
                    "along armature +Y, following the root parent")


CHAIN_FIELDS = (
    ('gravity', "Gravity Strength", ""), ('stiffness', "Pose Stiffness", ""),
    ('tip_stiffness', "Tip Stiffness Factor", ""), ('bend_stiffness', "Bend Stiffness", ""),
    ('damping', "Damping", ""), ('root_angle', "Root Swing Limit", ""),
    ('tip_angle', "Tip Swing Limit", ""), ('radius', "Bone Radius", ""),
    ('depth_curves', "Depth Curves", ""),
    ('use_axial_elasticity', "Longitudinal Elasticity", ""), ('max_stretch', "Maximum Stretch", ""),
    ('max_compression', "Maximum Compression", ""),
    ('backward_distance', "Limit Backward Drift", ""),
)


def redraw_colliders(_self, _context):
    if not bpy.app.background:
        redraw_preview_controls()


class XBD_ChainGroup(_ChainParameters, bpy.types.PropertyGroup):
    # 'name' is a stable collection key, independent of the editable display name.
    label: StringProperty(name="Group Name")
    expanded: BoolProperty(name="Show Chains", default=True, options=set())
    lateral_mode: EnumProperty(name="Horizontal Connections", items=(
        ('NONE', "Off", "Simulate the chains independently"),
        ('AUTO', "Automatic Neighbors", "Connect nearby strands using their rest positions"),
        ('OPEN', "Ordered Strip", "Connect adjacent chains in list order, leaving an open seam"),
        ('LOOP', "Ordered Loop", "Also connect the last chain to the first")),
        default='NONE', update=redraw_colliders)
    lateral_stiffness: FloatProperty(name="Horizontal Stiffness", subtype='FACTOR', default=.65, min=0, max=1,
                                     description="Resistance to stretching and compression between adjacent chains")
    show_lateral: BoolProperty(name="Show Horizontal Links", default=True, update=redraw_colliders)


class XBD_Chain(_ChainParameters, bpy.types.PropertyGroup):
    group_id: StringProperty(options={'HIDDEN'})
    overrides: EnumProperty(items=[(*item, 1 << i) for i, item in enumerate(CHAIN_FIELDS)],
                            options={'ENUM_FLAG', 'HIDDEN'})
    terminal_joints: CollectionProperty(type=XBD_TerminalJoint, name="Terminal Joints")
    tuning_joint: StringProperty(name="Joint", options=set(),
                                 description="Leave empty to follow the active joint in the viewport")
    all_descendants: BoolProperty(name="Include All Descendants", default=False,
                                  description="Simulate every branch below the root bone")
    root: StringProperty(name="Root Bone")
    tip: StringProperty(name="Tip Bone")


class XBD_Collider(bpy.types.PropertyGroup):
    bone: StringProperty(name="Attachment Bone", update=redraw_colliders)
    end: StringProperty(name="End Bone", update=redraw_colliders)
    shape: EnumProperty(name="Shape", items=(('SPHERE', "Sphere", ""), ('CAPSULE', "Capsule", "")),
                        update=redraw_colliders)
    radius: FloatProperty(name="Radius", subtype='DISTANCE', default=0.15, min=0.0001, update=redraw_colliders)
    offset: FloatVectorProperty(size=3, subtype='TRANSLATION', options={'HIDDEN'})
    axis_rotation: FloatVectorProperty(size=4, subtype='QUATERNION', default=(1, 0, 0, 0), options={'HIDDEN'})
    height: FloatProperty(name="Cylinder Height", description="Distance between the two cap centers",
                          subtype='DISTANCE', min=0, get=collision.cylinder_height, set=collision.set_height,
                          update=redraw_colliders)


def select_group(settings, _context):
    settings.active_item_type = 'GROUP'


def select_chain(settings, _context):
    settings.active_item_type = 'CHAIN'


class XBD_Settings(bpy.types.PropertyGroup):
    enabled: BoolProperty(default=False)
    chains: CollectionProperty(type=XBD_Chain)
    groups: CollectionProperty(type=XBD_ChainGroup)
    active_item_type: EnumProperty(items=(('CHAIN', "Bone Chain", "", 0), ('GROUP', "Group", "", 1)),
                                   default='CHAIN', options={'HIDDEN'})
    group_index: IntProperty(min=0, options=set(), update=select_group)
    colliders: CollectionProperty(type=XBD_Collider)
    use_scene_collision: BoolProperty(name="Scene Collision Meshes", default=True)
    show_bone_colliders: BoolProperty(name="Show Bone Colliders", default=True, update=redraw_colliders)
    show_colliders: BoolProperty(name="Show Attached Colliders", default=True, update=redraw_colliders)
    chain_index: IntProperty(min=0, options=set(), update=select_chain)
    collider_index: IntProperty(min=0, options=set())
    gravity: FloatProperty(name="Gravity Strength", default=9.81, min=0, max=100)


def is_xbone(obj):
    return bool(obj and obj.type == 'ARMATURE' and obj.data.is_xbone)


def active_group(cfg):
    return cfg.groups[cfg.group_index] if cfg.group_index < len(cfg.groups) else None


def chain_group(chain):
    return chain.id_data.xbone_dynamics.groups.get(chain.group_id) if chain.group_id else None


def selected_item_type(cfg):
    # Older files have both indices but no row type. Prefer their active chain when available.
    if not cfg.chains:
        return 'GROUP' if cfg.groups else 'CHAIN'
    return cfg.active_item_type if cfg.groups else 'CHAIN'


def selected_group(cfg):
    if selected_item_type(cfg) == 'GROUP':
        return active_group(cfg)
    if cfg.chain_index < len(cfg.chains):
        return chain_group(cfg.chains[cfg.chain_index])
    return None


def parameter_owner(chain, field):
    return chain if field in chain.overrides else chain_group(chain) or chain


def axial_limits(chain):
    if parameter_owner(chain, 'use_axial_elasticity').use_axial_elasticity:
        stretch = parameter_owner(chain, 'max_stretch').max_stretch
        compression = parameter_owner(chain, 'max_compression').max_compression
        if stretch or compression:
            return 1. - .01 * compression, 1. + .01 * stretch
    return None


def copy_parameter(src, dst, field):
    if field == 'gravity':
        dst.use_custom_gravity = src.use_custom_gravity
    if field == 'backward_distance':
        dst.limit_backward_drift = src.limit_backward_drift
    if field == 'depth_curves':
        # An explicit copy is independent; inherited chains read the group's tree directly.
        old = dst.depth_curves
        dst.depth_curves = src.depth_curves.copy() if src.depth_curves else None
        if old and not old.users and old.is_editable and old.get(PROFILE_TAG):
            bpy.data.node_groups.remove(old)
    else:
        setattr(dst, field, getattr(src, field))


def detach_chain(chain):
    group = chain_group(chain)
    if group:
        for field, _, _ in CHAIN_FIELDS:
            if field not in chain.overrides:
                copy_parameter(group, chain, field)
    chain.group_id = ""
    chain.overrides = set()


def assign_chain_group(chain, group):
    if group is None:
        if chain.group_id:
            detach_chain(chain)
    else:
        group.expanded = True
        if chain.group_id != group.name:
            chain.group_id = group.name
            chain.overrides = set()


def new_group(cfg, source=None):
    group = cfg.groups.add()
    group.name = uuid.uuid4().hex
    labels = {g.label for g in cfg.groups}
    index = 1
    while (label := data_("Group {index}").format(index=index)) in labels:
        index += 1
    group.label = label
    if source:
        for field, _, _ in CHAIN_FIELDS:
            copy_parameter(parameter_owner(source, field), group, field)
    cfg.group_index = len(cfg.groups) - 1
    return group


def selected_root_bones(rig):
    if rig.mode == 'EDIT':
        bones = (b for b in rig.data.edit_bones if b.select and not b.hide)
    elif rig.mode == 'POSE':
        bones = (p.bone for p in rig.pose.bones if p.select and not p.hide)
    else:
        return []
    return [b for b in bones if not b.collections or any(c.is_visible_effectively for c in b.collections)]


def add_selected_roots(rig, roots, *, ensure_group):
    cfg = rig.xbone_dynamics
    by_root = {chain.root: i for i, chain in enumerate(cfg.chains) if chain.root}
    # An explicit root-to-tip chain keeps ownership of its interior links.
    bones = rig.data.edit_bones if rig.mode == 'EDIT' else rig.data.bones
    occupied = set()
    for chain in cfg.chains:
        if chain.all_descendants or not chain.tip:
            continue
        tip = bones.get(chain.tip)
        if tip and any(b.name == chain.root for b in tip.parent_recursive):
            for ancestor in tip.parent_recursive:
                if ancestor.name == chain.root:
                    break
                occupied.add(ancestor.name)
    valid = [b for b in roots if b.name in by_root or (b.children and b.name not in occupied)]
    if not valid:
        return 0
    active = bones.active
    primary = active if active and active in valid else valid[0]
    group = selected_group(cfg)
    if not group and ensure_group:
        source = cfg.chains[by_root[primary.name]] if primary.name in by_root else None
        group = new_group(cfg, source)
    empty = iter([i for i, chain in enumerate(cfg.chains) if not chain.root and not chain.tip])
    for bone in valid:
        index = by_root.get(bone.name)
        if index is None:
            index = next(empty, len(cfg.chains))
            chain = cfg.chains.add() if index == len(cfg.chains) else cfg.chains[index]
            chain.root = bone.name
            chain.all_descendants = True
            tip = bone
            while len(tip.children) == 1:
                tip = tip.children[0]
            chain.tip = tip.name
        if group:
            assign_chain_group(cfg.chains[index], group)
        by_root[bone.name] = index
    cfg.chain_index = by_root[primary.name]
    return len(valid)


def chain_names(rig, chain, bones=None):
    bone = (rig.pose.bones if bones is None else bones).get(chain.tip)
    names = []
    while bone:
        names.append(bone.name)
        if bone.name == chain.root:
            if len(names) > 1:
                return names[::-1]
            break
        bone = bone.parent
    raise ValueError("The tip must be a descendant of the root bone")


class ChainTopology(NamedTuple):
    root: str
    tip: str
    all_descendants: bool
    terminals: tuple

    @classmethod
    def from_chain(cls, chain):
        return cls(chain.root, chain.tip, chain.all_descendants,
                   tuple(entry.bone for entry in chain.terminal_joints))


def chain_state(rig, cfg, bones=None, children=None):
    return topology_state(rig, ChainTopology.from_chain(cfg), bones, children)


def topology_state(rig, topology, bones=None, children=None, roots=None):
    bones = rig.pose.bones if bones is None else bones
    if not topology.all_descendants:
        return ChainState(chain_names(rig, topology, bones))
    root = bones.get(topology.root)
    if not root:
        raise ValueError("Choose a root bone for the simulated subtree")
    if children is None:
        children = {}
        for bone in bones:
            if bone.parent:
                children.setdefault(bone.parent.name, []).append(bone.name)
    names, parents = [], []
    # A nested chain owns the outgoing links at its root. Its attachment
    # remains a terminal particle in the parent chain.
    roots = {chain.root for chain in rig.xbone_dynamics.chains} if roots is None else set(roots)
    for name in topology.terminals:
        if name:
            bone = bones.get(name)
            if bone is None or root not in bone.parent_recursive:
                raise ValueError(f"Terminal joint must be a descendant of {root.name}: {name}")
            roots.add(name)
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
    group = chain_group(cfg)
    overrides = cfg.overrides if group else ()

    def value(field):
        return getattr(cfg if group is None or field in overrides else group, field)

    tree = value('depth_curves')
    if tree:
        for i, (key, _, _) in enumerate(PARAMETERS):
            node = tree.nodes.get(key)
            if node and node.bl_idname == 'ShaderNodeFloatCurve' and not node.mute:
                mappings.append((i, node.mapping))
    root, tip = value('root_angle'), value('tip_angle')
    stiffness, taper = value('stiffness'), value('tip_stiffness')
    bend, damping, radius = value('bend_stiffness'), value('damping'), value('radius')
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


def segment_contact(direction, parent, length, axis, limit, colliders, bone_radius, planes=()):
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
        for t, surface, normal in planes:
            depth = (surface - (parent + direction * (length * t))).dot(normal)
            if depth <= EPS:
                continue
            gradient = normal - direction * normal.dot(direction)
            if gradient.length_squared < EPS * EPS:
                gradient = direction.orthogonal().normalized()
            turn = gradient * (depth / (t * length * max(gradient.length_squared, EPS)))
            direction = direction_limited((direction + turn).normalized(), axis, limit)
            corrected = True
        if not corrected:
            break
    return direction


def joint_rotation(source, target):
    """One pose rotation must account for every outgoing link of a joint."""
    if len(source) == 1:
        a, b = source[0], target[0]
        return a.rotation_difference(b) if min(a.length, b.length) > EPS else Quaternion()
    if len(source) == 2 and (source[0] - source[1]).length_squared == 0:
        # Coincident FK and deform children give a rank-one fit. Its target
        # direction is the sum of their two offsets.
        axis = target[0] + target[1]
        if source[0].length * axis.length > EPS ** 2:
            return source[0].rotation_difference(axis)
        return Quaternion()
    a, b = np.asarray(source), np.asarray(target)
    u, singular, vt = np.linalg.svd(a.T @ b)
    if singular[0] <= EPS ** 2:
        return Quaternion()
    if singular[1] <= singular[0] * 1e-7:
        return Vector(u[:, 0]).rotation_difference(Vector(vt[0]))
    u[:, -1] *= np.linalg.det(u @ vt)
    return Matrix((u @ vt).T).to_quaternion()


def elastic_basis(authored, turn, source, solved):
    """Stretch in the span of the outgoing joint offsets, preserving perpendicular thickness."""
    denom = sum(v.length_squared for v in source)
    if denom <= EPS**2:
        return turn.to_matrix() @ authored
    ratio = math.sqrt(sum(v.length_squared for v in solved) / denom)
    axes = []
    for vector in source:
        v = vector.copy()
        for axis in axes:
            v -= axis * v.dot(axis)
        if v.length > max(EPS, vector.length * 1e-5):
            axes.append(v.normalized())
    stretched = authored.copy()
    for i, col in enumerate(authored.col):
        for axis in axes:
            stretched.col[i] += axis * ((ratio - 1.) * axis.dot(col))
    return turn.to_matrix() @ stretched


class ChainInput(NamedTuple):
    chain: object
    matrices: list
    pose: list
    values: list
    gravity: Vector
    colliders: list
    prior: object
    packed: object
    prior_packed: object
    elastic: object = None
    rear_limit: object = None


def backward_plane(settings, root, world, mount=None):
    owner = parameter_owner(settings, 'backward_distance')
    if not owner.limit_backward_drift:
        return None
    # Transport a rest-armature plane with the animated mount, including non-uniform scaling.
    frame = world.to_3x3()
    if root.parent:
        parent = root.parent
        pose = parent.matrix if mount is None else mount
        frame = frame @ pose.to_3x3() @ parent.bone.matrix_local.to_3x3().inverted_safe()
    normal = frame.inverted_safe().transposed() @ Vector((0., 1., 0.))
    scale = normal.length
    if scale <= EPS:
        return None
    return normal / scale, owner.backward_distance / scale


def step_count(lengths, gravity, frame_dt):
    shortest = min((length for length in lengths if length > EPS), default=math.inf)
    travel = max(9.81, gravity.length) * frame_dt**2
    return max(1, min(MAX_CHAIN_SUBSTEPS, math.ceil(math.sqrt(travel / (shortest * LINK_TRAVEL_FRACTION)))))


class ChainState:
    def __init__(self, names, parents=None):
        self.names = names
        self.positions = []
        self.previous = []
        self.previous_dt = STEP
        self.anchor = None
        self.outputs = []
        self.topology(parents if parents is not None else list(range(-1, len(names) - 1)))

    def topology(self, parents):
        self.parents = parents
        self.is_linear = all(p == j - 1 for j, p in enumerate(parents))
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
        self.previous_dt = STEP
        self.anchor = pose[0].copy()

    def segment_values(self, cfg, rig=None):
        values = inherited_values(cfg, self.fractions)
        return [None] + [tuned_values(values[x], rig.pose.bones.get(self.names[j]) if rig else None)
                         for j, x in enumerate(self.fractions, 1)]

    def advance(self, pose, cfg, gravity, colliders, space=None, values=None, meshes=(), phase=(0., 1.),
                packed_capsules=None, frame_dt=STEP, repeats=1, previous_colliders=None, previous_packed=None,
                elastic=None, rear_limit=None):
        rest = [Vector()] + [pose[j] - pose[p] for j, p in enumerate(self.parents[1:], 1)]
        lengths = [v.length for v in rest]
        substeps = step_count(lengths, gravity, frame_dt)
        dt = frame_dt / substeps
        if values is None:
            values = self.segment_values(cfg)
        if elastic is None:
            elastic = axial_limits(cfg)
        # Spread the nominal step's constraint work and bend relaxation across substeps.
        passes = max(1, math.ceil(8 * frame_dt / (STEP * substeps)))
        if (packed_capsules is not None and not meshes and rear_limit is None and
                (self.is_linear or (not elastic and not len(packed_capsules) and not previous_colliders
                                    and not gravity.x and not gravity.y and native.fork_kernel()))):
            if previous_packed is None and previous_colliders is not None:
                previous_packed = native.pack_capsules(previous_colliders)
            native.advance(self, pose, values, packed_capsules, gravity.z, substeps, passes, dt, repeats,
                           packed_capsules if previous_packed is None else previous_packed, elastic)
            return
        for _ in self.constraint_sweeps(pose, rest, lengths, gravity, values, colliders, previous_colliders,
                                        space, meshes, phase, dt, substeps, passes, repeats, elastic, rear_limit):
            pass

    def constraint_sweeps(self, pose, rest, lengths, gravity, values, colliders, previous_colliders,
                          space, meshes, phase, dt, substeps, passes, repeats, elastic=None, rear_limit=None):
        axes = [v.normalized() for v in rest]
        normals = [axes[p].cross(axes[j]) for j, p in enumerate(self.parents)]
        angles = [math.atan2(normals[j].length, axes[p].dot(axes[j])) for j, p in enumerate(self.parents)]
        relaxation = [0.] + [1 - (1 - v[1]) ** (dt / (STEP * passes)) for v in values[1:]]
        limits = [0.] + [v[3] for v in values[1:]]
        decay = [0.] + [math.exp(-v[2] * dt) for v in values[1:]]
        start = self.positions[0]
        total_steps = repeats * substeps
        rear = None
        if rear_limit is not None:
            rear_normal, allowance = rear_limit
            rear_depths = [(v - pose[0]).dot(rear_normal) + allowance for v in pose]
            rear = (rear_normal, rear_depths, rest)
        # Implicit damped axial spring around the authored length. Unlike a
        # free interval constraint, unloaded links return to their input pose length.
        omega_dt = math.tau * 4. * dt
        damping_dt = 1.4 * omega_dt
        for k in range(1, total_steps + 1):
            fraction = k / total_steps
            anchor = pose[0].copy() if k == total_steps else start.lerp(pose[0], fraction)
            contacts = collision.interpolate_capsules(previous_colliders, colliders, fraction)
            old = self.positions
            predicted = [anchor]
            # Preserve velocity when scale or gravity changes the substep duration.
            time_ratio = dt / self.previous_dt
            for j, p in enumerate(self.parents[1:], 1):
                displacement = (old[j] - self.previous[j]) * (time_ratio * decay[j])
                parent = anchor if p == 0 else old[p]
                acceleration = gravity + values[j][0] * (parent + rest[j] - old[j])
                predicted.append(old[j] + displacement + acceleration * dt**2)
            targets = lengths
            fit_rest = rest
            if elastic:
                targets = list(lengths)
                for j, p in enumerate(self.parents[1:], 1):
                    length = lengths[j]
                    error = ((predicted[j] - predicted[p]).length - length +
                             damping_dt * ((old[j] - old[p]).length - length))
                    free_length = length + error / (1. + damping_dt + omega_dt**2)
                    targets[j] = max(length * elastic[0], min(length * elastic[1], free_length))
                for kids in self.children:
                    if len(kids) > 1:
                        # A fork keeps its angles and uses one axial ratio across its span.
                        denom = sum(lengths[j]**2 for j in kids)
                        ratio = sum(targets[j]*lengths[j] for j in kids) / denom if denom > EPS**2 else 1.
                        for j in kids:
                            targets[j] = lengths[j] * ratio
                fit_rest = [axis * length for axis, length in zip(axes, targets)]
            for sweep in range(passes):
                self._constraint_sweep(predicted, targets, axes, angles, normals, limits, relaxation, sweep)
                # Peers can project horizontal distances before the next sweep;
                # collision and the realizable bone rotations are fitted last.
                yield predicted
            planes = None
            if meshes:
                t0 = phase[0] + phase[1] * (k - 1) / total_steps
                planes = collision.mesh_contact_planes(meshes, old, predicted, self.parents, targets, values,
                                                       t0, t0 + phase[1] / total_steps, dt * total_steps / phase[1])
            if rear_limit is not None:
                if planes is None:
                    planes = [[] for _ in pose]
                for j in range(1, len(planes)):
                    planes[j].append((1., anchor + rear_normal * rear_depths[j], -rear_normal))
            self._fit_pose(predicted, fit_rest, targets, axes, limits, None if elastic else space,
                           contacts, values, planes, rear)
            self.previous, self.positions = old, predicted
            self.previous_dt = dt

    def _constraint_sweep(self, predicted, lengths, axes, angles, normals, limits, relaxation, sweep):
        count = len(predicted)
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

    def _fit_pose(self, predicted, rest, lengths, axes, limits, space, colliders, values, planes, rear=None):
        for p in self.drivers:
            parent = predicted[p]
            kids = self.children[p]
            desired = []
            for j in kids:
                edge = predicted[j] - parent
                direction = edge.normalized() if edge.length > EPS else axes[j]
                if lengths[j] > EPS:
                    direction = direction_limited(direction, axes[j], limits[j])
                    direction = segment_contact(direction, parent, lengths[j], axes[j], limits[j], colliders,
                                                values[j][4], planes[j] if planes else ())
                desired.append(direction * lengths[j])

            if len(kids) == 1 and space is None and rear is None:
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
                                                    colliders, values[j][4], planes[j] if planes else ())
                        if (direction - world_edge.normalized()).length > 1e-5:
                            dest = space[1] @ direction if space else direction
                            turn = (turn @ v).rotation_difference(dest) @ turn
                            adjusted = True
                    if not adjusted:
                        break
            if len(kids) > 1 or rear is not None:
                # Contact, fork fitting or non-uniform scale can leave a sibling outside its
                # limits. Back off the actual shared rotation before publishing the joint.
                def within_limits(rotation):
                    for j, v in zip(kids, local):
                        if lengths[j] > EPS:
                            edge = space[0] @ (rotation @ v) if space else rotation @ v
                            if axes[j].angle(edge, 0.) > limits[j] + 1e-5:
                                return False
                            if rear and (parent - predicted[0] + edge).dot(rear[0]) > rear[1][j] + EPS:
                                return False
                    return True

                if not within_limits(turn):
                    lo, hi = 0., 1.
                    identity = Quaternion()
                    if rear and not within_limits(identity):
                        # A stretched or compressed span can itself cross the plane at zero turn.
                        # The authored span is always feasible when the parent is on its side.
                        local = [space[1] @ rear[2][j] if space else rear[2][j] for j in kids]
                    for _ in range(12):
                        mid = .5 * (lo + hi)
                        if within_limits(identity.slerp(turn, mid)):
                            lo = mid
                        else:
                            hi = mid
                    turn = identity.slerp(turn, lo)
            for j, v in zip(kids, local):
                predicted[j] = parent + (space[0] @ (turn @ v) if space else turn @ v)


def advance_lateral(inputs, links, strength, space, meshes, phase, frame_dt, steps):
    rest, lengths = [], []
    substeps = 1
    for s in inputs:
        edges = [Vector()] + [s.pose[j] - s.pose[p] for j, p in enumerate(s.chain.parents[1:], 1)]
        sizes = [v.length for v in edges]
        rest.append(edges)
        lengths.append(sizes)
        substeps = max(substeps, step_count(sizes, s.gravity, frame_dt))
    dt = frame_dt / substeps
    passes = max(1, math.ceil(8 * frame_dt / (STEP * substeps)))
    factor = 1 - (1 - strength) ** (dt / (STEP * passes))
    targets = np.ascontiguousarray(links.rest @ np.asarray(space[0]).T)
    first = inputs[0]
    if (not meshes and first.packed is not None and native.lateral_kernel() and
            all(s.rear_limit is None and s.chain.is_linear and s.packed is first.packed and
                s.prior_packed is first.prior_packed for s in inputs)):
        native.advance_lateral(inputs, links.edges, targets, factor, substeps, passes, dt, steps)
        return
    vectors = [Vector(row) for row in targets]
    distances = [v.length for v in vectors]
    solvers = [s.chain.constraint_sweeps(s.pose, edges, sizes, s.gravity, s.values, s.colliders,
                                         s.prior, space, meshes, phase, dt, substeps, passes, steps, s.elastic, s.rear_limit)
               for s, edges, sizes in zip(inputs, rest, lengths)]
    for _ in range(steps * substeps):
        for sweep in range(passes):
            predicted = [next(solver) for solver in solvers]
            lateral.project(predicted, links, vectors, distances, factor, sweep % 2)
    for solver in solvers:
        next(solver, None)  # Finish collision fitting and commit the last substep.


class Preview:
    def __init__(self, rig, scene, layer, *, chain_states=None):
        self.rig = rig
        self.state = None
        self.published_pose = None
        self.published_links = []
        self.wake_timer = None
        self.had_animation_data = rig.animation_data is not None
        self.layer = layer
        self.scene_contacts = SceneContacts(rig, 1.)
        self.collider_sample = {}
        self.scene = scene
        self.clock = PreviewClock(STEP, 4)
        self.frame = self.scene.frame_current
        cfg = rig.xbone_dynamics
        if not cfg.chains:
            raise ValueError("Add a bone chain before starting the simulation")
        self.chains = chain_states if chain_states is not None else [chain_state(rig, chain) for chain in cfg.chains]
        # Group independent chains in one evaluation pass, regardless of list order.
        moving, depths, self.parent_chains = lateral.dependencies(self.chains, rig.pose.bones)
        depths, self.has_follow_dependency = position_follow.simulation_depths(
            self.chains, rig.pose.bones, moving, self.parent_chains, depths)
        self.depths = depths
        # Only complete, unconstrained FK twigs can reconstruct the authored
        # pose while their displayed rotations remain applied.
        parents = {b.parent.name for b in rig.pose.bones if b.parent}
        self.fk_input = (not any(depths) and all(c.is_linear and rig.pose.bones[c.names[0]].parent
                         and c.names[-1] not in parents for c in self.chains))
        if self.fk_input:
            self.fk_input = all(len(rig.pose.bones[n].children) == 1 and not rig.pose.bones[n].constraints
                                for c in self.chains for n in c.names[:-1])
        self.moving = moving
        self.fk_signature = None
        self.order = sorted(range(len(depths)), key=depths.__getitem__)
        self.stage_ends = {index for i, index in enumerate(self.order)
                           if i + 1 == len(self.order) or depths[index] != depths[self.order[i + 1]]}
        self.lateral_signature = None
        self.lateral_networks = []
        for col in cfg.colliders:
            for name in ([col.bone, col.end] if col.shape == 'CAPSULE' and col.end else [col.bone]):
                bone = rig.pose.bones.get(name)
                if not bone or any(b.name in moving for b in bone.parent_recursive):
                    raise ValueError("Choose a collider bone outside the simulated chain")

    def install(self):
        # Updating normal transform/constraint RNA sends editor notifications which
        # invalidate gizmo picking between hover and press. Drive both passes from
        # one private input ID, tagging only its evaluation when publishing a sample.
        self.state = bpy.data.objects.new("XBone Preview State", None)
        self.state[TARGET_TAG] = True
        self.state["_xbone_pose_samples_v1"] = {}
        self.state["_xbone_enabled_depth"] = -1
        if self.fk_input:
            self.state["_xbone_fk_names"] = {n: 1 for chain in self.chains for n in chain.names}
        elif any(self.depths):
            bones = self.rig.pose.bones
            names = {n for chain in self.chains for n in chain.names}
            for chain in self.chains:
                names.update(b.name for b in bones[chain.names[0]].children_recursive)
            # Leaf display bones track the same joints via ordinary constraint
            # relations. Their updates need not invalidate the entire pose.
            displays = {b.name for b in bones if not b.parent and not b.children
                        and any(c.type in {'COPY_LOCATION', 'STRETCH_TO'} and c.target == self.rig
                                and c.subtarget in names for c in b.constraints)}
            self.local_consumers = names | displays
            self.state["_xbone_fk_names"] = dict.fromkeys(self.local_consumers, 1)
        samples = self.state["_xbone_pose_samples_v1"]
        for chain, depth in zip(self.chains, self.depths):
            for i in chain.drivers:
                name = chain.names[i]
                con = self.rig.pose.bones[name].constraints.new('COPY_ROTATION')
                chain.outputs.append((name, con))
                con.name = data_("XBone Dynamics Preview")
                con.target = self.state
                con.subtarget = name
                con.owner_space = 'POSE'
                samples[name] = [float(depth), 1., 0., 0., 0.]

    def _fk_sources(self, evaluated):
        """Reuse the sampled FK pose across object motion, while tracking all authored inputs."""
        bones = evaluated.pose.bones
        rest_bones = evaluated.data.bones
        signature = []
        for collection, key, width, dtype in (
                (bones, 'matrix_basis', 16, np.float32), (rest_bones, 'matrix_local', 16, np.float32),
                (rest_bones, 'inherit_scale', 1, np.int32), (rest_bones, 'use_inherit_rotation', 1, np.bool_),
                (rest_bones, 'use_local_location', 1, np.bool_)):
            buf = np.empty(len(collection) * width, dtype=dtype)
            collection.foreach_get(key, buf)
            signature.append(buf.tobytes())
        parents = {bones[c.names[0]].parent.name for c in self.chains}
        signature.append({name: tuple(tuple(row) for row in bones[name].matrix) for name in parents})
        if signature != self.fk_signature:
            sources = []
            for c in self.chains:
                parent = bones[c.names[0]].parent
                parent_matrix, parent_rest = parent.matrix, parent.bone.matrix_local
                matrices = []
                for name in c.names:
                    b = bones[name]
                    rest = b.bone.matrix_local
                    parent_matrix = b.bone.convert_local_to_pose(b.matrix_basis, rest,
                                                                 parent_matrix=parent_matrix,
                                                                 parent_matrix_local=parent_rest)
                    matrices.append(parent_matrix)
                    parent_rest = rest
                sources.append(matrices)
            self.fk_matrices = sources
            self.fk_signature = signature
        return self.fk_matrices

    def _local_pose_inputs(self, evaluated):
        """Read FK channels whose local transform is independent of the preview output."""
        bones = evaluated.pose.bones
        relative = {}
        mounts = []
        controls = set()
        for index, chain in enumerate(self.chains):
            parent = bones[chain.names[0]].parent
            ancestor = self.parent_chains[index]
            if not parent or (ancestor is not None and parent.name not in self.chains[ancestor].names):
                return None
            mounts.append((parent.name, parent.matrix.copy()))
            if ancestor is None and not self._rigid_basis(parent.matrix):
                return None
            for name in chain.names:
                if name in relative:
                    continue
                b = bones[name]
                constraints = list(b.constraints)
                if name in self.moving:
                    if not constraints or constraints[-1].type != 'COPY_ROTATION':
                        return None
                    preview = constraints.pop()
                    if (not preview.target or preview.target.original != self.state or preview.subtarget != name
                            or preview.mute or preview.influence != 1 or preview.owner_space != 'POSE'
                            or preview.mix_mode != 'REPLACE' or not all((preview.use_x, preview.use_y, preview.use_z))
                            or any((preview.invert_x, preview.invert_y, preview.invert_z))):
                        return None
                source = b
                if constraints:
                    con = constraints[0]
                    if (len(constraints) != 1 or con.type != 'COPY_TRANSFORMS' or con.mute or con.influence != 1
                            or con.target != evaluated or con.owner_space != 'LOCAL' or con.target_space != 'LOCAL'
                            or con.mix_mode != 'REPLACE' or con.head_tail != 0):
                        return None
                    source = bones.get(con.subtarget)
                    if not source or source.constraints or source.parent != b.parent or source.is_in_ik_chain:
                        return None
                for joint in (b, source):
                    bone = joint.bone
                    if (joint.is_in_ik_chain or bone.inherit_scale != 'FULL' or not bone.use_inherit_rotation
                            or not bone.use_local_location or bone.use_connect):
                        return None
                controls.update((b.name, source.name))
                matrix = b.parent.bone.matrix_local.inverted_safe() @ b.bone.matrix_local @ source.matrix_basis
                if not self._rigid_basis(matrix):
                    return None
                relative[name] = matrix
        # A driven channel can depend on another chain's solved pose at this depth.
        anim = evaluated.animation_data
        if anim and anim.drivers:
            paths = tuple(bones[n].path_from_id() for n in controls)
            if any(fc.data_path.startswith(paths) for fc in anim.drivers):
                return None
        return relative, mounts

    @staticmethod
    def _rigid_basis(matrix):
        basis = matrix.to_3x3()
        scale = basis.to_scale()
        return (basis.is_orthogonal_axis_vectors and basis.determinant() > EPS
                and max(scale) - min(scale) < 1e-6 * max(scale))

    def _local_chain_pose(self, chain, relative, mount, samples=None, index=None):
        matrices = []
        for name, parent in zip(chain.names, chain.parents):
            matrix = (mount if parent == -1 else matrices[parent]) @ relative[name]
            if samples is not None and self.moving.get(name) == index:
                rotation = Quaternion(tuple(samples[name])[1:])
                matrix = Matrix.LocRotScale(matrix.translation, rotation.normalized(), matrix.to_scale())
            matrices.append(matrix)
        return matrices

    def tick(self, steps, frame_dt=STEP, *, defer_output=False, _batch=None):
        rig = self.rig
        if rig.mode == 'EDIT' or self.layer.objects.get(rig.name) != rig:
            raise ValueError("The armature is no longer available for preview")
        cfg = rig.xbone_dynamics
        index_in_batch, batch_size, snapped, base, local = _batch or (0, 1, set(), None, None)
        if (_batch is None and self.depths[self.order[-1]] and not self.has_follow_dependency
                and rig.data.pose_position == 'POSE'
                and not cfg.colliders and not cfg.use_scene_collision
                and not any(axial_limits(c) for c in cfg.chains)):
            if not defer_output:
                self.layer.update()
            local = self._local_pose_inputs(rig.evaluated_get(self.layer.depsgraph))
        if steps > 1 and self.depths[self.order[-1]]:
            snapped = set()
            # All substeps see one authored animation sample. Keep the base pose
            # for this batch only. Collision sampling still needs the live graph.
            base = {} if not cfg.colliders and not cfg.use_scene_collision else None
            for i in range(steps):
                self.tick(1, frame_dt, _batch=(i, steps, snapped, base, local), defer_output=defer_output)
            return
        phase = (index_in_batch / batch_size, 1. / batch_size)
        fk = self.fk_input and rig.data.pose_position == 'POSE' and not any(
            c.bone in self.moving or c.end in self.moving for c in cfg.colliders)
        if fk and cfg.use_scene_collision:
            fk = not any(obj.type == 'MESH' and obj.collision and obj.collision.use and
                         any(m.type == 'COLLISION' and m.show_viewport for m in obj.modifiers)
                         for obj in self.layer.objects)
        if fk:
            # Interactive timers consume the last evaluated input. The window
            # manager evaluates pending input and the new output together before
            # drawing. Synchronous callers still need their latest edits now.
            if not defer_output:
                self.layer.update()
            bones = rig.evaluated_get(self.layer.depsgraph).pose.bones
            fk = all(len(bones[n].constraints) == (j < len(c.names) - 1)
                     for c in self.chains for j, n in enumerate(c.names))
        if index_in_batch == 0:
            partial = fk
            if local is not None:
                bones = rig.evaluated_get(self.layer.depsgraph).pose.bones
                partial = all((b := bones.get(n)) is not None and not b.is_in_ik_chain
                              and all(c.type in {'COPY_TRANSFORMS', 'COPY_ROTATION', 'COPY_LOCATION', 'STRETCH_TO'}
                                      for c in b.constraints)
                              for n in self.local_consumers)
            self.state["_xbone_fk_rig_uid"] = rig.session_uid if partial else 0
        graph_at_input = local is None and not fk and not base
        if graph_at_input:
            self.state["_xbone_enabled_depth"] = -1
            publish_sample(self.state, self.layer, redraw=False, transform_only=True)
        evaluated = rig.evaluated_get(self.layer.depsgraph)
        fk_matrices = self._fk_sources(evaluated) if fk else None
        world = evaluated.matrix_world.copy()
        inverse = world.to_3x3().inverted_safe()
        bones = evaluated.pose.bones
        if local is None and base is not None and not base:
            for index in self.order:
                if self.depths[index]:
                    break
                base[index] = [bones[n].matrix.copy() for n in self.chains[index].names]
        # Match samples by attachment, never by collection position alone: an
        # edited or replaced collider must start from its own current geometry.
        current_sample = {(c.as_pointer(), c.bone, c.end, c.shape): shape for c in cfg.colliders
                          if (shape := collision.capsule(evaluated, c))}
        end_colliders = list(current_sample.values())
        colliders = end_colliders
        jumped = abs(self.scene.frame_current - self.frame) > 1
        if jumped:
            self.collider_sample.clear()
        prior = [self.collider_sample.get(key, shape) for key, shape in current_sample.items()]
        if prior == colliders:
            prior = None
        if _batch and prior is not None:
            prior, colliders = (collision.interpolate_capsules(prior, colliders, phase[0]),
                                collision.interpolate_capsules(prior, colliders, phase[0] + phase[1]))
        if index_in_batch + 1 == batch_size:
            self.collider_sample = current_sample
        parameters = ([chain.segment_values(c, rig) for chain, c in zip(self.chains, cfg.chains)]
                      if steps or cfg.show_bone_colliders else [])
        if cfg.use_scene_collision and index_in_batch == 0:
            max_radius = max((v[4] for values in parameters for v in values[1:]), default=0.)
            self.scene_contacts.sample_layer(self.layer, self.layer.depsgraph, max(1, steps) * batch_size * frame_dt,
                                             extra_margin=max_radius)
        elif not cfg.use_scene_collision:
            self.scene_contacts.meshes.clear()
        meshes = tuple(self.scene_contacts.meshes.values())
        linear = world.to_3x3()
        scale = linear.to_scale()
        # Only for similarity transforms do world-space link projections agree
        # with the armature-space rotation fit for a single child.
        packed = None
        prior_packed = None
        if (not meshes and native.chain_kernel() and linear.is_orthogonal_axis_vectors
                and min(scale) > EPS and max(scale) - min(scale) < 1e-6 * max(scale)):
            if steps:
                packed = native.pack_capsules(colliders)
                if prior is not None:
                    prior_packed = native.pack_capsules(prior)
            high_rate = fk and all(chain.is_linear for chain in self.chains)
        else:
            high_rate = False
        self.clock.step = STEP / 2 if high_rate else STEP
        self.clock.max_steps = 8 if high_rate else 4
        self.frame = self.scene.frame_current
        depth = 0
        samples = self.state["_xbone_pose_samples_v1"]
        self.overlay_links = []
        signature = (tuple(c.group_id for c in cfg.chains), tuple((g.name, g.lateral_mode) for g in cfg.groups))
        if signature != self.lateral_signature:
            self.lateral_networks = lateral.networks(cfg, self.chains, self.depths, rig.data.bones)
            self.lateral_signature = signature
        pending = {}
        offsets = {}
        stage_changed = True
        attachments = {}
        for index in self.order:
            if self.depths[index] != depth:
                if local is None and stage_changed:
                    self.state["_xbone_enabled_depth"] = depth
                    publish_sample(self.state, self.layer, redraw=False, transform_only=True)
                    bones = rig.evaluated_get(self.layer.depsgraph).pose.bones
                depth = self.depths[index]
            chain, settings = self.chains[index], cfg.chains[index]
            if local is not None:
                relative, mounts = local
                parent_name, parent_pose = mounts[index]
                mount = attachments.get(parent_name, parent_pose)
                matrices = self._local_chain_pose(chain, relative, mount)
            elif base and depth == 0:
                matrices = base[index]
            else:
                matrices = fk_matrices[index] if fk else [bones[n].matrix for n in chain.names]
            pose = [world @ m.translation for m in matrices]
            reach = sum((pose[j] - pose[p]).length for j, p in enumerate(chain.parents[1:], 1))
            parent = self.parent_chains[index]
            if _batch and parent is not None:
                pose = [v + offsets[parent] for v in pose]
            reset = (not chain.positions or jumped or (pose[0] - chain.anchor).length > max(2 * reach, EPS)
                     or (parent in snapped and index not in snapped))
            if reset:
                chain.reset(pose)
                snapped.add(index)
            if _batch:
                # The displayed rig stays at the new external pose between nested
                # evaluations. Bring each attachment back to the same sample time.
                if parent is not None:
                    offsets[index] = offsets[parent]
                elif index not in snapped:
                    remaining = batch_size - index_in_batch
                    offset = (chain.positions[0] - pose[0]) * (1. - 1. / remaining)
                    offsets[index] = offset
                    pose = [v + offset for v in pose]
                else:
                    offsets[index] = Vector()
            owner = parameter_owner(settings, 'gravity')
            gravity = Vector((0, 0, -(owner.gravity if owner.use_custom_gravity else cfg.gravity)))
            snap = index in snapped
            targets = end_colliders if snap else colliders
            packed_targets = packed
            if packed is not None and targets is not colliders:
                packed_targets = native.pack_capsules(targets)
            rear_limit = backward_plane(settings, bones[chain.names[0]], world, mount if local is not None else None)
            pending[index] = ChainInput(chain, matrices, pose, parameters[index] if parameters else None,
                                        gravity, targets, None if snap else prior, packed_targets,
                                        None if snap else prior_packed, axial_limits(settings), rear_limit)
            if index in self.stage_ends:
                check_rest = graph_at_input and depth == 0 and self.depths[self.order[-1]] > 0
                stage_changed = self._solve_stage(pending, (linear, inverse), meshes, phase, frame_dt,
                                                  steps, cfg, depth, samples, check_rest)
                if local is not None and depth < self.depths[self.order[-1]]:
                    for parent_index, item in pending.items():
                        parent_name, parent_pose = mounts[parent_index]
                        solved = self._local_chain_pose(item.chain, relative, attachments.get(parent_name, parent_pose),
                                                        samples, parent_index)
                        attachments.update(zip(item.chain.names, solved))
                pending.clear()
        if index_in_batch + 1 == batch_size:
            self.state["_xbone_enabled_depth"] = depth
            # Only these paths have left the last published graph sample active
            # throughout this batch. Other paths temporarily disable the output
            # or publish an intermediate depth, and must always restore it.
            signature = None
            if local is not None or fk:
                signature = (depth, self.state["_xbone_fk_rig_uid"],
                             tuple((name, tuple(value)) for name, value in samples.items()))
            if signature is None or signature != self.published_pose:
                publish_sample(self.state, self.layer, evaluate=not defer_output, transform_only=True)
            elif self.overlay_links != self.published_links and not bpy.app.background:
                redraw_preview_controls()
            self.published_pose = signature
            self.published_links = self.overlay_links

    def _solve_stage(self, inputs, space, meshes, phase, frame_dt, steps, cfg, depth, samples, check_rest):
        changed = not check_rest
        coupled = set()
        if steps:
            for key, links in self.lateral_networks:
                strength = cfg.groups[key].lateral_stiffness
                if strength > 0 and links.members[0] in inputs:
                    peers = [inputs[i] for i in links.members]
                    advance_lateral(peers, links, strength, space, meshes, phase, frame_dt, steps)
                    coupled.update(links.members)
        for index, s in inputs.items():
            c = s.chain
            if steps and index not in coupled:
                c.advance(s.pose, cfg.chains[index], s.gravity, s.colliders, space, s.values, meshes, phase,
                          s.packed, frame_dt, steps, s.prior, s.prior_packed, s.elastic, s.rear_limit)
            c.anchor = s.pose[0].copy()
            if cfg.show_bone_colliders:
                self.overlay_links.extend((c.positions[p], c.positions[j], s.values[j][4])
                                          for j, p in enumerate(c.parents[1:], 1) if s.values[j][4] > 0)
            for i, (name, _) in zip(c.drivers, c.outputs):
                kids = c.children[i]
                if s.elastic:
                    changed = True
                    src = [s.pose[j] - s.pose[i] for j in kids]
                    dst = [c.positions[j] - c.positions[i] for j in kids]
                    authored = space[0] @ s.matrices[i].to_3x3()
                    basis = space[1] @ elastic_basis(authored, joint_rotation(src, dst), src, dst)
                    head = s.matrices[0].translation + space[1] @ (c.positions[i] - c.positions[0])
                    samples[name] = [float(depth), *(v for row in range(3) for v in (*basis[row], head[row]))]
                else:
                    src = [space[1] @ (s.pose[j] - s.pose[i]) for j in kids]
                    dst = [space[1] @ (c.positions[j] - c.positions[i]) for j in kids]
                    turn = joint_rotation(src, dst)
                    samples[name] = [float(depth), *(turn @ s.matrices[i].to_quaternion())]
                    if not changed:
                        # An identity pose-space rotation on an orthogonal, positive
                        # basis leaves the child's already evaluated attachment intact.
                        basis = s.matrices[i].to_3x3()
                        changed = (turn.x**2 + turn.y**2 + turn.z**2 > 1e-14 or
                                   not basis.is_orthogonal_axis_vectors or basis.determinant() <= EPS)
        return changed

    def close(self):
        if self.wake_timer is not None:
            try:
                bpy.context.window_manager.event_timer_remove(self.wake_timer)
            except (ReferenceError, RuntimeError):
                pass  # Its window may already have closed.
            self.wake_timer = None
        for chain in self.chains:
            for name, con in chain.outputs:
                try:
                    self.rig.pose.bones[name].constraints.remove(con)
                except (ReferenceError, KeyError, RuntimeError):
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
            _session.tick(steps, _session.clock.step, defer_output=not bpy.app.background)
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
        # Application timers keep the solver running during other modal tools.
        # A window timer also gives the event loop a deadline, avoiding its
        # unconditional idle sleep when the next high-rate sample is already due.
        if not bpy.app.background and preview.clock.step < STEP and bpy.context.window:
            preview.wake_timer = bpy.context.window_manager.event_timer_add(
                preview.clock.step, window=bpy.context.window)
        bpy.app.timers.register(advance_timer, first_interval=preview.clock.step)
    except Exception:
        stop_preview()
        raise
    redraw_preview_controls()


@contextmanager
def pause_for_bone_rename(armatures):
    """Rebind the live constraint outputs and particle caches to the final joint names."""
    old = _session
    if old is None or old.rig.data not in armatures:
        yield
        return
    stop_preview()
    try:
        yield
    finally:
        preview = Preview(old.rig, old.scene, old.layer)
        for chain, previous in zip(preview.chains, old.chains, strict=True):
            # Renaming preserves the topology and the rig's chain collection order.
            chain.positions, chain.previous = previous.positions, previous.previous
            chain.anchor, chain.previous_dt = previous.anchor, previous.previous_dt
        start_preview(preview)


@persistent
def before_change(*_):
    global _undo_preview
    _undo_preview = None
    stop_preview()
    collision_view.finish_editor()


@persistent
def before_undo(*_):
    global _undo_preview
    _undo_preview = None
    collision_view.finish_editor()
    if _session:
        # Undo may replace every RNA object. Keep only IDs and solver-owned vectors.
        particles = {(tuple(c.names), tuple(c.parents)): (c.positions, c.previous, c.anchor, c.previous_dt)
                     for c in _session.chains}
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
                    chain.positions, chain.previous, chain.anchor, chain.previous_dt = state
        anim = rig.animation_data
        if not had_anim and anim and not (anim.action or anim.drivers or anim.nla_tracks):
            preview.had_animation_data = False
        start_preview(preview)
    except ValueError:
        # Undo may remove the chain, a joint, or a collider required by the preview.
        return


def adjacent_chain_index(cfg, direction):
    index = cfg.chain_index
    if index >= len(cfg.chains):
        return None
    group = chain_group(cfg.chains[index])
    end = len(cfg.chains) if direction > 0 else -1
    return next((i for i in range(index + direction, end, direction)
                 if chain_group(cfg.chains[i]) == group), None)


class XBD_OT_edit(bpy.types.Operator):
    bl_idname = "xbone.dynamics_edit"
    bl_label = "Edit XBone Dynamics"
    bl_options = {'UNDO', 'INTERNAL'}
    action: EnumProperty(items=[
        ('ENABLE', "Add XBone Dynamics", ""), ('DISABLE', "Remove XBone Dynamics", ""),
        ('CHAIN', "Add Bone Chain", ""), ('REMOVE_CHAIN', "Remove Bone Chain", ""),
        ('CHAIN_UP', "Move Chain Up", ""), ('CHAIN_DOWN', "Move Chain Down", ""),
        ('GROUP', "New Dynamics Group", ""), ('REMOVE_GROUP', "Remove Dynamics Group", ""),
        ('ADD_ROOTS', "Add Selected Roots to Group", ""), ('DETACH', "Unlink Chain from Group", ""),
        ('TERMINAL', "Add Terminal Joint", ""), ('REMOVE_TERMINAL', "Remove Terminal Joint", ""),
        ('COLLIDER', "Add Capsule from Active Joint", ""), ('REMOVE_COLLIDER', "Remove Collider", ""),
        ('AUTO_HEIGHT', "Follow Joint Distance", ""),
        ('ASSIGN_GROUP', "Move Chain to Group", ""),
    ])
    index: IntProperty()
    group_id: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def description(cls, context, properties):
        items = bpy.ops.xbone.dynamics_edit.get_rna_type().properties["action"].enum_items
        return bpy.app.translations.pgettext_tip(items[properties.action].name)

    @classmethod
    def poll(cls, context):
        return bool(is_xbone(context.object) and context.object.is_editable and _session is None
                    and not collision_view.editing())

    def execute(self, context):
        rig = context.object
        cfg = rig.xbone_dynamics
        if self.action in {'ENABLE', 'DISABLE'}:
            cfg.enabled = self.action == 'ENABLE'
        if self.action in {'CHAIN', 'ADD_ROOTS'} or (self.action == 'ENABLE' and not cfg.chains):
            roots = selected_root_bones(rig)
            if roots or self.action == 'ADD_ROOTS':
                count = add_selected_roots(rig, roots, ensure_group=self.action == 'ADD_ROOTS' or len(roots) > 1)
                if not count:
                    self.report({'WARNING'}, "Select roots with child joints outside explicit chain interiors")
                elif count < len(roots):
                    self.report({'INFO'}, rpt_("Assigned {count} roots, skipped {skipped}").format(
                        count=count, skipped=len(roots) - count))
                if not count and self.action != 'ENABLE':
                    return {'CANCELLED'}
            else:
                group = selected_group(cfg)
                chain = cfg.chains.add()
                chain.all_descendants = True
                if group:
                    assign_chain_group(chain, group)
                cfg.chain_index = len(cfg.chains) - 1
                bone = rig.data.bones.active
                if bone:
                    chain.root = bone.name
                    while len(bone.children) == 1:
                        bone = bone.children[0]
                    chain.tip = bone.name
        elif self.action == 'GROUP':
            new_group(cfg, current_chain(context))
        elif self.action == 'REMOVE_GROUP':
            if not 0 <= self.index < len(cfg.groups):
                return {'CANCELLED'}
            key = cfg.groups[self.index].name
            for chain in cfg.chains:
                if chain.group_id == key:
                    detach_chain(chain)
            tree = cfg.groups[self.index].depth_curves
            cfg.groups.remove(self.index)
            if tree and not tree.users and tree.is_editable and tree.get(PROFILE_TAG):
                bpy.data.node_groups.remove(tree)
            cfg.group_index = max(0, min(self.index, len(cfg.groups) - 1))
        elif self.action == 'ASSIGN_GROUP':
            if not 0 <= self.index < len(cfg.chains):
                return {'CANCELLED'}
            group = cfg.groups.get(self.group_id) if self.group_id else None
            chain = cfg.chains[self.index]
            if (self.group_id and group is None) or chain.group_id == self.group_id:
                return {'CANCELLED'}
            assign_chain_group(chain, group)
            if group:
                cfg.group_index = cfg.groups.find(self.group_id)
            cfg.chain_index = self.index
        elif self.action == 'DETACH':
            chain = current_chain(context)
            if not chain or not chain.group_id:
                return {'CANCELLED'}
            detach_chain(chain)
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
            col = cfg.colliders.add()
            bones = rig.data.edit_bones if rig.mode == 'EDIT' else rig.data.bones
            joint = bones.active
            selected = selected_root_bones(rig)
            if selected and joint not in selected:
                joint = selected[0]
            col.shape = 'CAPSULE'
            if joint:
                col.bone = joint.name
                if joint.children:
                    col.end = joint.children[0].name
                frame = collision.attachment(rig, col)
                if frame and frame[2] > EPS:
                    col.radius = max(.0001, frame[2] * .2)
            cfg.show_colliders = True
            cfg.collider_index = len(cfg.colliders) - 1
        elif self.action in {'CHAIN_UP', 'CHAIN_DOWN'}:
            i = cfg.chain_index
            j = adjacent_chain_index(cfg, -1 if self.action == 'CHAIN_UP' else 1)
            if current_chain(context) is None or j is None:
                return {'CANCELLED'}
            cfg.chains.move(i, j)
            cfg.chain_index = j
        elif self.action == 'REMOVE_CHAIN':
            if not 0 <= self.index < len(cfg.chains):
                return {'CANCELLED'}
            chain = cfg.chains[self.index]
            group = chain_group(chain)
            curves = chain.depth_curves
            # Stay among the visible siblings, or select their group when its last child goes.
            neighbor = None
            if cfg.chain_index == self.index:
                neighbor = adjacent_chain_index(cfg, 1)
                if neighbor is None:
                    neighbor = adjacent_chain_index(cfg, -1)
            cfg.chains.remove(self.index)
            if curves and curves.is_editable and not curves.users and curves.get(PROFILE_TAG):
                bpy.data.node_groups.remove(curves)
            if neighbor is not None:
                cfg.chain_index = neighbor - (neighbor > self.index)
            elif group:
                cfg.group_index = cfg.groups.find(group.name)
            else:
                cfg.chain_index = max(0, min(self.index, len(cfg.chains) - 1))
        elif self.action == 'REMOVE_COLLIDER':
            if not 0 <= self.index < len(cfg.colliders):
                return {'CANCELLED'}
            cfg.colliders.remove(self.index)
            cfg.collider_index = max(0, min(self.index, len(cfg.colliders) - 1))
        elif self.action == 'AUTO_HEIGHT':
            if cfg.collider_index >= len(cfg.colliders):
                return {'CANCELLED'}
            col = cfg.colliders[cfg.collider_index]
            if "cylinder_height" in col:
                del col["cylinder_height"]
            redraw_preview_controls()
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
    for_group: BoolProperty(options={'HIDDEN', 'SKIP_SAVE'})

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
        return cfg.enabled and (bool(cfg.groups) or 0 <= cfg.chain_index < len(cfg.chains))

    def execute(self, context):
        cfg = context.object.xbone_dynamics
        chain = active_group(cfg) if self.for_group else current_chain(context)
        if chain is None:
            return {'CANCELLED'}
        if not self.for_group and chain.group_id:
            chain.overrides = chain.overrides | CHAIN_PRESETS[self.preset].keys()
        chain.use_custom_gravity = True
        for name, value in CHAIN_PRESETS[self.preset].items():
            setattr(chain, name, value)
        return {'FINISHED'}


class XBD_OT_chain_override(bpy.types.Operator):
    bl_idname = "xbone.dynamics_chain_override"
    bl_label = "Toggle Chain Override"
    bl_description = "Use a value specific to this chain or inherit it from the dynamics group"
    bl_options = {'UNDO', 'INTERNAL'}
    parameter: EnumProperty(items=CHAIN_FIELDS)

    @classmethod
    def poll(cls, context):
        chain = current_chain(context)
        return bool(chain and chain_group(chain) and context.object.is_editable)

    def execute(self, context):
        chain = current_chain(context)
        field = self.parameter
        if field in chain.overrides:
            chain.overrides = chain.overrides - {field}
        else:
            if not chain.is_property_set(field):
                copy_parameter(chain_group(chain), chain, field)
            chain.overrides = chain.overrides | {field}
        return {'FINISHED'}


class XBD_OT_copy_to_roots(bpy.types.Operator):
    bl_idname = "xbone.dynamics_copy_to_roots"
    bl_label = "Apply to Selected Roots"
    bl_description = "Copy settings from the active chain to other selected roots; shared group values keep following the group"
    bl_options = {'REGISTER', 'UNDO'}
    parameter: EnumProperty(items=(('ALL', "All Chain Parameters", ""), *CHAIN_FIELDS))

    @classmethod
    def poll(cls, context):
        return bool(current_chain(context) and context.object.is_editable and context.object.mode in {'POSE', 'EDIT'})

    def execute(self, context):
        source = current_chain(context)
        names = {b.name for b in selected_root_bones(context.object)}
        targets = [c for c in context.object.xbone_dynamics.chains if c != source and c.root in names]
        if not targets:
            self.report({'WARNING'}, "Select at least one other dynamics root")
            return {'CANCELLED'}
        for field, _, _ in CHAIN_FIELDS:
            if self.parameter not in {'ALL', field}:
                continue
            owner = parameter_owner(source, field)
            for chain in targets:
                if chain.group_id and owner == chain_group(chain):
                    chain.overrides = chain.overrides - {field}
                else:
                    copy_parameter(owner, chain, field)
                    if chain.group_id:
                        chain.overrides = chain.overrides | {field}
        return {'FINISHED'}


def mirrored_joints(rig, state, terminal_joints=(), tip=""):
    from xbone_rigging.guide_symmetry import counterpart

    bones = rig.data.bones
    pairs = {}
    names = dict.fromkeys(state.names, True)
    # An explicit stop or the saved tip can lie beyond the current nested-chain boundary.
    # A dormant tip is optional when mirroring an all-descendants chain.
    endpoints = [(entry.bone, True) for entry in terminal_joints]
    endpoints.append((tip, False))
    for endpoint, required in endpoints:
        bone = bones.get(endpoint) if endpoint else None
        path = []
        while bone and bone.name not in names:
            path.append(bone.name)
            bone = bone.parent
        if bone:
            names.update(dict.fromkeys(reversed(path), required))
    for name, required in names.items():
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
            if not required:
                break
            raise ValueError(f"No unique matching joint on the opposite side for {name}")
        pairs[name] = dst.name
    return pairs


class ChainMirror(NamedTuple):
    source: int
    target: int
    pairs: dict
    simulated: tuple


def plan_chain_mirrors(context, sources):
    rig = context.object
    cfg = rig.xbone_dynamics
    topology = [ChainTopology.from_chain(c) for c in cfg.chains]
    by_root = {entry.root: i for i, entry in enumerate(topology)}
    if len(by_root) != len(topology):
        raise ValueError("Multiple chains use the same root")
    children = {}
    for bone in rig.pose.bones:
        if bone.parent:
            children.setdefault(bone.parent.name, []).append(bone.name)
    handled = set()
    plans = []
    for index in sources:
        src = cfg.chains[index]
        # If both sides belong to the group, the earlier row is the source for that pair.
        if src.root in handled:
            continue
        state = chain_state(rig, src, children=children)
        stops = src.terminal_joints if src.all_descendants else ()
        pairs = mirrored_joints(rig, state, stops, src.tip)
        root = pairs[src.root]
        if root in handled:
            raise ValueError("Multiple chains use the opposite root")
        handled.update((src.root, root))
        mirrored = ChainTopology(root, pairs.get(src.tip, ""), src.all_descendants,
                                 tuple(pairs.get(entry.bone, "") for entry in stops))
        target = by_root.get(root, len(topology))
        if target == len(topology):
            topology.append(mirrored)
        else:
            topology[target] = mirrored
        plans.append(ChainMirror(index, target, pairs, tuple(state.names)))

    # If a nested chain is outside this operation, keep its boundary on the mirrored parent.
    roots = {entry.root for entry in topology}
    for plan in plans:
        entry = topology[plan.target]
        if entry.all_descendants:
            stops = [plan.pairs[name] for name in plan.simulated[1:] if name in by_root
                     and plan.pairs[name] not in roots and plan.pairs[name] not in entry.terminals]
            topology[plan.target] = entry._replace(terminals=(*entry.terminals, *stops))

    # Validate the complete projected rig before writing any collection, curve or pose override.
    states = [topology_state(rig, entry, children=children, roots=roots) for entry in topology]
    for plan in plans:
        if set(states[plan.target].names) != {plan.pairs[name] for name in plan.simulated}:
            raise ValueError(rpt_("The opposite subtree has different branches: %s") % topology[plan.target].root)
    Preview(rig, context.scene, context.view_layer, chain_states=states)
    return plans, topology


def apply_chain_mirrors(rig, plans, topology):
    cfg = rig.xbone_dynamics
    # Appending may relocate RNA collection entries. Resolve indices after the final append.
    for _ in range(len(topology) - len(cfg.chains)):
        cfg.chains.add()
    joint_settings = {}
    for plan in plans:
        src, dst = cfg.chains[plan.source], cfg.chains[plan.target]
        entry = topology[plan.target]
        dst.root, dst.tip, dst.all_descendants = entry.root, entry.tip, entry.all_descendants
        dst.terminal_joints.clear()
        for name in entry.terminals:
            dst.terminal_joints.add().bone = name
        dst.group_id, dst.overrides = src.group_id, src.overrides
        dst.curve_parameter = src.curve_parameter
        for field, _, _ in CHAIN_FIELDS:
            copy_parameter(src, dst, field)
        dst.tuning_joint = plan.pairs.get(src.tuning_joint, "")
        # Adjacent chains can share a joint. Read every source before replacing any pose data.
        for name in plan.simulated:
            bone = rig.pose.bones[name]
            values = {}
            if bone.is_property_set("xbone_dynamics_override"):
                override = bone.xbone_dynamics_override
                values = {field: getattr(override, field) for key, _, _ in PARAMETERS
                          for field in (key, "use_" + key) if override.is_property_set(field)}
            joint_settings[plan.pairs[name]] = values
    for name, values in joint_settings.items():
        bone = rig.pose.bones[name]
        bone.property_unset("xbone_dynamics_override")
        for field, value in values.items():
            setattr(bone.xbone_dynamics_override, field, value)


class XBD_OT_mirror_chain(bpy.types.Operator):
    bl_idname = "xbone.dynamics_mirror_chain"
    bl_label = "Mirror Chain"
    bl_description = "Mirror the selected chain or all chains in the selected group, including joint overrides"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        if not XBD_OT_edit.poll(context) or not context.object.xbone_dynamics.enabled:
            return False
        cfg = context.object.xbone_dynamics
        if selected_item_type(cfg) == 'GROUP':
            group = active_group(cfg)
            return bool(group and any(c.group_id == group.name for c in cfg.chains))
        return current_chain(context) is not None

    def execute(self, context):
        cfg = context.object.xbone_dynamics
        group = active_group(cfg) if selected_item_type(cfg) == 'GROUP' else None
        sources = [i for i, c in enumerate(cfg.chains) if c.group_id == group.name] if group else [cfg.chain_index]
        count = len(cfg.chains)
        try:
            plans, topology = plan_chain_mirrors(context, sources)
        except ValueError as exc:
            self.report({'WARNING'}, rpt_(str(exc)))
            return {'CANCELLED'}
        apply_chain_mirrors(context.object, plans, topology)
        if group:
            self.report({'INFO'}, rpt_("Mirrored chain pairs: %d") % len(plans))
        elif plans[0].target >= count:
            cfg.chain_index = plans[0].target
        else:
            self.report({'INFO'}, rpt_("Updated mirrored chain: %s") % topology[plans[0].target].root)
        return {'FINISHED'}


class XBD_PositionFollowTarget(bpy.types.PropertyGroup):
    weight: FloatProperty(name="Weight", default=1.0, soft_min=0.0, soft_max=1.0,
                          description="Relative contribution, normalized across target bones")


def position_follow_editable(rig):
    editor = collision_view.editing()
    return bool(rig and rig.type == 'ARMATURE' and rig.is_editable and rig.mode in {'POSE', 'OBJECT'}
                and (_session is None or _session.rig != rig) and (editor is None or editor.rig != rig))


def extra_follow_targets(context, rig, owner_name, current):
    existing = {name for name, _ in current}
    existing.add(owner_name)
    average = sum(w for _, w in current) / len(current) if current else 1.
    selected = getattr(context, "selected_pose_bones_from_active_object", None) or ()
    return [(b.name, average or 1.) for b in selected if b.id_data == rig and b.name not in existing]


class XBD_OT_position_follow(bpy.types.Operator):
    """Script entry point retained for previously authored tools"""
    bl_idname = "xbone.add_position_follow"
    bl_label = "Multi-Bone Position Follow"
    bl_description = "Move the anchor by the weighted displacement of target bones relative to its parent"
    bl_options = {'UNDO', 'INTERNAL'}

    owner: StringProperty(name="Anchor Bone", options={'SKIP_SAVE'})
    targets: CollectionProperty(type=XBD_PositionFollowTarget, options={'SKIP_SAVE'})
    # Older scripts pass the two target names as individual operator arguments.
    target_a: StringProperty(name="First Target", options={'HIDDEN', 'SKIP_SAVE'})
    target_b: StringProperty(name="Second Target", options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return position_follow_editable(context.object)

    def execute(self, context):
        rig = context.object
        evaluated = rig.evaluated_get(context.evaluated_depsgraph_get())
        active = rig.data.bones.active
        owner_name = self.owner if self.properties.is_property_set("owner") or not active else active.name
        try:
            if not self.targets and (self.target_a or self.target_b):
                position_follow.bind(rig, evaluated, owner_name, self.target_a, self.target_b)
            else:
                targets = [(row.name, row.weight) for row in self.targets]
                if not targets and not self.properties.is_property_set("owner"):
                    owner = rig.pose.bones.get(owner_name)
                    targets = list(position_follow.target_weights(rig, owner)) if owner else []
                    targets.extend(extra_follow_targets(context, rig, owner_name, targets))
                position_follow.bind_targets(rig, evaluated, owner_name, targets)
        except ValueError as exc:
            self.report({'WARNING'}, rpt_(str(exc)))
            return {'CANCELLED'}
        return {'FINISHED'}


class PositionFollowCardOperator:
    bl_options = {'UNDO', 'INTERNAL'}

    @classmethod
    def poll(cls, context):
        con = getattr(context, "constraint", None)
        owner = getattr(context, "pose_bone", None)
        return bool(owner and con and con.type == 'MULTI_BONE_POSITION_FOLLOW' and position_follow_editable(con.id_data)
                    and owner.constraints.get(con.name) == con)


class XBD_OT_position_follow_add_selected(PositionFollowCardOperator, bpy.types.Operator):
    bl_idname = "constraint.position_follow_add_selected"
    bl_label = "Add Selected Bones"
    bl_description = "Add selected bones of this armature to the constraint"

    @classmethod
    def poll(cls, context):
        if not super().poll(context):
            return False
        con = context.constraint
        current = [(t.subtarget, t.weight) for t in con.targets if t.subtarget]
        return bool(extra_follow_targets(context, con.id_data, context.pose_bone.name, current))

    def execute(self, context):
        con = context.constraint
        rig = con.id_data
        targets = [(t.subtarget, t.weight) for t in con.targets if t.subtarget]
        targets.extend(extra_follow_targets(context, rig, context.pose_bone.name, targets))
        evaluated = rig.evaluated_get(context.evaluated_depsgraph_get())
        try:
            position_follow.bind_targets(rig, evaluated, context.pose_bone.name, targets, constraint=con)
        except ValueError as exc:
            self.report({'WARNING'}, rpt_(str(exc)))
            return {'CANCELLED'}
        return {'FINISHED'}


class XBD_OT_position_follow_rebind(PositionFollowCardOperator, bpy.types.Operator):
    bl_idname = "constraint.position_follow_rebind"
    bl_label = "Bind Current Pose"
    bl_description = "Use the current target positions as the zero-displacement reference"

    @classmethod
    def poll(cls, context):
        return super().poll(context) and any(t.subtarget for t in context.constraint.targets)

    def execute(self, context):
        con = context.constraint
        rig = con.id_data
        evaluated = rig.evaluated_get(context.evaluated_depsgraph_get())
        try:
            position_follow.rebind(rig, evaluated, context.pose_bone, con)
        except ValueError as exc:
            self.report({'WARNING'}, rpt_(str(exc)))
            return {'CANCELLED'}
        return {'FINISHED'}


class XBD_OT_start(bpy.types.Operator):
    bl_idname = "xbone.dynamics_start"
    bl_label = "Start Live Simulation"

    @classmethod
    def poll(cls, context):
        rig = context.object
        return bool(is_xbone(rig) and rig.mode != 'EDIT' and rig.xbone_dynamics.enabled and _session is None
                    and not collision_view.editing())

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


class XBD_MT_add(bpy.types.Menu):
    bl_label = "Add"

    def draw(self, context):
        layout = self.layout
        layout.operator("xbone.dynamics_edit", text="Add Bone Chain", icon='BONE_DATA').action = 'CHAIN'
        layout.operator("xbone.dynamics_edit", text="New Dynamics Group", icon='GROUP_BONE').action = 'GROUP'


class XBD_UL_colliders(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        label = item.bone or iface_("Collider {index}").format(index=index + 1)
        layout.label(text=label, icon='MESH_UVSPHERE' if item.shape == 'SPHERE' else 'MESH_CAPSULE',
                     translate=False)


def draw_parameters(layout, owner, group=None):
    for field, _, _ in CHAIN_FIELDS:
        if field == 'depth_curves':
            continue
        if field in {'max_stretch', 'max_compression'}:
            switch = parameter_owner(owner, 'use_axial_elasticity') if group else owner
            if not switch.use_axial_elasticity:
                continue
        row = layout.row(align=True)
        target = owner
        if group:
            custom = field in owner.overrides
            row.operator("xbone.dynamics_chain_override", text="", depress=custom,
                         icon='CHECKBOX_HLT' if custom else 'CHECKBOX_DEHLT').parameter = field
            row = row.row(align=True)
            row.enabled = custom
            target = owner if custom else group
        if field == 'gravity':
            row.prop(target, "use_custom_gravity")
            if target.use_custom_gravity:
                row.prop(target, field)
        elif field == 'backward_distance':
            row.prop(target, "limit_backward_drift")
            if target.limit_backward_drift:
                row.prop(target, field)
        else:
            row.prop(target, field)


def draw_group_settings(layout, context, group):
    row = layout.row()
    row.enabled = context.object.mode in {'POSE', 'EDIT'}
    row.operator("xbone.dynamics_edit", text="Add Selected Roots to Group", icon='ADD').action = 'ADD_ROOTS'
    layout.operator_menu_enum("xbone.dynamics_chain_preset", "preset", text="Group Presets",
                              icon='PRESET').for_group = True
    layout.operator(XBD_OT_mirror_chain.bl_idname, text="Mirror Group Chains", icon='MOD_MIRROR')
    layout.use_property_split = True
    layout.prop(group, "label")
    layout.prop(group, "lateral_mode")
    if group.lateral_mode != 'NONE':
        layout.prop(group, "lateral_stiffness")
    draw_parameters(layout, group)
    header, body = layout.panel("xbone_group_depth_curves", default_closed=True)
    header.label(text="Depth Curves")
    if body:
        draw_depth_curves(body, group, for_group=True)


class XBD_PT_chains(DynamicsPanel, bpy.types.Panel):
    bl_idname = "PHYSICS_PT_xbone_chains"
    bl_label = "Groups and Bone Chains"
    bl_parent_id = "PHYSICS_PT_xbone_dynamics"

    def draw(self, context):
        layout = self.layout
        rig = context.object
        cfg = rig.xbone_dynamics
        row = layout.row()
        row.template_xbone_dynamics_tree(cfg)
        buttons = row.column(align=True)
        buttons.menu("XBD_MT_add", text="", icon='ADD')
        is_group = selected_item_type(cfg) == 'GROUP'
        group = active_group(cfg) if is_group else None
        chain = current_chain(context)
        remove = buttons.row(align=True)
        remove.enabled = group is not None or chain is not None
        op = remove.operator("xbone.dynamics_edit", text="", icon='REMOVE')
        op.action, op.index = ('REMOVE_GROUP', cfg.group_index) if is_group else ('REMOVE_CHAIN', cfg.chain_index)
        if group:
            draw_group_settings(layout, context, group)
            return
        if chain is None:
            return
        buttons.separator()
        for direction, action, icon in ((-1, 'CHAIN_UP', 'TRIA_UP'), (1, 'CHAIN_DOWN', 'TRIA_DOWN')):
            move = buttons.row(align=True)
            move.enabled = adjacent_chain_index(cfg, direction) is not None
            move.operator("xbone.dynamics_edit", text="", icon=icon).action = action
        layout.operator_menu_enum(XBD_OT_chain_preset.bl_idname, "preset", text="Chain Presets", icon='PRESET')
        layout.operator_menu_enum("xbone.dynamics_copy_to_roots", "parameter", text="Apply to Selected Roots")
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
        group = chain_group(chain)
        if group:
            row = layout.row(align=True)
            row.label(text=group.label, translate=False, icon='GROUP_BONE')
            row.operator("xbone.dynamics_edit", text="Unlink Chain from Group", icon='UNLINKED').action = 'DETACH'
        draw_parameters(layout, chain, group)


def current_chain(context):
    rig = context.object
    if is_xbone(rig):
        cfg = rig.xbone_dynamics
        if selected_item_type(cfg) == 'CHAIN' and 0 <= cfg.chain_index < len(cfg.chains):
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
    for_group: BoolProperty(options={'HIDDEN', 'SKIP_SAVE'})
    action: EnumProperty(items=(('ENABLE', "Enable", ""), ('DISABLE', "Disable", ""),
                                ('UNLINK', "Make Single User", "")))

    @classmethod
    def poll(cls, context):
        rig = context.object
        return bool(is_xbone(rig) and rig.is_editable and (current_chain(context) or active_group(rig.xbone_dynamics)))

    def execute(self, context):
        chain = active_group(context.object.xbone_dynamics) if self.for_group else current_chain(context)
        if chain is None or (not self.for_group and parameter_owner(chain, 'depth_curves') != chain):
            return {'CANCELLED'}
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


def draw_depth_curves(layout, owner, *, for_group=False):
    layout.prop(owner, "curve_parameter")
    tree = owner.depth_curves
    node = tree.nodes.get(owner.curve_parameter) if tree else None
    enabled = node is not None and not node.mute
    op = layout.operator("xbone.dynamics_depth_curve", text="Use Depth Curve", depress=enabled,
                         icon='CHECKBOX_HLT' if enabled else 'CHECKBOX_DEHLT')
    op.action, op.for_group = 'DISABLE' if enabled else 'ENABLE', for_group
    if enabled:
        shared = tree.users > 1 or not tree.is_editable
        if shared:
            op = layout.operator("xbone.dynamics_depth_curve", text="Make Curves Single User", icon='DUPLICATE')
            op.action, op.for_group = 'UNLINK', for_group
        layout.label(text="Root to tip  ·  Multiplier 0–2×")
        col = layout.column()
        col.enabled = not shared
        col.template_curve_mapping(node, "mapping")


class XBD_PT_depth_curves(ChainTuningPanel, bpy.types.Panel):
    bl_idname = "PHYSICS_PT_xbone_depth_curves"
    bl_label = "Depth Curves"

    def draw(self, context):
        chain = current_chain(context)
        layout = self.layout
        owner = parameter_owner(chain, 'depth_curves')
        if chain_group(chain):
            custom = owner == chain
            layout.operator("xbone.dynamics_chain_override", text="Override Group Curves",
                            depress=custom).parameter = 'depth_curves'
            layout = layout.column()
            layout.enabled = custom
        draw_depth_curves(layout, owner)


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

    def draw(self, context):
        layout = self.layout
        rig = context.object
        cfg = rig.xbone_dynamics
        layout.prop(cfg, "use_scene_collision")
        editor = collision_view.editing()
        if editor and editor.rig == rig:
            draft = context.window_manager.xbone_capsule_draft
            layout.prop(draft, "height")
            layout.prop(draft, "radius")
            layout.label(text="Right-click to confirm, Esc to cancel")
            return
        row = layout.row()
        row.template_list("XBD_UL_colliders", "", cfg, "colliders", cfg, "collider_index", rows=2)
        buttons = row.column(align=True)
        buttons.operator("xbone.dynamics_edit", text="", icon='ADD').action = 'COLLIDER'
        remove = buttons.row(align=True)
        remove.enabled = cfg.collider_index < len(cfg.colliders)
        op = remove.operator("xbone.dynamics_edit", text="", icon='REMOVE')
        op.action, op.index = 'REMOVE_COLLIDER', cfg.collider_index
        if cfg.collider_index >= len(cfg.colliders):
            return
        collider = cfg.colliders[cfg.collider_index]
        layout.use_property_split = True
        anchors = layout.column()
        anchors.enabled = _session is None
        anchors.prop(collider, "shape")
        anchors.prop_search(collider, "bone", rig.data, "bones")
        if collider.shape == 'CAPSULE':
            anchors.prop_search(collider, "end", rig.data, "bones")
            row = layout.row(align=True)
            row.prop(collider, "height")
            row.operator("xbone.dynamics_edit", text="", icon='FILE_REFRESH').action = 'AUTO_HEIGHT'
        layout.prop(collider, "radius")
        if collider.shape == 'CAPSULE':
            layout.operator("xbone.dynamics_adjust_capsule", icon='GIZMO')


class XBD_PT_debug(DynamicsPanel, bpy.types.Panel):
    bl_idname = "PHYSICS_PT_xbone_debug"
    bl_label = "Debug"
    bl_parent_id = "PHYSICS_PT_xbone_dynamics"
    bl_order = 10

    def draw(self, context):
        layout = self.layout
        cfg = context.object.xbone_dynamics
        layout.prop(cfg, "show_bone_colliders")
        layout.prop(cfg, "show_colliders")
        if cfg.groups:
            column = layout.column(align=True)
            column.label(text="Show Horizontal Links")
            for group in cfg.groups:
                row = column.row()
                row.enabled = group.lateral_mode != 'NONE'
                row.prop(group, "show_lateral", text=group.label, translate=False)


def header_stop(self, context):
    if _session and context.scene == _session.scene:
        self.layout.operator("xbone.dynamics_stop", icon='PAUSE')


classes = (XBD_JointOverride, XBD_TerminalJoint, XBD_ChainGroup, XBD_Chain, XBD_Collider, XBD_Settings,
           XBD_OT_edit, XBD_OT_chain_preset, XBD_OT_chain_override, XBD_OT_copy_to_roots, XBD_PositionFollowTarget,
           XBD_OT_position_follow, XBD_OT_position_follow_add_selected, XBD_OT_position_follow_rebind,
           XBD_OT_start, XBD_OT_stop,
           XBD_MT_add, XBD_UL_colliders,
           XBD_OT_mirror_chain, XBD_OT_depth_curve, XBD_OT_joint_override, XBD_PT_physics, XBD_PT_chains,
           XBD_PT_depth_curves, XBD_PT_joint_overrides, XBD_PT_colliders, XBD_PT_debug, *collision_view.classes)
handlers = ((bpy.app.handlers.save_pre, before_change), (bpy.app.handlers.load_pre, before_change),
            (bpy.app.handlers.load_post, position_follow.migrate_on_load),
            (bpy.app.handlers.undo_pre, before_undo), (bpy.app.handlers.redo_pre, before_undo),
            (bpy.app.handlers.undo_post, after_undo), (bpy.app.handlers.redo_post, after_undo))


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Object.xbone_dynamics = PointerProperty(type=XBD_Settings)
    bpy.types.PoseBone.xbone_dynamics_override = PointerProperty(type=XBD_JointOverride)
    collision_view.register()
    for callbacks, fn in handlers:
        callbacks.append(fn)
    bpy.types.VIEW3D_HT_header.prepend(header_stop)


def unregister():
    stop_preview()
    collision_view.unregister()
    bpy.types.VIEW3D_HT_header.remove(header_stop)
    for callbacks, fn in handlers:
        callbacks.remove(fn)
    del bpy.types.PoseBone.xbone_dynamics_override
    del bpy.types.Object.xbone_dynamics
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)


if __name__ == "__main__" and not hasattr(bpy.types.Object, "xbone_dynamics"):
    register()
