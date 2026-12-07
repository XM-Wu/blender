# SPDX-License-Identifier: GPL-2.0-or-later
"""Real-time secondary motion preview for XBone joint chains."""

import math
import json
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

from _xblender_live import PreviewClock, indented, publish_sample, redraw_preview_controls
import _xbone_interactive_preview as mesh_player
from _xblender_mesh_collision import SceneContacts
import _xbone_collision as collision
import _xbone_collision_view as collision_view
import _xbone_native as native
import _xbone_lateral as lateral
import _xbone_mesh_proxy as mesh_proxy
import _xbone_position_follow as position_follow
import _xbone_presets as presets
import _xbone_timeline as timeline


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
SWING_AXES = {'X': ('Y', 'Z'), 'Y': ('X', 'Z'), 'Z': ('X', 'Y')}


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


class XBD_ColliderLink(bpy.types.PropertyGroup):
    """The collection key references an attached collider independently of its bone or list index."""
    # Older custom sets could explicitly include a collider omitted by their parent group.
    allow_local_assignment: BoolProperty(options={'HIDDEN'})


def sync_collider_selection(item, context):
    cfg = item.id_data.xbone_dynamics
    if cfg.filter_colliders_by_selection:
        indices = selected_collider_indices(cfg)
        editor = collision_view.editing()
        if (editor and editor.rig == item.id_data and not editor.traversing_history and
                not any(cfg.colliders[i] == editor.collider for i in indices)):
            collision_view.finish_editor()
        if indices and cfg.collider_index not in indices:
            cfg.collider_index = indices[0]
    redraw_colliders(item, context)


def initialize_root_swing(owner, _context):
    if owner.root_swing_mode == 'DIRECTIONAL' and not owner.is_property_set("root_swing_angles"):
        owner.root_swing_angles = (owner.root_angle,) * 4


class _ChainParameters:
    use_custom_colliders: BoolProperty(options={'HIDDEN'})  # Read old .blend assignments on load.
    collider_links: CollectionProperty(type=XBD_ColliderLink)
    excluded_colliders: CollectionProperty(type=XBD_ColliderLink)
    depth_curves: PointerProperty(type=bpy.types.NodeTree, options={'HIDDEN'})
    curve_parameter: EnumProperty(name="Parameter", items=PARAMETERS, options=set())
    use_custom_gravity: BoolProperty(name="Override Gravity", default=False)
    gravity: FloatProperty(name="Gravity Strength", default=9.81, min=0, max=100)
    stiffness: FloatProperty(name="Pose Stiffness", default=24, min=0, max=240)
    bend_stiffness: FloatProperty(name="Bend Stiffness", subtype='FACTOR', default=0.5, min=0, max=1,
                                  description="Resistance to changes in the angle between adjacent segments")
    damping: FloatProperty(name="Damping", default=5, min=0, max=60)
    root_angle: FloatProperty(name="Root Swing Limit", subtype='ANGLE', default=math.radians(65), min=0, max=math.pi)
    root_swing_mode: EnumProperty(name="Root Swing Limit", items=(
        ('UNIFORM', "Uniform Swing", "Use the same root swing angle in every direction"),
        ('DIRECTIONAL', "Directional Swing", "Limit swing toward each side of the rig's primary axis")),
        default='UNIFORM', update=initialize_root_swing)
    root_swing_angles: FloatVectorProperty(name="Directional Swing Angles", size=4, unit='ROTATION',
                                           min=0, max=math.pi, default=(math.radians(65),) * 4)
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
    if collision.CLOTH_CAPSULE in _self.id_data:
        from _xcloth_capsule import sync_shape
        sync_shape(_self.id_data)
    if not bpy.app.background:
        redraw_preview_controls()


def update_separate_radii(col, context):
    if col.separate_radii and "radius_b" not in col:
        col["radius_b"] = col.radius
    redraw_colliders(col, context)


def chain_enabled(chain):
    group = chain_group(chain)
    return chain.enabled and (group is None or group.enabled)


def update_chain_enabled(item, context):
    rig = item.id_data
    old = _session if _session and _session.rig == rig else None
    if old:
        stop_preview()
    cfg = rig.xbone_dynamics
    if cfg.baked_target:
        disabled = set()
        children = bone_children(rig.pose.bones)
        for chain in cfg.chains:
            if not chain_enabled(chain):
                try:
                    state = chain_state(rig, chain, children=children)
                except ValueError:
                    continue
                disabled.update(state.names[i] for i in state.drivers)
        timeline.update_bake_mutes(rig, disabled)
    if old:
        try:
            preview = type(old)(rig, old.scene, old.layer)
            if not isinstance(old, TimelinePreview):
                prior = {tuple(c.names): c for c in old.chains}
                for c in preview.chains:
                    previous = prior.get(tuple(c.names))
                    if previous and previous.parents == c.parents:
                        c.positions, c.previous = previous.positions, previous.previous
                        c.anchor, c.previous_dt = previous.anchor, previous.previous_dt
            start_preview(preview)
        except ValueError as error:
            print("XBone preview stopped:", error)
    sync_collider_selection(item, context)


class XBD_ChainGroup(_ChainParameters, bpy.types.PropertyGroup):
    enabled: BoolProperty(name="Enable Dynamics Group", description="Simulate the enabled chains in this group",
                          default=True, options=set(), update=update_chain_enabled)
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
    enabled: BoolProperty(name="Enable Bone Chain", description="Include this bone chain in dynamics",
                          default=True, options=set(), update=update_chain_enabled)
    group_id: StringProperty(options={'HIDDEN'}, update=update_chain_enabled)
    overrides: EnumProperty(items=[(*item, 1 << i) for i, item in enumerate(CHAIN_FIELDS)],
                            options={'ENUM_FLAG', 'HIDDEN'})
    terminal_joints: CollectionProperty(type=XBD_TerminalJoint, name="Terminal Joints")
    tuning_joint: StringProperty(name="Joint", options=set(),
                                 description="Leave empty to follow the active joint in the viewport")
    all_descendants: BoolProperty(name="Include All Descendants", default=False,
                                  description="Simulate descendant joints, skipping rig controls and mechanism bones")
    root: StringProperty(name="Root Bone")
    tip: StringProperty(name="Tip Bone")


class XBD_Collider(bpy.types.PropertyGroup):
    collider_id: StringProperty(options={'HIDDEN'})
    use_globally: BoolProperty(name="Global", description="Share this collider with all groups and chains",
                               default=True, update=sync_collider_selection)
    bone: StringProperty(name="Attachment Bone", description="Change the attachment while keeping the current world placement",
                         set_transform=collision.rebind_bone, update=redraw_colliders)
    end: StringProperty(name="End Bone", description="Leave empty to use the attachment bone's own tail",
                        update=redraw_colliders)
    shape: EnumProperty(name="Shape", items=(('SPHERE', "Sphere", ""), ('CAPSULE', "Capsule", "")),
                        update=redraw_colliders)
    radius: FloatProperty(name="Radius", subtype='DISTANCE', default=0.15, min=0.0001, update=redraw_colliders)
    fill_color: FloatVectorProperty(name="Fill Color", description="Capsule viewport fill and opacity",
                                    subtype='COLOR_GAMMA', size=4, min=0., max=1.,
                                    default=(.08, .84, .68, .36), update=redraw_colliders)
    separate_radii: BoolProperty(name="Separate End Radii", update=update_separate_radii)
    end_radius: FloatProperty(name="End Radius", subtype='DISTANCE', min=.0001,
                              get=lambda self: self.get("radius_b", self.radius),
                              set=lambda self, v: self.__setitem__("radius_b", v), update=redraw_colliders)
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
    baked_target: PointerProperty(type=bpy.types.Object)
    chains: CollectionProperty(type=XBD_Chain)
    groups: CollectionProperty(type=XBD_ChainGroup)
    active_item_type: EnumProperty(items=(('CHAIN', "Bone Chain", "", 0), ('GROUP', "Group", "", 1)),
                                   default='CHAIN', options={'HIDDEN'}, update=sync_collider_selection)
    group_index: IntProperty(min=0, options=set(), update=select_group)
    colliders: CollectionProperty(type=XBD_Collider)
    use_scene_collision: BoolProperty(name="Scene Collision Meshes", default=True)
    use_mesh_proxies: BoolProperty(
        name="Cache Modifiers Before Armature",
        description="During the live simulation, replace skinned meshes with their modifiers before Armature "
                    "applied, and switch those modifiers off until the simulation stops. The result is unchanged",
        default=True)
    show_bone_colliders: BoolProperty(name="Show Bone Colliders", default=True, update=redraw_colliders)
    show_colliders: BoolProperty(name="Show Attached Colliders", default=True, update=redraw_colliders)
    chain_index: IntProperty(min=0, options=set(), update=select_chain)
    collider_index: IntProperty(min=0, options=set(), update=redraw_colliders)
    filter_colliders_by_selection: BoolProperty(
        name="Filter by Selected Chain or Group",
        description="Show global colliders and those assigned to this group or chain",
        default=True, options=set(), update=sync_collider_selection)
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


def copy_collider_set(source, dest):
    for src, dst in ((source.collider_links, dest.collider_links),
                     (source.excluded_colliders, dest.excluded_colliders)):
        dst.clear()
        for link in src:
            copy = dst.add()
            copy.name, copy.allow_local_assignment = link.name, link.allow_local_assignment


def migrate_collider_sets(cfg):
    owners = (*cfg.groups, *cfg.chains)
    if not any(owner.is_property_set("use_custom_colliders") for owner in owners):
        return
    for col in cfg.colliders:
        if not col.collider_id:
            col.collider_id = uuid.uuid4().hex
    global_ids = {col.collider_id for col in cfg.colliders if col.use_globally}
    for owner in owners:
        if not owner.use_custom_colliders:
            owner.collider_links.clear()
            owner.property_unset("use_custom_colliders")
    group_sets = {g.name: set(g.collider_links.keys()) for g in cfg.groups if g.use_custom_colliders}
    for owner in owners:
        if owner.use_custom_colliders:
            inherited = group_sets.get(getattr(owner, "group_id", ""), global_ids)
            for key in inherited.difference(owner.collider_links.keys()):
                link = owner.excluded_colliders.add()
                link.name = key
                link.allow_local_assignment = isinstance(owner, XBD_ChainGroup)
            owner.property_unset("use_custom_colliders")


@persistent
def migrate_collider_sets_on_load(_unused):
    for rig in bpy.data.objects:
        if is_xbone(rig) and rig.is_property_set("xbone_dynamics"):
            cfg = rig.xbone_dynamics
            migrate_collider_sets(cfg)
            if cfg.filter_colliders_by_selection:
                visible = selected_collider_indices(cfg)
                if visible and cfg.collider_index not in visible:
                    cfg.collider_index = visible[0]


def collider_routes(cfg, chains=None):
    """Resolve collision inputs in catalog order, independently of UI filtering."""
    global_set = {i for i, col in enumerate(cfg.colliders) if col.use_globally}
    catalog = {c.collider_id: i for i, c in enumerate(cfg.colliders) if c.collider_id}

    def indices(links):
        return {catalog[link.name] for link in links if link.name in catalog}

    default_route = tuple(sorted(global_set)), set()
    groups = {}
    for group in cfg.groups:
        excluded = group.excluded_colliders
        active = (global_set | indices(group.collider_links)) - indices(excluded)
        groups[group.name] = tuple(sorted(active)), indices(link for link in excluded if not link.allow_local_assignment)
    routes = []
    for chain in cfg.chains if chains is None else chains:
        inherited, blocked = groups.get(chain.group_id, default_route)
        if chain.collider_links or chain.excluded_colliders:
            active = (set(inherited) | indices(chain.collider_links)) - blocked - indices(chain.excluded_colliders)
            inherited = tuple(sorted(active))
        routes.append(inherited)
    return routes


def selected_collider_owner(cfg):
    if selected_item_type(cfg) == 'GROUP':
        return active_group(cfg)
    if cfg.chain_index < len(cfg.chains):
        return cfg.chains[cfg.chain_index]


def selected_collider_indices(cfg):
    """Keep excluded rows available so the same checkbox can restore them."""
    owner = selected_collider_owner(cfg)
    assigned = set(owner.collider_links.keys()) if owner else set()
    if isinstance(owner, XBD_Chain) and (group := chain_group(owner)):
        assigned.update(group.collider_links.keys())
    return tuple(i for i, col in enumerate(cfg.colliders) if col.use_globally or col.collider_id in assigned)


def collider_excluded_by_group(owner, key):
    group = chain_group(owner) if isinstance(owner, XBD_Chain) else None
    link = group.excluded_colliders.get(key) if group and key else None
    return bool(link and not (link.allow_local_assignment and key in owner.collider_links))


def collider_in_list(cfg, index):
    return (0 <= index < len(cfg.colliders) and
            (not cfg.filter_colliders_by_selection or index in selected_collider_indices(cfg)))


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
    if field == 'root_angle':
        dst.root_swing_mode = src.root_swing_mode
        if src.is_property_set("root_swing_angles"):
            dst.root_swing_angles = src.root_swing_angles
        else:
            dst.property_unset("root_swing_angles")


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


def is_rig_control(rig, bone):
    from xbone_rigging.bone_groups import CONTROL_COLLECTIONS, CONTROL_GATE

    data = getattr(bone, "bone", bone)  # PoseBone, Bone or EditBone.
    if any(c.name in CONTROL_COLLECTIONS or c.name == "Mechanism" or c.get(CONTROL_GATE) for c in data.collections):
        return True
    if data.use_deform:
        return False
    # Non-deforming tips are valid simulation joints. Look for a control widget or a
    # generated controller name when the bone has been moved out of its rig collection.
    pose = rig.pose.bones.get(data.name)
    return bool((pose and pose.custom_shape) or data.name.startswith(("FK.", "IK.", "Pole.", "MCH.", "Display.")))


def bone_children(bones):
    children = {}
    for bone in bones:
        if bone.parent:
            children.setdefault(bone.parent.name, []).append(bone.name)
    return children


def joint_children(rig, bones, children, name, stops=()):
    """The next simulated joints on each branch, in bone order."""
    pending = list(reversed(children.get(name, ())))
    joints = []
    while pending:
        child = pending.pop()
        if not is_rig_control(rig, bones[child]):
            joints.append(child)
        elif child not in stops:
            pending.extend(reversed(children.get(child, ())))
    return joints


def subtree_tip(rig, bones, children, root):
    name = root
    while len(joints := joint_children(rig, bones, children, name)) == 1:
        name = joints[0]
    return name


def capsule_end_bone(rig, joint, selected):
    # An explicitly selected child can disambiguate a joint with several outgoing links.
    selected_names = {b.name for b in selected}
    children = [b for b in joint.children if not is_rig_control(rig, b)]
    chosen = [b for b in children if b.name in selected_names]
    if len(chosen) == 1:
        return chosen[0].name
    if len(children) == 1:
        return children[0].name
    connected = [b for b in children if b.use_connect]
    return connected[0].name if len(connected) == 1 else ""


def initialize_capsule(rig, col, bone_name=""):
    col.shape = 'CAPSULE'
    if not rig:
        return
    bones = rig.data.edit_bones if rig.mode == 'EDIT' else rig.data.bones
    joint = bones.get(bone_name) if bone_name else bones.active
    selected = selected_root_bones(rig)
    if not bone_name and selected and joint not in selected:
        joint = selected[0]
    if joint:
        col.bone = joint.name
        col.end = capsule_end_bone(rig, joint, selected)
        frame = collision.attachment(rig, col)
        if frame and frame[2] > EPS:
            col.radius = max(.0001, frame[2] * .2)


def duplicate_collider(colliders, index):
    dest = colliders.add()
    source = colliders[index]
    for prop in source.bl_rna.properties:
        key = prop.identifier
        if not prop.is_readonly and key not in {'collider_id', 'height', 'end_radius'} and source.is_property_set(key):
            setattr(dest, key, getattr(source, key))
    for key, value in source.items():
        dest[key] = value
    dest.collider_id = uuid.uuid4().hex
    return source, dest


def add_selected_roots(rig, roots, *, ensure_group):
    cfg = rig.xbone_dynamics
    by_root = {chain.root: i for i, chain in enumerate(cfg.chains) if chain.root}
    # An explicit root-to-tip chain keeps ownership of its interior links.
    bones = rig.data.edit_bones if rig.mode == 'EDIT' else rig.data.bones
    children = bone_children(bones)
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
    valid = [b for b in roots if b.name in by_root or
             (b.name not in occupied and joint_children(rig, bones, children, b.name))]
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
            chain.tip = subtree_tip(rig, bones, children, bone.name)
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
        children = bone_children(bones)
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
            stack.extend((child, index) for child in reversed(joint_children(rig, bones, children, name, roots)))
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
    swing_owner = parameter_owner(cfg, 'root_angle')
    root, tip = swing_owner.root_angle, value('tip_angle')
    directional = tuple(swing_owner.root_swing_angles) if swing_owner.root_swing_mode == 'DIRECTIONAL' else ()
    stiffness, taper = value('stiffness'), value('tip_stiffness')
    bend, damping, radius = value('bend_stiffness'), value('damping'), value('radius')
    values = {}
    for x in set(depths):
        v = [stiffness * (1 + x * (taper - 1)), bend, damping, root + x * (tip - root), radius]
        swing_factor = 1.
        for i, mapping in mappings:
            factor = max(0., min(2., mapping.evaluate(mapping.curves[0], x)))
            v[i] *= factor
            if i == 3:
                swing_factor = factor
        v[1] = min(1., v[1])
        v[3] = min(math.pi, v[3])
        if directional:
            angles = tuple(min(math.pi, (a + x * (tip - a)) * swing_factor) for a in directional)
            v[3] = angles[0] if min(angles) == max(angles) else angles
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
    if isinstance(limit, DirectionalSwing):
        return limit.project(direction, axis)
    angle = axis.angle(direction, 0.0)
    if angle <= limit:
        return direction
    rotation = axis.rotation_difference(direction)
    return Quaternion(rotation.axis, limit) @ axis


class DirectionalSwing(NamedTuple):
    u: Vector
    v: Vector
    angles: tuple

    @classmethod
    def from_bone(cls, axis, basis, angles, primary):
        aim = basis.col["XYZ".index(primary)].normalized()
        if not aim.length_squared or not axis.length_squared:
            return 0.
        first, second = (basis.col["XYZ".index(a)] for a in SWING_AXES[primary])
        u = first - aim * first.dot(aim)
        u = u.normalized() if u.length > EPS else aim.orthogonal().normalized()
        v = aim.cross(u)
        if v.dot(second) < 0:
            v.negate()
        # Mirrored chains can extend along the negative primary axis. Carry both
        # signed transverse directions to the outgoing link without a 180-degree flip.
        turn = (-aim if aim.dot(axis) < 0 else aim).rotation_difference(axis)
        return cls(turn @ u, turn @ v, angles)

    def project(self, direction, axis):
        # Express swing as an angular displacement in the tangent plane. Each
        # quadrant is an ellipse with its own two radii, including zero-width axes.
        x, z = direction.dot(self.u), direction.dot(self.v)
        radial = math.hypot(x, z)
        dot = direction.dot(axis)
        if radial <= EPS:
            if dot >= 0:
                return direction
            # At 180 degrees the azimuth is undefined. Choose the widest allowed arc.
            i = max(range(4), key=self.angles.__getitem__)
            tangent = (self.u, -self.u, self.v, -self.v)[i]
            return axis * math.cos(self.angles[i]) + tangent * math.sin(self.angles[i])
        angle = math.atan2(radial, dot)
        x, z = x * angle / radial, z * angle / radial
        lx = self.angles[0 if x >= 0 else 1]
        lz = self.angles[2 if z >= 0 else 3]
        clipped = (not lx and x != 0.) or (not lz and z != 0.)
        if not lx:
            x = 0.
        if not lz:
            z = 0.
        scale = math.hypot(x / lx if lx else 0., z / lz if lz else 0.)
        if scale <= 1. and not clipped:
            return direction
        if scale > 1.:
            x, z = x / scale, z / scale
        angle = math.hypot(x, z)
        if angle <= EPS:
            return axis.copy()
        return axis * math.cos(angle) + (self.u * x + self.v * z) * (math.sin(angle) / angle)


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
        for shape in colliders:
            c, d, radius = shape[:3]
            if shape[-1] != radius:
                t, normal, depth = collision.tapered_contact(direction * length, parent - c, d - c,
                                                            radius + bone_radius, shape[-1] - radius)
            else:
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


def uniform_swing(values):
    return all(not isinstance(v[3], tuple) for v in values[1:])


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
                elastic=None, rear_limit=None, matrices=None):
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
        if (packed_capsules is not None and not meshes and rear_limit is None and uniform_swing(values) and
                (self.is_linear or (not elastic
                                    and not gravity.x and not gravity.y and native.fork_kernel()))):
            if previous_packed is None and previous_colliders is not None:
                previous_packed = native.pack_capsules(previous_colliders)
            native.advance(self, pose, values, packed_capsules, gravity.z, substeps, passes, dt, repeats,
                           packed_capsules if previous_packed is None else previous_packed, elastic)
            return
        for _ in self.constraint_sweeps(pose, rest, lengths, gravity, values, colliders, previous_colliders,
                                        space, meshes, phase, dt, substeps, passes, repeats, elastic, rear_limit,
                                        matrices, cfg.id_data.data.xbone_primary_axis):
            pass

    def constraint_sweeps(self, pose, rest, lengths, gravity, values, colliders, previous_colliders,
                          space, meshes, phase, dt, substeps, passes, repeats, elastic=None, rear_limit=None,
                          matrices=None, primary='X'):
        axes = [v.normalized() for v in rest]
        normals = [axes[p].cross(axes[j]) for j, p in enumerate(self.parents)]
        angles = [math.atan2(normals[j].length, axes[p].dot(axes[j])) for j, p in enumerate(self.parents)]
        relaxation = [0.] + [1 - (1 - v[1]) ** (dt / (STEP * passes)) for v in values[1:]]
        limits = [0.] + [v[3] for v in values[1:]]
        for j, limit in enumerate(limits):
            if isinstance(limit, tuple):
                basis = matrices[self.parents[j]].to_3x3() if matrices else Matrix.Identity(3)
                limits[j] = DirectionalSwing.from_bone(axes[j], space[0] @ basis if space else basis, limit, primary)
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
                            if isinstance(limits[j], DirectionalSwing):
                                direction = edge.normalized()
                                if (limits[j].project(direction, axes[j]) - direction).length_squared > 1e-10:
                                    return False
                            elif axes[j].angle(edge, 0.) > limits[j] + 1e-5:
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


def advance_lateral(inputs, links, strength, space, meshes, phase, frame_dt, steps, primary='X'):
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
            all(s.rear_limit is None and uniform_swing(s.values) and s.chain.is_linear and s.packed is first.packed and
                s.prior_packed is first.prior_packed for s in inputs)):
        native.advance_lateral(inputs, links.edges, targets, factor, substeps, passes, dt, steps)
        return
    vectors = [Vector(row) for row in targets]
    distances = [v.length for v in vectors]
    solvers = [s.chain.constraint_sweeps(s.pose, edges, sizes, s.gravity, s.values, s.colliders,
                                         s.prior, space, meshes, phase, dt, substeps, passes, steps,
                                         s.elastic, s.rear_limit, s.matrices, primary)
               for s, edges, sizes in zip(inputs, rest, lengths)]
    for _ in range(steps * substeps):
        for sweep in range(passes):
            predicted = [next(solver) for solver in solvers]
            lateral.project(predicted, links, vectors, distances, factor, sweep % 2)
    for solver in solvers:
        next(solver, None)  # Finish collision fitting and commit the last substep.


class Preview:
    def __init__(self, rig, scene, layer, *, chain_states=None, fixed_rig=False):
        self.rig = rig
        self.state = None
        self.published_pose = None
        self.published_links = []
        self.wake_timer = None
        self.mesh_proxies = None
        self.had_animation_data = rig.animation_data is not None
        self.layer = layer
        self.scene_contacts = SceneContacts(rig, 1.)
        self.collider_sample = {}
        self.scene = scene
        self.clock = PreviewClock(STEP, 4)
        self.frame = self.scene.frame_current
        cfg = rig.xbone_dynamics
        baked = cfg.baked_target
        self.bake_driver_paths = {con.path_from_id("influence") for _, con in timeline.constraints(rig, baked)}
        if not cfg.chains:
            raise ValueError("Add a bone chain before starting the simulation")
        self.chain_settings = [c for c in cfg.chains if chain_states is not None or chain_enabled(c)]
        if chain_states is None:
            children = bone_children(rig.pose.bones)
            chain_states = [chain_state(rig, chain, children=children) for chain in self.chain_settings]
        self.chains = chain_states
        # Group independent chains in one evaluation pass, regardless of list order.
        moving, depths, self.parent_chains = lateral.dependencies(self.chains, rig.pose.bones)
        depths, self.has_follow_dependency = position_follow.simulation_depths(
            self.chains, rig.pose.bones, moving, self.parent_chains, depths)
        self.depths = depths
        # Only complete, unconstrained FK twigs can reconstruct the authored
        # pose while their displayed rotations remain applied.
        parents = {b.parent.name for b in rig.pose.bones if b.parent}
        # A simulated link can span an animated control. Such links need the evaluated
        # joint matrices, since the FK shortcuts compose only the simulated bones.
        self.direct_links = all(rig.pose.bones[c.names[j]].parent.name == c.names[p]
                                for c in self.chains for j, p in enumerate(c.parents) if p >= 0)
        self.fk_input = (self.direct_links and not any(depths) and all(c.is_linear and rig.pose.bones[c.names[0]].parent
                         and c.names[-1] not in parents for c in self.chains))
        if self.fk_input:
            self.fk_input = all(len(rig.pose.bones[n].children) == 1 and
                                not any(not (baked and con.type == 'COPY_TRANSFORMS' and con.target == baked)
                                        for con in rig.pose.bones[n].constraints)
                                for c in self.chains for n in c.names[:-1])
        self.moving = moving
        self.fk_signature = None
        # The detached player owns an immutable rig snapshot. Its channel paths
        # and rest transforms can be reused; pose channels and constraints remain animated.
        self.local_rest = {} if fixed_rig else None
        self.local_driver_checks = {} if fixed_rig else None
        self.local_plan = None
        self.direct_samples = {}
        self.static_constraints = (fixed_rig and not rig.data.animation_data and
                                   not any(c.type in {'IK', 'SPLINE_IK'} for b in rig.pose.bones for c in b.constraints))
        self.partial_publication = None
        self.order = sorted(range(len(depths)), key=depths.__getitem__)
        self.stage_ends = {index for i, index in enumerate(self.order)
                           if i + 1 == len(self.order) or depths[index] != depths[self.order[i + 1]]}
        self.lateral_signature = None
        self.lateral_networks = []
        for index in set().union(*collider_routes(cfg, self.chain_settings)):
            col = cfg.colliders[index]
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

    def _local_pose_inputs(self, evaluated, *, installed=True):
        """Read FK channels whose local transform is independent of the preview output."""
        bones = evaluated.pose.bones
        if installed and self.local_plan:
            channels, parents = self.local_plan
            relative = {name: rest @ bones[source].matrix_basis for name, source, rest in channels}
            mounts = [(name, bones[name].matrix.copy()) for name in parents]
            if (all(self._rigid_basis(mat) for mat in relative.values()) and
                    all(parent is not None or self._rigid_basis(mat)
                        for parent, (_, mat) in zip(self.parent_chains, mounts))):
                return relative, mounts
            return None
        relative = {}
        mounts = []
        controls = set()
        channels = []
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
                constraints = [con for con in b.constraints if not con.mute]
                if installed and name in self.moving:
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
                rest = self.local_rest.get(name) if self.local_rest is not None else None
                if rest is None:
                    rest = b.parent.bone.matrix_local.inverted_safe() @ b.bone.matrix_local
                    if self.local_rest is not None:
                        self.local_rest[name] = rest
                matrix = rest @ source.matrix_basis
                if not self._rigid_basis(matrix):
                    return None
                relative[name] = matrix
                channels.append((name, source.name, rest))
        # A driven channel can depend on another chain's solved pose at this depth.
        anim = evaluated.animation_data
        if anim and anim.drivers:
            key = frozenset(controls) if self.local_driver_checks is not None else None
            driven = self.local_driver_checks.get(key) if key is not None else None
            if driven is None:
                paths = tuple(bones[n].path_from_id() for n in controls)
                driven = any(fc.data_path not in self.bake_driver_paths and fc.data_path.startswith(paths)
                             for fc in anim.drivers)
                if key is not None:
                    self.local_driver_checks[key] = driven
            if driven:
                return None
        if installed and self.static_constraints:
            # The clone's constraints do not change topology except when the
            # manual-input adapter adds/removes an offset. Animated constraints
            # still require full validation; only cache their plan if static.
            safe = not anim or not anim.nla_tracks
            if safe and anim and anim.action and anim.action_slot:
                prefixes = tuple(bones[n].path_from_id() + ".constraints[" for n in controls)
                safe = not any(fc.data_path.startswith(prefixes) for layer in anim.action.layers
                               for strip in layer.strips if (bag := strip.channelbag(anim.action_slot))
                               for fc in bag.fcurves)
            if safe:
                self.local_plan = channels, [name for name, _ in mounts]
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

    def tick(self, steps, frame_dt=STEP, *, defer_output=False, _batch=None,
             authored_input=False, continuous=False, fixed_sample=None, editor_input=None, publish=True):
        if not self.chains:
            return
        rig = self.rig
        if rig.mode == 'EDIT' or self.layer.objects.get(rig.name) != rig:
            raise ValueError("The armature is no longer available for preview")
        cfg = rig.xbone_dynamics
        index_in_batch, batch_size, snapped, base, local, sampled_input = _batch or (
            0, 1, set(), None, None, authored_input)
        routes = collider_routes(cfg, self.chain_settings)
        # Intermediate samples only feed bone reads; scene contacts need deformed surfaces.
        pose_only = rig.session_uid if publish and not cfg.use_scene_collision else 0
        active_cols = {i:cfg.colliders[i] for i in sorted(set().union(*routes))}
        reuse = fixed_sample is not None and bool(fixed_sample) and not sampled_input and _batch is None
        if reuse:
            local, base, current_sample, keys, partial, parameters, world = fixed_sample
            sampled_input = True
        elif editor_input is not None:
            local = editor_input[1]
        elif (_batch is None and self.direct_links and self.depths[self.order[-1]] and not self.has_follow_dependency
                and rig.data.pose_position == 'POSE'
                and not cfg.use_scene_collision
                and not any(axial_limits(c) for c in self.chain_settings)):
            if active_cols and not sampled_input:
                # A collider can follow a solved bone indirectly through constraints.
                # Sample its authored pose once, then keep that graph active while
                # the local FK solve advances every depth and interpolates contacts.
                self.state["_xbone_enabled_depth"] = -1
                publish_sample(self.state, self.layer, redraw=False, transform_only=True, pose_only=pose_only)
                sampled_input = True
            elif not sampled_input and not defer_output:
                self.layer.update()
            local = self._local_pose_inputs(rig.evaluated_get(self.layer.depsgraph))
        if steps > 1 and self.depths[self.order[-1]]:
            snapped = set()
            # Reuse the evaluated root matrices when the graph has supplied an
            # authored input. The staged collision fallback still resets the
            # graph on every substep to read the collider attachments.
            base = {} if (sampled_input and local is not None or
                          not active_cols and not cfg.use_scene_collision) else None
            for i in range(steps):
                self.tick(1, frame_dt, _batch=(i, steps, snapped, base, local, sampled_input and i == 0),
                          defer_output=defer_output, continuous=continuous)
            return
        phase = (index_in_batch / batch_size, 1. / batch_size)
        fk = publish and self.fk_input and rig.data.pose_position == 'POSE' and not any(
            c.bone in self.moving or c.end in self.moving for c in active_cols.values())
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
            fk = all(sum(not con.mute for con in bones[n].constraints) == (j < len(c.names) - 1)
                     for c in self.chains for j, n in enumerate(c.names))
        if index_in_batch == 0 and not reuse:
            partial = fk
            if local is not None and publish:
                if self.partial_publication is None:
                    bones = rig.evaluated_get(self.layer.depsgraph).pose.bones
                    partial = all((b := bones.get(n)) is not None and not b.is_in_ik_chain
                                  and all(c.type in {'COPY_TRANSFORMS', 'COPY_ROTATION', 'COPY_LOCATION', 'STRETCH_TO'}
                                          for c in b.constraints)
                                  for n in self.local_consumers)
                    if self.static_constraints:
                        self.partial_publication = partial
                else:
                    partial = self.partial_publication
            if publish:
                self.state["_xbone_fk_rig_uid"] = rig.session_uid if partial else 0
        graph_at_input = local is None and not fk and not base
        if graph_at_input and not sampled_input:
            self.state["_xbone_enabled_depth"] = -1
            publish_sample(self.state, self.layer, redraw=False, transform_only=True, pose_only=pose_only)
        evaluated = editor_input[0] if editor_input is not None else rig.evaluated_get(self.layer.depsgraph)
        fk_matrices = self._fk_sources(evaluated) if fk else None
        if not reuse:
            world = evaluated.matrix_world.copy()
        inverse = world.to_3x3().inverted_safe()
        bones = evaluated.pose.bones
        capture = (fixed_sample is not None and not fixed_sample and sampled_input and _batch is None and
                   not cfg.use_scene_collision and (local is not None or max(self.depths) == 0))
        if capture:
            base = {}
        if (graph_at_input or sampled_input) and base is not None and not base:
            for index in self.order:
                if self.depths[index]:
                    break
                base[index] = [bones[n].matrix.copy() for n in self.chains[index].names]
        # Match samples by attachment, never by collection position alone: an
        # edited or replaced collider must start from its own current geometry.
        if not reuse:
            current_sample = {}
            keys = {}
            for i, col in active_cols.items():
                shape = collision.capsule(evaluated, col)
                if shape:
                    key = (col.as_pointer(), col.bone, col.end, col.shape)
                    keys[i] = key
                    current_sample[key] = shape
        jumped = not continuous and abs(self.scene.frame_current - self.frame) > 1
        if jumped:
            self.collider_sample.clear()
        previous_sample = self.collider_sample
        if index_in_batch + 1 == batch_size:
            self.collider_sample = current_sample
        if not reuse:
            parameters = ([chain.segment_values(c, rig) for chain, c in zip(self.chains, self.chain_settings)]
                          if steps or cfg.show_bone_colliders or capture else [])
        if capture:
            fixed_sample.extend((local, base, current_sample, keys, partial, parameters, world))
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
        can_pack = (not meshes and native.chain_kernel() and linear.is_orthogonal_axis_vectors
                    and min(scale) > EPS and max(scale) - min(scale) < 1e-6 * max(scale))
        high_rate = can_pack and fk and all(chain.is_linear for chain in self.chains)
        self.clock.step = STEP / 2 if high_rate else STEP
        self.clock.max_steps = 8 if high_rate else 4
        self.frame = self.scene.frame_current
        depth = 0
        samples = self.state["_xbone_pose_samples_v1"] if publish else self.direct_samples
        self.overlay_links = []
        signature = (tuple(c.group_id for c in self.chain_settings), tuple((g.name, g.lateral_mode) for g in cfg.groups))
        if signature != self.lateral_signature:
            self.lateral_networks = lateral.networks(cfg, self.chains, self.depths, rig.data.bones, self.chain_settings)
            self.lateral_signature = signature
        pending = {}
        offsets = {}
        stage_changed = True
        attachments = {}
        contacts_by_set = {}
        for index in self.order:
            if self.depths[index] != depth:
                if local is None and stage_changed:
                    self.state["_xbone_enabled_depth"] = depth
                    publish_sample(self.state, self.layer, redraw=False, transform_only=True, pose_only=pose_only)
                    bones = rig.evaluated_get(self.layer.depsgraph).pose.bones
                depth = self.depths[index]
            chain, settings = self.chains[index], self.chain_settings[index]
            if local is not None:
                relative, mounts = local
                parent_name, parent_pose = mounts[index]
                mount = attachments.get(parent_name, parent_pose)
                if depth == 0 and (sampled_input or base):
                    matrices = base[index] if base else [bones[n].matrix for n in chain.names]
                else:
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
            route = routes[index]
            if (route, snap) not in contacts_by_set:
                subset = [keys[i] for i in route if i in keys]
                targets = [current_sample[k] for k in subset]
                prior = None if snap else [previous_sample.get(k, current_sample[k]) for k in subset]
                if prior == targets:
                    prior = None
                if _batch and prior is not None:
                    prior, targets = (collision.interpolate_capsules(prior, targets, phase[0]),
                                      collision.interpolate_capsules(prior, targets, phase[0] + phase[1]))
                packed = native.pack_capsules(targets) if steps and can_pack else None
                prior_packed = native.pack_capsules(prior) if packed is not None and prior is not None else None
                contacts_by_set[route, snap] = targets, prior, packed, prior_packed
            rear_limit = backward_plane(settings, bones[chain.names[0]], world, mount if local is not None else None)
            pending[index] = ChainInput(chain, matrices, pose, parameters[index] if parameters else None,
                                        gravity, *contacts_by_set[route, snap], axial_limits(settings), rear_limit)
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
        if index_in_batch + 1 == batch_size and publish:
            self.state["_xbone_enabled_depth"] = depth
            # Reading authored collider attachments disables the last published
            # pose, so even an identical final sample must be published again.
            signature = None
            if (local is not None and not active_cols) or fk:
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
                    advance_lateral(peers, links, strength, space, meshes, phase, frame_dt, steps,
                                    self.rig.data.xbone_primary_axis)
                    coupled.update(links.members)
        for index, s in inputs.items():
            c = s.chain
            if steps and index not in coupled:
                c.advance(s.pose, self.chain_settings[index], s.gravity, s.colliders, space, s.values, meshes, phase,
                          s.packed, frame_dt, steps, s.prior, s.prior_packed, s.elastic, s.rear_limit, s.matrices)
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
        if self.mesh_proxies:
            self.mesh_proxies.restore()
            self.mesh_proxies = None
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
        if _session.mesh_proxies:
            _session.mesh_proxies.release_interacted()
        if steps:
            _session.tick(steps, _session.clock.step, defer_output=not bpy.app.background)
        return delay
    except Exception:
        traceback.print_exc()
        stop_preview(from_timer=True)
        return None


def frame_range(scene):
    if scene.use_preview_range:
        return scene.frame_preview_start, scene.frame_preview_end
    return scene.frame_start, scene.frame_end


# Most frames one late playback callback simulates. Beyond this the motion slows
# down instead of stalling playback.
PLAYBACK_CATCH_UP_FRAMES = 4


def animation_playing():
    wm = bpy.context.window_manager
    return bool(wm and any(w.screen and w.screen.is_animation_playing for w in wm.windows))


class TimelinePreview(Preview):
    """Advance by scene time, replaying skipped input poses in chronological order."""

    def __init__(self, rig, scene, layer):
        super().__init__(rig, scene, layer)
        self.last_frame = None
        self.timing = None
        self.seeking = False

    def seek(self, target):
        if not self.chains:
            self.last_frame = target
            return
        if self.seeking:
            return
        scene = self.scene
        first = min(frame_range(scene)[0], target)
        fps = scene.render.fps / scene.render.fps_base
        reset = self.timing != (first, fps) or self.last_frame is None or target < self.last_frame
        if target == self.last_frame and not reset:
            return
        self.seeking = True
        try:
            if reset:
                self.timing = first, fps
                if scene.frame_current != first or scene.frame_subframe:
                    scene.frame_set(first)
                self.state["_xbone_enabled_depth"] = -1
                publish_sample(self.state, self.layer, redraw=False, transform_only=True,
                               pose_only=0 if self.rig.xbone_dynamics.use_scene_collision else self.rig.session_uid)
                self.published_pose = None
                self.collider_sample.clear()
                self.scene_contacts.meshes.clear()
                for chain in self.chains:
                    chain.positions.clear()
                self.tick(0)
                self.last_frame = first
            steps = max(1, math.ceil(1. / (fps * self.clock.step) - 1.e-9))
            skipped = target - self.last_frame - 1
            if skipped > 0 and animation_playing():
                # Playback dropped frames because the previous one ran late. Replaying
                # each one re-evaluates the whole scene and only makes the next frame
                # later. Advance from the current input instead, interpolating the
                # root across the gap, and bound the catch-up work.
                frames = min(skipped + 1, PLAYBACK_CATCH_UP_FRAMES)
                if scene.frame_current != target:
                    scene.frame_set(target)
                self.tick(steps * frames, 1. / (fps * steps), continuous=True)
                self.last_frame = target
                return
            for frame in range(self.last_frame + 1, target + 1):
                if scene.frame_current != frame:
                    scene.frame_set(frame)
                self.tick(steps, 1. / (fps * steps))
                self.last_frame = frame
        finally:
            self.seeking = False


@persistent
def timeline_frame(scene, depsgraph=None):
    p = _session
    if p and p.mesh_proxies and p.mesh_proxies.time_dependent and scene == p.scene:
        # A keyframed object read by a baked modifier may have moved.
        try:
            p.mesh_proxies.refresh()
        except Exception:
            traceback.print_exc()
            stop_preview()
            return
    if not isinstance(p, TimelinePreview) or p.seeking or scene != p.scene:
        return
    if depsgraph and (depsgraph.mode != 'VIEWPORT' or depsgraph.view_layer != p.layer):
        return
    try:
        p.seek(scene.frame_current)
    except Exception:
        traceback.print_exc()
        stop_preview()


def stop_preview(*, from_timer=False):
    global _session
    preview, _session = _session, None
    if preview:
        if not from_timer and bpy.app.timers.is_registered(advance_timer):
            bpy.app.timers.unregister(advance_timer)
        try:
            preview.close()
        finally:
            timeline.restore_bake(preview)
            redraw_preview_controls()


def start_preview(preview):
    global _session
    _session = preview
    try:
        timeline.suspend_bake(preview)
        preview.install()
        if isinstance(preview, TimelinePreview):
            preview.seek(preview.scene.frame_current)
            redraw_preview_controls()
            return
        if preview.rig.xbone_dynamics.use_mesh_proxies:
            # The timeline is paused: skinned meshes need only their pose-dependent modifiers.
            preview.mesh_proxies = mesh_proxy.MeshProxies(preview.rig, preview.layer)
            preview.mesh_proxies.install()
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
        preview = type(old)(old.rig, old.scene, old.layer)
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
    editor = collision_view.editing()
    if editor and not editor.traversing_history:
        collision_view.finish_editor(checkpoint=False)
    if _session:
        # Undo may replace every RNA object. Keep only IDs and solver-owned vectors.
        particles = {(tuple(c.names), tuple(c.parents)): (c.positions, c.previous, c.anchor, c.previous_dt)
                     for c in _session.chains}
        _undo_preview = (_session.rig.session_uid, _session.scene.session_uid, _session.layer.name,
                         _session.frame, particles, _session.had_animation_data, type(_session))
        stop_preview()


@persistent
def restore_mesh_proxies_on_load(_unused):
    # An autosave written during a live simulation holds the proxies.
    mesh_proxy.restore_all()


def clean_restored_targets():
    # Undo snapshots taken while interacting with the rig can retain preview IDs.
    mesh_proxy.restore_all()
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
    rig_uid, scene_uid, layer_name, frame, particles, had_anim, preview_type = saved
    scene = next((s for s in bpy.data.scenes if s.session_uid == scene_uid), None)
    layer = scene.view_layers.get(layer_name) if scene else None
    rig = next((o for o in layer.objects if o.session_uid == rig_uid), None) if layer else None
    if not is_xbone(rig) or rig.mode == 'EDIT' or not rig.xbone_dynamics.enabled:
        return
    try:
        preview = preview_type(rig, scene, layer)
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
        ('ALIGN_CAPSULE', "Fit to Attachment Bone", "Place the capsule from the bone's head to its tail and keep its radius"),
        ('SCOPED_COLLIDER', "Add Dedicated Collider", "Create a collider for the selected group or chain"),
        ('TOGGLE_COLLIDER', "Exclude Collider", "Toggle exclusion for the selected group or chain"),
        ('DUPLICATE_COLLIDER', "Duplicate Collider", "Copy the selected collider and its group and chain assignments"),
    ])
    index: IntProperty()
    group_id: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def description(cls, context, properties):
        items = bpy.ops.xbone.dynamics_edit.get_rna_type().properties["action"].enum_items
        item = items[properties.action]
        return bpy.app.translations.pgettext_tip(item.description or item.name)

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
                    bones = rig.data.bones
                    chain.tip = subtree_tip(rig, bones, bone_children(bones), bone.name)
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
        elif self.action in {'COLLIDER', 'SCOPED_COLLIDER', 'TOGGLE_COLLIDER'}:
            owner = selected_collider_owner(cfg)
            if self.action != 'COLLIDER' and not owner:
                return {'CANCELLED'}
            if self.action == 'TOGGLE_COLLIDER':
                if self.index not in selected_collider_indices(cfg):
                    return {'CANCELLED'}
                col = cfg.colliders[self.index]
                if not col.collider_id:
                    col.collider_id = uuid.uuid4().hex
                index = owner.excluded_colliders.find(col.collider_id)
                if index < 0:
                    owner.excluded_colliders.add().name = col.collider_id
                else:
                    owner.excluded_colliders.remove(index)
                sync_collider_selection(cfg, context)
                return {'FINISHED'}
            col = cfg.colliders.add()
            col.collider_id = uuid.uuid4().hex
            if owner:
                col.use_globally = False
                owner.collider_links.add().name = col.collider_id
            initialize_capsule(rig, col)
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
        elif self.action == 'DUPLICATE_COLLIDER':
            index = cfg.collider_index
            if not collider_in_list(cfg, index):
                return {'CANCELLED'}
            source, dest = duplicate_collider(cfg.colliders, index)
            if source.collider_id:
                for owner in (*cfg.groups, *cfg.chains):
                    for links in (owner.collider_links, owner.excluded_colliders):
                        if source.collider_id in links:
                            allow_local = links[source.collider_id].allow_local_assignment
                            link = links.add()
                            link.name, link.allow_local_assignment = dest.collider_id, allow_local
            cfg.colliders.move(len(cfg.colliders) - 1, index + 1)
            cfg.collider_index = index + 1
            redraw_preview_controls()
        elif self.action == 'REMOVE_COLLIDER':
            if not collider_in_list(cfg, self.index):
                return {'CANCELLED'}
            key = cfg.colliders[self.index].collider_id
            if key:
                for owner in (*cfg.groups, *cfg.chains):
                    for links in (owner.collider_links, owner.excluded_colliders):
                        index = links.find(key)
                        if index >= 0:
                            links.remove(index)
            cfg.colliders.remove(self.index)
            cfg.collider_index = max(0, min(self.index, len(cfg.colliders) - 1))
            redraw_preview_controls()
        elif self.action == 'AUTO_HEIGHT':
            if not collider_in_list(cfg, cfg.collider_index):
                return {'CANCELLED'}
            col = cfg.colliders[cfg.collider_index]
            collision.set_height(col, None)
            redraw_preview_controls()
        elif self.action == 'ALIGN_CAPSULE':
            if not collider_in_list(cfg, cfg.collider_index):
                return {'CANCELLED'}
            col = cfg.colliders[cfg.collider_index]
            bones = rig.data.edit_bones if rig.mode == 'EDIT' else rig.data.bones
            if col.shape != 'CAPSULE' or col.bone not in bones:
                return {'CANCELLED'}
            col.end = ""
            col.property_unset("offset")
            col.property_unset("axis_rotation")
            if "cylinder_height" in col:
                del col["cylinder_height"]
            redraw_preview_controls()
        sync_collider_selection(cfg, context)
        return {'FINISHED'}


CHAIN_PRESETS = {
    'CHEST': dict(stiffness=92, bend_stiffness=.09, damping=8.5, tip_stiffness=.70,
                  root_angle=math.radians(22), tip_angle=math.radians(32), radius=.012, gravity=0),
    'SKIRT': dict(stiffness=34, bend_stiffness=.53, damping=9, tip_stiffness=.35,
                  root_angle=math.radians(95), tip_angle=math.radians(110), radius=.008, gravity=8),
    'TAIL': dict(stiffness=65, bend_stiffness=.82, damping=10, tip_stiffness=.65,
                 root_angle=math.radians(23), tip_angle=math.radians(38), radius=.015, gravity=0),
    'RUN_CHEST': dict(stiffness=165, tip_stiffness=.86, damping=20, bend_stiffness=.85,
                      root_angle=math.radians(8), tip_angle=math.radians(13)),
    'RUN_CLOTHING': dict(stiffness=150, tip_stiffness=.80, damping=16, bend_stiffness=.86,
                         root_angle=math.radians(6), tip_angle=math.radians(12)),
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
        ('RUN_CHEST', "Run · Chest Support", ""),
        ('RUN_CLOTHING', "Run · Chest Clothing Follow", ""),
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
        if 'gravity' in CHAIN_PRESETS[self.preset]:
            chain.use_custom_gravity = True
        if 'root_angle' in CHAIN_PRESETS[self.preset]:
            chain.root_swing_mode = 'UNIFORM'
        for name, value in CHAIN_PRESETS[self.preset].items():
            setattr(chain, name, value)
        return {'FINISHED'}


def preset_owner(context):
    cfg = context.object.xbone_dynamics
    return active_group(cfg) if selected_item_type(cfg) == 'GROUP' else current_chain(context)


class XBD_OT_parameters(bpy.types.Operator):
    bl_idname = "xbone.dynamics_parameters"
    bl_label = "Dynamics Parameters"
    bl_options = {'UNDO'}

    operation: EnumProperty(items=(('COPY', "Copy", ""), ('PASTE', "Paste", ""),
                                   ('SAVE', "Add Preset", ""), ('LOAD', "Apply Preset", "")),
                            options={'HIDDEN', 'SKIP_SAVE'})
    name: StringProperty(name="Preset Name", options={'SKIP_SAVE'})
    preset_id: StringProperty(options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def description(cls, context, properties):
        return {"COPY": "Copy effective dynamics parameters and depth curves to the clipboard",
                "PASTE": "Apply copied parameters to the active chain or group",
                "SAVE": "Save current parameters as a named preset for other Blender files",
                "LOAD": "Apply this user preset to the active chain or group"}.get(properties.operation, "")

    @classmethod
    def poll(cls, context):
        return bool(is_xbone(context.object) and context.object.is_editable and preset_owner(context))

    def invoke(self, context, event):
        if self.operation == 'SAVE':
            return context.window_manager.invoke_props_dialog(self, title=iface_("Add Dynamics Preset"))
        return self.execute(context)

    def execute(self, context):
        owner = preset_owner(context)
        try:
            if self.operation == 'COPY':
                context.window_manager.clipboard = json.dumps(presets.capture(owner), indent=2)
                self.report({'INFO'}, "Copied dynamics parameters")
            elif self.operation == 'SAVE':
                presets.save(self.name, presets.capture(owner))
                self.report({'INFO'}, self.name.strip())
            else:
                data = (json.loads(context.window_manager.clipboard) if self.operation == 'PASTE' else
                        presets.load(self.preset_id))
                presets.apply(owner, data)
        except (OSError, ValueError, KeyError, TypeError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class XBD_MT_parameter_presets(bpy.types.Menu):
    bl_label = "Dynamics Presets"

    def draw(self, context):
        group = selected_item_type(context.object.xbone_dynamics) == 'GROUP'
        items = bpy.ops.xbone.dynamics_chain_preset.get_rna_type()
        for item in items.properties['preset'].enum_items:
            op = self.layout.operator("xbone.dynamics_chain_preset", text=item.name)
            op.for_group, op.preset = group, item.identifier
        custom = presets.library()
        if custom:
            self.layout.separator()
        for label, identifier in custom:
            op = self.layout.operator("xbone.dynamics_parameters", text=label, translate=False)
            op.operation, op.preset_id = 'LOAD', identifier


def draw_presets(layout, label):
    indented(layout).menu("XBD_MT_parameter_presets", text=label, icon='PRESET')
    row = layout.row(align=True)
    for operation, title, icon in (('COPY', "Copy Parameters", 'COPYDOWN'),
                                   ('PASTE', "Paste Parameters", 'PASTEDOWN'),
                                   ('SAVE', "Add Preset", 'ADD')):
        row.operator("xbone.dynamics_parameters", text=title, icon=icon).operation = operation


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


def mirrored_joints(rig, state, terminal_joints=(), tip="", *, children=None):
    from xbone_rigging.guide_symmetry import counterpart

    bones = rig.data.bones
    pairs = {}
    names = dict.fromkeys(state.names, True)
    joint_parents = {state.names[j]: state.names[p] for j, p in enumerate(state.parents) if p >= 0}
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
        parent_name = src.parent.name if src.parent else None
        if children is not None and name in joint_parents:
            parent_name = joint_parents[name]
        parent = bones[pairs[parent_name]] if parent_name in pairs else None
        siblings = None
        if parent:
            siblings = (joint_children(rig, bones, children, parent.name)
                        if children is not None and name in joint_parents else [b.name for b in parent.children])
        flipped = counterpart(name, 'L') or counterpart(name, 'R') or bpy.utils.flip_name(name)
        dst = bones.get(flipped) if flipped != name else None
        if dst is None:
            # Guide extrusion can give the two sides unrelated numbered joint names.
            reflected = src.head_local.copy()
            reflected.x *= -1
            candidates = bones if siblings is None else (bones[n] for n in siblings)
            matches = [b for b in candidates if b != src and b.use_deform == src.use_deform
                       and (b.head_local - reflected).length < 1e-5]
            dst = matches[0] if len(matches) == 1 else None
        if dst is None or (siblings is not None and dst.name not in siblings) or dst.name in pairs.values():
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
    children = bone_children(rig.pose.bones)
    handled = set()
    plans = []
    for index in sources:
        src = cfg.chains[index]
        # If both sides belong to the group, the earlier row is the source for that pair.
        if src.root in handled:
            continue
        state = chain_state(rig, src, children=children)
        stops = src.terminal_joints if src.all_descendants else ()
        pairs = mirrored_joints(rig, state, stops, src.tip, children=children if src.all_descendants else None)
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
        dst.enabled = src.enabled
        copy_collider_set(src, dst)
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


class XBD_OT_find_bone_chain(bpy.types.Operator):
    bl_idname = "xbone.find_bone_chain"
    bl_label = "Find Active Bone's Dynamics Chain"

    @classmethod
    def poll(cls, context):
        return is_xbone(context.object) and bool(context.object.xbone_dynamics.chains)

    def execute(self, context):
        rig = context.object
        cfg = rig.xbone_dynamics
        bones = rig.data.edit_bones if rig.mode == 'EDIT' else rig.pose.bones
        active = bones.active if rig.mode == 'EDIT' else rig.data.bones.active
        bone = bones.get(active.name) if active else None
        if not bone or not bone.select:
            selected = [b for b in bones if b.select]
            bone = selected[0] if len(selected) == 1 else None
        if not bone:
            self.report({'INFO'}, "Select a bone on this armature")
            return {'CANCELLED'}
        # A nested root can also be the last particle of the parent chain.
        index = next((i for i, c in enumerate(cfg.chains) if c.root == bone.name), None)
        if index is None:
            children = bone_children(bones)
            for i, chain in enumerate(cfg.chains):
                try:
                    state = chain_state(rig, chain, bones, children)
                except ValueError:
                    continue
                if bone.name in state.names:
                    if state.names.index(bone.name) in state.drivers:
                        index = i
                        break
                    if index is None:
                        index = i
        if index is None:
            self.report({'INFO'}, f"{bone.name} is not in a dynamics chain")
            return {'CANCELLED'}
        group = chain_group(cfg.chains[index])
        if group:
            group.expanded = True
            cfg.group_index = cfg.groups.find(group.name)
        cfg.chain_index = index
        return {'FINISHED'}


class XBD_OT_preview_window(bpy.types.Operator):
    bl_idname = "xbone.dynamics_preview_window"
    bl_label = "Open Dynamics Preview"
    bl_description = "Pose this rig and preview its dynamics in another viewport of the current editor"

    @classmethod
    def poll(cls, context):
        rig = context.object
        if not is_xbone(rig):
            return False
        cfg = rig.xbone_dynamics
        return mesh_player.open_for(context, rig) or (
            rig.mode != 'EDIT' and cfg.enabled and (cfg.baked_target or any(chain_enabled(c) for c in cfg.chains)))

    def execute(self, context):
        try:
            mesh_player.toggle(context, context.object)
        except (OSError, RuntimeError, ValueError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class XBD_OT_start(bpy.types.Operator):
    bl_idname = "xbone.dynamics_start"
    bl_label = "Start Live Simulation"

    @classmethod
    def poll(cls, context):
        rig = context.object
        return bool(is_xbone(rig) and rig.mode != 'EDIT' and rig.xbone_dynamics.enabled and _session is None
                    and not collision_view.editing() and any(chain_enabled(c) for c in rig.xbone_dynamics.chains))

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


class XBD_OT_timeline_preview(bpy.types.Operator):
    bl_idname = "xbone.dynamics_timeline_preview"
    bl_label = "Timeline Preview"
    bl_description = "Simulate on frame changes using the scene FPS and playback range"

    @classmethod
    def poll(cls, context):
        return XBD_OT_start.poll(context)

    def execute(self, context):
        try:
            start_preview(TimelinePreview(context.object, context.scene, context.view_layer))
        except (ValueError, RuntimeError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class XBD_OT_timeline_bake(bpy.types.Operator):
    bl_idname = "xbone.dynamics_timeline_bake"
    bl_label = "Bake Timeline to Action"
    bl_description = "Bake the playback range to editable bone keys and play them on this rig"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        rig = context.object
        return bool(is_xbone(rig) and rig.is_editable and rig.mode in {'POSE', 'OBJECT'} and
                    rig.xbone_dynamics.enabled and any(chain_enabled(c) for c in rig.xbone_dynamics.chains) and
                    not collision_view.editing() and (_session is None or _session.rig == rig))

    def execute(self, context):
        scene, rig, layer = context.scene, context.object, context.view_layer
        frame, subframe = scene.frame_current, scene.frame_subframe
        first, last = frame_range(scene)
        frames = range(first, last + 1)
        if context.screen and context.screen.is_animation_playing:
            bpy.ops.screen.animation_cancel(restore_frame=False)
        stop_preview()
        wm = context.window_manager
        wm.progress_begin(0, len(frames))
        try:
            scene.frame_set(first)
            p = TimelinePreview(rig, scene, layer)
            names = list(p.moving)
            if not names:
                raise ValueError("Add a chain with a driven bone")
            poses = np.empty((len(frames), len(names), 4, 4), dtype=np.float64)
            try:
                timeline.suspend_bake(p)
                p.install()
                for i, current in enumerate(frames):
                    p.seek(current)
                    bones = rig.evaluated_get(layer.depsgraph).pose.bones
                    poses[i] = [np.asarray(bones[name].matrix) for name in names]
                    wm.progress_update(i + 1)
            finally:
                p.close()
                timeline.restore_bake(p)
            action = timeline.write_action(context, rig, names, poses, frames)
        except (RuntimeError, ValueError, MemoryError, np.linalg.LinAlgError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        finally:
            scene.frame_set(frame, subframe=subframe)
            wm.progress_end()
        self.report({'INFO'}, f"{action.name} · {len(frames)} frames · {len(names)} bones")
        return {'FINISHED'}


class XBD_OT_clear_bake(bpy.types.Operator):
    bl_idname = "xbone.dynamics_clear_bake"
    bl_label = "Unbind Baked Action"
    bl_description = "Restore the source rig and retain the baked Action in the file"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        rig = context.object
        return bool(_session is None and is_xbone(rig) and rig.is_editable and rig.xbone_dynamics.baked_target)

    def execute(self, context):
        rig = context.object
        timeline.remove_target(rig, rig.xbone_dynamics.baked_target)
        context.view_layer.update()
        return {'FINISHED'}


class XBD_OT_edit_bake(bpy.types.Operator):
    bl_idname = "xbone.dynamics_edit_bake"
    bl_label = "Edit Baked Bone Keys"
    bl_description = "Select the baked armature and expose its action keys in the timeline"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return XBD_OT_clear_bake.poll(context) and context.mode in {'OBJECT', 'POSE'}

    def execute(self, context):
        target = context.object.xbone_dynamics.baked_target
        if context.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        for obj in context.selected_objects:
            obj.select_set(False)
        target.hide_set(False)
        target.select_set(True)
        context.view_layer.objects.active = target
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
        quality = indented(layout)
        quality.enabled = not mesh_player.open_for(context, rig)
        quality.prop(context.window_manager, "xbone_preview_quality")
        mesh_player.draw_controls(layout, context, "xbone.dynamics_preview_window", "Open Dynamics Preview")
        if _session and _session.rig == rig:
            layout.operator("xbone.dynamics_stop", icon='PAUSE')
        else:
            layout.operator("xbone.dynamics_start", icon='PLAY')
            layout.operator("xbone.dynamics_timeline_preview", icon='TIME')
        layout.operator("xbone.dynamics_timeline_bake", icon='ACTION')
        target = rig.xbone_dynamics.baked_target
        if target:
            if target.animation_data and target.animation_data.action:
                layout.label(text=target.animation_data.action.name, icon='ACTION', translate=False)
            layout.operator("xbone.dynamics_edit_bake", icon='KEY_HLT')
            layout.operator("xbone.dynamics_clear_bake", icon='UNLINKED')
        layout.prop(rig.xbone_dynamics, "gravity")


class XBD_MT_add(bpy.types.Menu):
    bl_label = "Add"

    def draw(self, context):
        layout = self.layout
        layout.operator("xbone.dynamics_edit", text="Add Bone Chain", icon='BONE_DATA').action = 'CHAIN'
        layout.operator("xbone.dynamics_edit", text="New Dynamics Group", icon='GROUP_BONE').action = 'GROUP'


def collider_label(col, index):
    return f"{index + 1} · {col.bone or iface_('Attachment Bone')}"


class XBD_UL_colliders(bpy.types.UIList):
    def filter_items(self, context, data, propname):
        items = getattr(data, propname)
        helper = bpy.types.UI_UL_list
        flags = helper.filter_items_by_name(self.filter_name, self.bitflag_filter_item, items, "bone",
                                            reverse=self.use_filter_invert)
        if data.filter_colliders_by_selection:
            indices = set(selected_collider_indices(data))
            if not flags:
                flags = [self.bitflag_filter_item] * len(items)
            for i in range(len(items)):
                if i not in indices:
                    flags[i] = self.bitflag_item_never_show
        order = helper.sort_items_by_name(items, "bone") if self.use_filter_sort_alpha else []
        return flags, order

    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        row = layout.row(align=True)
        row.label(text=collider_label(item, index), icon='MESH_UVSPHERE' if item.shape == 'SPHERE' else 'MESH_CAPSULE',
                  translate=False)
        controls = row.row(align=True)
        controls.enabled = _session is None and data.id_data.is_editable
        controls.prop(item, "use_globally")
        owner = selected_collider_owner(data)
        if owner:
            key = item.collider_id
            group = chain_group(owner) if isinstance(owner, XBD_Chain) else None
            inherited = collider_excluded_by_group(owner, key)
            toggle = controls.row(align=True)
            toggle.enabled = item.use_globally or key in owner.collider_links or bool(group and key in group.collider_links)
            excluded = key in owner.excluded_colliders
            op = toggle.operator("xbone.dynamics_edit", text="Exclude (Group Excluded)" if inherited else "Exclude",
                                 icon='CHECKBOX_HLT' if excluded else 'CHECKBOX_DEHLT', emboss=False)
            op.action, op.index = 'TOGGLE_COLLIDER', index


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
        elif field == 'root_angle':
            controls = indented(row)
            controls.prop(target, "root_swing_mode")
            controls = indented(controls)
            if target.root_swing_mode == 'UNIFORM':
                controls.prop(target, field, text="Angle")
            else:
                for i, axis in enumerate(SWING_AXES[owner.id_data.data.xbone_primary_axis]):
                    for offset, sign in enumerate(("+", "-")):
                        controls.prop(target, "root_swing_angles", index=2 * i + offset, text=f"Toward {sign}{axis}")
        else:
            row.prop(target, field)


def draw_group_settings(layout, context, group):
    row = layout.row()
    row.enabled = context.object.mode in {'POSE', 'EDIT'}
    row.operator("xbone.dynamics_edit", text="Add Selected Roots to Group", icon='ADD').action = 'ADD_ROOTS'
    draw_presets(layout, "Group Presets")
    layout.operator(XBD_OT_mirror_chain.bl_idname, text="Mirror Group Chains", icon='MOD_MIRROR')
    layout.use_property_split = True
    layout.prop(group, "label")
    indented(layout).prop(group, "lateral_mode")
    if group.lateral_mode != 'NONE':
        indented(indented(layout)).prop(group, "lateral_stiffness")
    draw_parameters(layout, group)
    header, body = layout.panel("xbone_group_depth_curves", default_closed=True)
    header.label(text="Depth Curves")
    if body:
        draw_depth_curves(indented(body), group, for_group=True)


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
        draw_presets(layout, "Chain Presets")
        indented(layout).operator_menu_enum("xbone.dynamics_copy_to_roots", "parameter", text="Apply to Selected Roots")
        layout.operator(XBD_OT_mirror_chain.bl_idname, icon='MOD_MIRROR')
        layout.use_property_split = True
        anchors = indented(layout)
        anchors.enabled = _session is None
        anchors.prop_search(chain, "root", rig.data, "bones")
        anchors.prop(chain, "all_descendants")
        if not chain.all_descendants:
            indented(anchors).prop_search(chain, "tip", rig.data, "bones")
        else:
            header = anchors.row(align=True)
            header.label(text="Terminal Joints")
            header.operator("xbone.dynamics_edit", text="", icon='ADD').action = 'TERMINAL'
            for index, entry in enumerate(chain.terminal_joints):
                row = indented(anchors).row(align=True)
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
        state = next((s for c, s in zip(_session.chain_settings, _session.chains) if c == chain), None)
        if state is None:
            return bone, None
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
            value = inherited_values(chain, [depth])[depth][index]
            setattr(override, key, max(value) if isinstance(value, tuple) else value)
        setattr(override, flag, not getattr(override, flag))
        return {'FINISHED'}


class ChainTuningPanel(DynamicsPanel):
    bl_parent_id = "PHYSICS_PT_xbone_chains"
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        return super().poll(context) and current_chain(context) is not None


def draw_depth_curves(layout, owner, *, for_group=False):
    indented(layout).prop(owner, "curve_parameter")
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
        indented(layout).prop_search(chain, "tuning_joint", context.object.data, "bones")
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
                    value = iface_("Directional Swing") if isinstance(value, tuple) else f"{math.degrees(value):.1f}°"
                elif key == 'radius' and context.scene.unit_settings.system != 'NONE':
                    units = context.scene.unit_settings
                    value = bpy.utils.units.to_string(units.system, 'LENGTH', value * units.scale_length, precision=3)
                else:
                    value = f"{value:.3g}"
                row.label(text=f"{iface_(label)}   {value}", translate=False)


def draw_collider_adjustment(layout, context, editor):
    draft = context.window_manager.xbone_capsule_draft
    tool = context.workspace.tools.from_space_view3d_mode(context.mode, create=False)
    row = layout.row(align=True)
    for name, label, icon in (('builtin.move', "Move", 'ORIENTATION_GLOBAL'),
                              ('builtin.rotate', "Rotate", 'DRIVER_ROTATIONAL_DIFFERENCE'),
                              ('builtin.scale', "Scale", 'FULLSCREEN_ENTER')):
        selected = bool(tool and tool.idname == name)
        if name == 'builtin.move' and not editor.sphere:
            row.operator("xbone.dynamics_collider_move_target", text=label, icon=icon,
                         depress=selected and editor.target == 'WHOLE').target = 'WHOLE'
        else:
            op = row.operator("wm.tool_set_by_id", text=label, icon=icon, depress=selected)
            op.name, op.space_type = name, 'VIEW_3D'
    slot = {'builtin.move': 1, 'builtin.rotate': 2, 'builtin.scale': 3}.get(tool.idname if tool else "", 0)
    indented(layout).prop(context.scene.transform_orientation_slots[slot], "type", text="Orientation")
    target = editor.move_target(context)
    if not editor.sphere:
        row = layout.row(align=True)
        for part, label, _ in collision_view.MOVE_TARGETS:
            row.operator("xbone.dynamics_collider_move_target", text=label,
                         depress=part == target).target = part
    layout.prop(draft, "move_position")
    if not editor.sphere and tool and tool.idname in {'builtin.rotate', 'builtin.transform'}:
        layout.prop(draft, "world_rotation")
    if tool and tool.idname in {'builtin.scale', 'builtin.transform'}:
        layout.label(text="Scale from Edit Start")
        grid = layout.grid_flow(row_major=True, even_columns=True, align=True)
        for label, ratio in editor.shape_scale():
            grid.label(text=f"{bpy.app.translations.pgettext_iface(label)}  ×{ratio:.4f}", translate=False)
    if editor.feedback:
        label, components = collision_view.feedback_display(context.scene, editor.feedback)
        layout.label(text=label, translate=False)
        grid = layout.grid_flow(row_major=True, even_columns=True, align=True)
        for component in components:
            grid.label(text=component, translate=False)
    if not editor.sphere:
        layout.prop(draft, "fill_color")
        layout.prop(draft, "height")
        layout.prop(draft, "separate")
    layout.prop(draft, "radius", text="Start Radius" if editor.separate else "Radius")
    if editor.separate:
        layout.prop(draft, "end_radius")
    row = layout.row(align=True)
    for redo, steps, label, icon in ((False, editor.history, "Undo", 'LOOP_BACK'),
                                     (True, editor.future, "Redo", 'LOOP_FORWARDS')):
        button = row.row(align=True)
        button.enabled = bool(steps)
        button.operator("xbone.dynamics_collider_history", text=label, icon=icon).redo = redo
    layout.operator("xbone.dynamics_finish_collider", text="Exit Adjust", icon='X')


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
        if editor and editor.rig == rig and editor.window == context.window:
            draw_collider_adjustment(layout, context, editor)
            return
        layout.prop(cfg, "filter_colliders_by_selection", icon='FILTER', toggle=True)
        row = layout.row()
        row.template_list("XBD_UL_colliders", "", cfg, "colliders", cfg, "collider_index", rows=2)
        buttons = row.column(align=True)
        buttons.operator("xbone.dynamics_edit", text="", icon='ADD').action = 'COLLIDER'
        selected = buttons.column(align=True)
        visible_selection = collider_in_list(cfg, cfg.collider_index)
        selected.enabled = visible_selection
        selected.operator("xbone.dynamics_edit", text="", icon='DUPLICATE').action = 'DUPLICATE_COLLIDER'
        op = selected.operator("xbone.dynamics_edit", text="", icon='REMOVE')
        op.action, op.index = 'REMOVE_COLLIDER', cfg.collider_index
        if not visible_selection:
            if cfg.filter_colliders_by_selection and not selected_collider_indices(cfg):
                layout.label(text="No colliders assigned to this selection", icon='INFO')
            return
        collider = cfg.colliders[cfg.collider_index]
        layout.use_property_split = True
        anchors = indented(layout)
        anchors.enabled = _session is None
        anchors.prop(collider, "shape")
        anchors.prop_search(collider, "bone", rig.data, "bones")
        if collider.shape == 'CAPSULE':
            layout.prop(collider, "fill_color")
            indented(anchors).prop_search(collider, "end", rig.data, "bones")
            anchors.operator("xbone.dynamics_edit", text="Fit to Attachment Bone",
                             icon='BONE_DATA').action = 'ALIGN_CAPSULE'
            row = layout.row(align=True)
            row.prop(collider, "height")
            row.operator("xbone.dynamics_edit", text="", icon='FILE_REFRESH').action = 'AUTO_HEIGHT'
            layout.prop(collider, "separate_radii")
        separate = collider.shape == 'CAPSULE' and collider.separate_radii
        layout.prop(collider, "radius", text="Start Radius" if separate else "Radius")
        if separate:
            layout.prop(collider, "end_radius")
        label = "Adjust Capsule" if collider.shape == 'CAPSULE' else "Adjust Sphere"
        layout.operator("xbone.dynamics_adjust_capsule", text=label, icon='GIZMO')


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
        layout.prop(cfg, "use_mesh_proxies")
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


def timeline_header(self, context):
    if context.space_data.mode != 'TIMELINE':
        return
    if isinstance(_session, TimelinePreview) and context.scene == _session.scene:
        self.layout.operator("xbone.dynamics_stop", text="", icon='PAUSE', depress=True)
    elif XBD_OT_timeline_preview.poll(context):
        self.layout.operator("xbone.dynamics_timeline_preview", text="", icon='PHYSICS')
    if XBD_OT_timeline_bake.poll(context):
        self.layout.operator("xbone.dynamics_timeline_bake", text="", icon='ACTION')


classes = (XBD_JointOverride, XBD_TerminalJoint, XBD_ColliderLink, XBD_ChainGroup, XBD_Chain, XBD_Collider, XBD_Settings,
           XBD_OT_edit, XBD_OT_chain_preset, XBD_OT_parameters, XBD_MT_parameter_presets,
           XBD_OT_chain_override, XBD_OT_copy_to_roots, XBD_PositionFollowTarget,
           XBD_OT_position_follow, XBD_OT_position_follow_add_selected, XBD_OT_position_follow_rebind,
           XBD_OT_find_bone_chain, XBD_OT_start, XBD_OT_stop, XBD_OT_timeline_preview, XBD_OT_preview_window,
           XBD_OT_timeline_bake, XBD_OT_clear_bake, XBD_OT_edit_bake,
           XBD_MT_add, XBD_UL_colliders,
           XBD_OT_mirror_chain, XBD_OT_depth_curve, XBD_OT_joint_override, XBD_PT_physics, XBD_PT_chains,
           XBD_PT_depth_curves, XBD_PT_joint_overrides, XBD_PT_colliders, XBD_PT_debug, *collision_view.classes)
handlers = ((bpy.app.handlers.frame_change_post, timeline_frame),
            (bpy.app.handlers.exit_pre, before_change),
            (bpy.app.handlers.save_pre, before_change), (bpy.app.handlers.load_pre, before_change),
            (bpy.app.handlers.load_post, position_follow.migrate_on_load),
            (bpy.app.handlers.load_post, migrate_collider_sets_on_load),
            (bpy.app.handlers.load_post, restore_mesh_proxies_on_load),
            (bpy.app.handlers.blend_import_post, migrate_collider_sets_on_load),
            (bpy.app.handlers.undo_pre, before_undo), (bpy.app.handlers.redo_pre, before_undo),
            (bpy.app.handlers.undo_post, after_undo), (bpy.app.handlers.redo_post, after_undo))


_find_keymap = []


def register():
    labels = {"Timeline Preview": "时间线预览", "Bake Timeline to Action": "烘焙时间线到动作",
              "Unbind Baked Action": "解除烘焙绑定", "Edit Baked Bone Keys": "编辑烘焙骨骼关键帧",
              "Run · Chest Support": "跑步 · 胸部主链支撑", "Run · Chest Clothing Follow": "跑步 · 胸前衣料跟随",
              "Copy Parameters": "复制参数", "Paste Parameters": "粘贴参数", "Add Preset": "新增预设",
              "Preset Name": "预设名称", "Add Dynamics Preset": "新增动骨预设",
              "Filter by Selected Chain or Group": "仅显示所选骨链或组的碰撞体",
              "Directional Swing": "分方向限制", "Uniform Swing": "统一限制",
              **{f"Toward {sign}{axis}": f"朝局部 {sign}{axis}" for axis in "XYZ" for sign in "+-"},
              "Use the same root swing angle in every direction": "所有方向共用一个根部摆角上限",
              "Limit swing toward each side of the rig's primary axis": "分别限制骨链朝主轴两侧各个方向的摆动角度",
              "Exclude (Group Excluded)": "排除（组已排除）", "Exclude Collider": "排除碰撞体",
              "Toggle exclusion for the selected group or chain": "切换当前组或骨链对此碰撞体的排除状态",
              "Share this collider with all groups and chains": "与所有动骨组和骨链共用此碰撞体",
              "Show global colliders and those assigned to this group or chain": "显示公共碰撞体和当前组或骨链关联的碰撞体",
              "No colliders assigned to this selection": "当前骨链或组没有关联碰撞体"}
    bpy.app.translations.register(__name__, {"zh_HANS": {
        (ctx, k): v for ctx in ("*", "Operator") for k, v in labels.items()}})
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Object.proxy_cloth_capsule = PointerProperty(type=XBD_Collider)
    bpy.types.Object.proxy_cloth_capsules = CollectionProperty(type=XBD_Collider)
    bpy.types.Object.xbone_dynamics = PointerProperty(type=XBD_Settings)
    bpy.types.WindowManager.xbone_preview_quality = EnumProperty(
        name="Mesh Preview Quality", options={'SKIP_SAVE'}, default='REALTIME', items=(
            ('REALTIME', "Real-time Skinning", "Target 120 FPS with subframe animation on an interactive mesh"),
            ('FINAL', "Final Render Mesh", "Evaluate and cache the complete render modifier stack for each frame"),
        ))
    bpy.types.PoseBone.xbone_dynamics_override = PointerProperty(type=XBD_JointOverride)
    collision_view.register()
    mesh_player.register()
    for callbacks, fn in handlers:
        callbacks.append(fn)
    bpy.types.VIEW3D_HT_header.prepend(header_stop)
    bpy.types.DOPESHEET_HT_header.append(timeline_header)
    kc = bpy.context.window_manager.keyconfigs.addon
    if kc:
        km = kc.keymaps.new(name="Property Editor", space_type='PROPERTIES')
        _find_keymap.append((km, km.keymap_items.new("ui.xbone_chain_focus", 'F', 'PRESS')))


def unregister():
    stop_preview()
    mesh_player.unregister()
    for km, item in _find_keymap:
        km.keymap_items.remove(item)
    _find_keymap.clear()
    collision_view.unregister()
    bpy.types.VIEW3D_HT_header.remove(header_stop)
    bpy.types.DOPESHEET_HT_header.remove(timeline_header)
    for callbacks, fn in handlers:
        callbacks.remove(fn)
    del bpy.types.PoseBone.xbone_dynamics_override
    del bpy.types.Object.proxy_cloth_capsule
    del bpy.types.Object.proxy_cloth_capsules
    del bpy.types.Object.xbone_dynamics
    del bpy.types.WindowManager.xbone_preview_quality
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
    bpy.app.translations.unregister(__name__)


if __name__ == "__main__" and not hasattr(bpy.types.Object, "xbone_dynamics"):
    register()
