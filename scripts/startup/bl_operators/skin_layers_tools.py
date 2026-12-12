# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Rest-space assignment, symmetry and view tools for the skin layer editor."""

from functools import lru_cache
import re

import bpy
import numpy as np
from bpy.props import BoolProperty, CollectionProperty, EnumProperty, FloatProperty, PointerProperty, StringProperty
from bpy.types import Operator, PropertyGroup
from mathutils.kdtree import KDTree
from . import skin_layers as skin
from .skin_layers_surface import attribute, values


def group_for_bone(obj, name):
    group = obj.vertex_groups.get(name)
    if group is None:
        old = obj.vertex_groups.active_index
        group = obj.vertex_groups.new(name=name)
        if old >= 0:
            obj.vertex_groups.active_index = old
    if not group.skin_channel:
        skin.assign_channel(group, {g.skin_channel for g in obj.vertex_groups})
    return group


def mirror_geometry(mesh):
    # Weight and pose updates leave the rest positions and seam connectivity intact.
    # Using their contents also catches edits and undo with unchanged vertex/edge counts.
    positions = values(mesh.vertices, "co", np.float32, 3)
    edges = values(mesh.edges, "vertices", np.int32, 2)
    return _mirror_geometry(positions.tobytes(), edges.tobytes())


@lru_cache(maxsize=1)
def _mirror_geometry(position_bytes, edge_bytes):
    """Only accept reciprocal rest-space matches, including fixed points at the seam."""
    positions = np.frombuffer(position_bytes, dtype=np.float32).reshape(-1, 3)
    n = len(positions)
    pairs = np.full(n, -1, dtype=np.int32)
    if not n:
        return positions[:, 0], pairs
    # Search distinct positions first. Coincident vertices on separate hair cards must
    # not compete for a single arbitrarily chosen KD-tree vertex.
    coords, first, group, counts = np.unique(positions, axis=0, return_index=True,
                                             return_inverse=True, return_counts=True)
    group = group.reshape(-1)
    tree = KDTree(len(coords))
    for i, p in enumerate(coords):
        tree.insert(p, i)
    tree.balance()
    tol = max(1e-6, np.linalg.norm(np.ptp(positions, axis=0)) * 1e-4)
    opposite = np.full(len(coords), -1, dtype=np.int32)
    for i, (x, y, z) in enumerate(coords):
        if abs(x) <= tol * 0.5:
            opposite[i] = i
        else:
            _, j, d = tree.find((-x, y, z))
            if d <= tol:
                opposite[i] = j
    matched = np.flatnonzero(opposite >= 0)
    opposite[matched[opposite[opposite[matched]] != matched]] = -1
    targets = opposite[group]
    seam = np.flatnonzero(targets == group)
    pairs[seam] = seam
    off_axis = np.flatnonzero((targets >= 0) & (targets != group))
    single = (counts[group[off_axis]] == 1) & (counts[targets[off_axis]] == 1)
    pairs[off_axis[single]] = first[targets[off_axis[single]]]

    ambiguous = off_axis[~single]
    if len(ambiguous):
        # Reflected neighbor positions share a label, independent of vertex ordering.
        labels = np.arange(len(coords))
        valid = opposite >= 0
        labels[valid] = np.minimum(labels[valid], opposite[valid])
        neighbors = {i: [] for i in ambiguous}
        for a, b in np.frombuffer(edge_bytes, dtype=np.int32).reshape(-1, 2):
            if a in neighbors:
                neighbors[a].append(labels[group[b]])
            if b in neighbors:
                neighbors[b].append(labels[group[a]])
        buckets = {}
        for i, adjacent in neighbors.items():
            key = (group[i], tuple(sorted(adjacent)))
            buckets.setdefault(key, []).append(i)
        for (g, signature), vertices in buckets.items():
            candidates = buckets.get((opposite[g], signature), ())
            if len(vertices) == len(candidates) == 1:
                pairs[vertices[0]] = candidates[0]
    pairs.setflags(write=False)
    return positions[:, 0], pairs


def mirrored_bone(obj, group):
    name = bpy.utils.flip_name(group.name)
    if name == group.name:
        # Side tokens may be internal, e.g. arm_L0_4_jnt or Bip001_L_Thigh.
        name = re.sub(r"(^|_)([LlRr])(?=\d*(?:_|$))",
                      lambda m: m[1] + {"L": "R", "R": "L", "l": "r", "r": "l"}[m[2]], name, count=1)
    target = skin.rig_modifier(obj).object.data.bones.get(name)
    return target if target and target.use_deform else None


def mirror_name(obj, group):
    target = mirrored_bone(obj, group)
    if target is None:
        raise ValueError("Missing mirrored deform bone for " + group.name)
    return target.name


class LayerTool:
    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(skin.rig_modifier(obj) and "_skin_source" in obj and obj.mode != 'EDIT'
                    and not skin.active_topology_error(obj))


class PAINT_OT_skin_toggle_influence(LayerTool, Operator):
    bl_idname = "paint.skin_toggle_influence"
    bl_label = "Toggle Skin Influence"
    bl_description = "Mute or restore this bone across the mesh's skin layers, keeping its authored weights"
    bl_options = {'UNDO'}
    bone: StringProperty()

    def execute(self, context):
        obj = context.active_object
        if error := skin.topology_error(obj):
            self.report({'WARNING'}, error)
            return {'CANCELLED'}
        bone = skin.rig_modifier(obj).object.data.bones.get(self.bone)
        if not bone or not bone.use_deform or not obj.is_editable or not obj.data.is_editable:
            return {'CANCELLED'}
        skin.unique_storage(obj)
        channel = str(group_for_bone(obj, bone.name).skin_channel)
        muted = dict(obj.get("_skin_muted", {}))
        if channel in muted:
            del muted[channel]
        else:
            muted[channel] = True
        if muted:
            obj["_skin_muted"] = muted
        elif "_skin_muted" in obj:
            del obj["_skin_muted"]
        skin.composite(obj)
        return {'FINISHED'}


# A snapshot, so editing or deleting the source after Copy cannot change a paste.
_copied_weights = None


@bpy.app.handlers.persistent
def clear_weight_clipboard(_):
    global _copied_weights
    _copied_weights = None


def clipboard_key(obj):
    return obj.session_uid, obj.data.session_uid, obj.skin_layers.prefix, len(obj.data.vertices)


def can_paste_weights(obj):
    return _copied_weights is not None and _copied_weights[0] == clipboard_key(obj)


class PAINT_OT_skin_bone_weights(LayerTool, Operator):
    bl_idname = "paint.skin_bone_weights"
    bl_label = "Bone Weights"
    bl_options = {'UNDO'}
    action: EnumProperty(items=[
        ('COPY', "Copy", "Copy all vertex weights for the selected bone on this layer"),
        ('PASTE', "Paste", "Replace this bone's weights on this layer with the copied values"),
        ('DELETE', "Delete", "Remove this bone's weights from this layer")])

    @classmethod
    def description(cls, context, properties):
        actions = bpy.ops.paint.skin_bone_weights.get_rna_type().properties["action"].enum_items
        return actions[properties.action].description

    def execute(self, context):
        global _copied_weights
        obj = context.active_object
        state = obj.skin_layers
        layer = skin.current_layer(state)
        if not layer or layer.is_group or not any(g.skin_channel == state.influence for g in skin.channels(obj)):
            self.report({'WARNING'}, "Choose a weight layer and a deform bone")
            return {'CANCELLED'}
        if error := skin.topology_error(obj):
            self.report({'WARNING'}, error)
            return {'CANCELLED'}
        suffix = "_" + str(state.influence)
        key = skin.layer_key(state, layer) + suffix
        if self.action != 'PASTE' and key not in obj.data.attributes:
            self.report({'INFO'}, "This bone has no weights on the current layer")
            return {'CANCELLED'}
        if self.action == 'COPY':
            ids = attribute(obj.data, state.prefix, 'POINT', 'INT')
            order = np.argsort(ids)
            _copied_weights = clipboard_key(obj), ids[order], skin.read_values(obj.data, key)[order]
            if context.area:
                context.area.tag_redraw()
            return {'FINISHED'}
        if self.action == 'PASTE' and not can_paste_weights(obj):
            self.report({'WARNING'}, "Copy bone weights from this mesh and topology first")
            return {'CANCELLED'}
        if not obj.is_editable or not obj.data.is_editable:
            return {'CANCELLED'}
        had_clipboard = can_paste_weights(obj)
        if self.action == 'PASTE':
            _, copied_ids, weights = _copied_weights
            ids = attribute(obj.data, state.prefix, 'POINT', 'INT')
            rows = np.searchsorted(copied_ids, ids)
            if np.any(rows == len(copied_ids)) or not np.array_equal(copied_ids[rows], ids):
                self.report({'WARNING'}, "The copied weights refer to different vertices")
                return {'CANCELLED'}
        skin.unique_storage(obj)
        if had_clipboard:
            _copied_weights = (clipboard_key(obj), *_copied_weights[1:])
        key = skin.layer_key(state, layer) + suffix
        if self.action == 'DELETE':
            obj.data.attributes.remove(obj.data.attributes[key])
        else:
            skin.write_values(obj.data, key, weights[rows])
        skin.composite(obj)
        return {'FINISHED'}


class PAINT_OT_skin_reparent(LayerTool, Operator):
    bl_idname = "paint.skin_reparent"
    bl_label = "Move Layer to Group"
    bl_options = {'REGISTER', 'UNDO'}
    parent_key: StringProperty()

    def execute(self, context):
        obj = context.active_object
        state = obj.skin_layers
        layer = skin.current_layer(state)
        picked = [item for item in state.layers if item.selected] if layer.selected else [layer]
        if all(item.parent_key == self.parent_key for item in picked):
            return {'CANCELLED'}
        return bpy.ops.paint.skin_layer_drop('EXEC_DEFAULT', False, source=layer.key, target=self.parent_key,
                                             position='INTO' if self.parent_key else 'ROOT')


class PaintRigTool:
    @classmethod
    def poll(cls, context):
        return context.mode == 'PAINT_WEIGHT' and bool(skin.rig_modifier(context.active_object))


class PAINT_OT_skin_rest_pose(Operator):
    bl_idname = "paint.skin_rest_pose"
    bl_label = "Reset Pose"
    bl_description = "Reset location, rotation and scale on all bones of the active rig, including hidden bones, and clear XBiped hand gestures"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return ((context.mode == 'POSE' and context.pose_object is not None) or
                PaintRigTool.poll(context))

    def execute(self, context):
        from mathutils import Matrix

        rig = context.pose_object if context.mode == 'POSE' else skin.rig_modifier(context.active_object).object
        if not rig.is_editable or (rig.data.pose_position == 'REST' and not rig.data.is_editable):
            self.report({'WARNING'}, "The rig is read-only")
            return {'CANCELLED'}
        if rig.data.pose_position == 'REST':
            rig.data.pose_position = 'POSE'
        identity = Matrix.Identity(4)
        for bone in rig.pose.bones:
            bone.matrix_basis = identity
        if "xbiped_hand_L" in rig or "xbiped_hand_R" in rig:
            from xbone_rigging.hand_grip import clear_pose
            clear_pose(rig)
            rig.update_tag()
        if rig.get("rigging_role") == "RIG":
            from xbone_rigging.xbiped_limb import align_neutral_elbows
            align_neutral_elbows(rig, context.view_layer)
        return {'FINISHED'}


class SkinPoseSelection(PropertyGroup):
    object: PointerProperty(type=bpy.types.Object)


class SkinPoseSession(PropertyGroup):
    source: PointerProperty(type=bpy.types.Object)
    rig: PointerProperty(type=bpy.types.Object)
    selection: CollectionProperty(type=SkinPoseSelection)
    rig_was_hidden: BoolProperty()
    rig_was_posing: BoolProperty()
    controls_auto_shown: BoolProperty()
    group_name: StringProperty()


def set_mode(mode):
    if bpy.ops.object.mode_set(mode=mode) != {'FINISHED'}:
        raise RuntimeError("Could not enter " + mode.replace('_', ' ').title())


def select_for_mode(context, obj, selection):
    layer = context.view_layer
    for selected in list(context.selected_objects):
        selected.select_set(False, view_layer=layer)
    for selected in selection:
        if selected and layer.objects.get(selected.name) == selected:
            selected.select_set(True, view_layer=layer)
    obj.select_set(True, view_layer=layer)
    layer.objects.active = obj


class PAINT_OT_skin_switch_pose(Operator):
    bl_idname = "paint.skin_switch_pose"
    bl_label = "Switch Between Rig and Weight Paint"
    bl_description = "Pose the bound armature or resume painting the original mesh"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        if context.mode == 'PAINT_WEIGHT':
            return bool(skin.rig_modifier(context.active_object))
        if context.mode != 'POSE':
            return False
        session = context.view_layer.skin_pose_session
        return session.rig == context.active_object and bool(session.source)

    def execute(self, context):
        layer = context.view_layer
        session = layer.skin_pose_session
        entering = context.mode == 'PAINT_WEIGHT'
        source = context.active_object if entering else session.source
        rig = skin.rig_modifier(source).object if entering else context.active_object
        target = rig if entering else source
        if layer.objects.get(target.name) != target or not target.is_editable:
            self.report({'WARNING'}, "Target is outside this view layer or is read-only")
            return {'CANCELLED'}
        if entering and rig.data.pose_position == 'REST' and not rig.data.is_editable:
            self.report({'WARNING'}, "The read-only armature is set to Rest Position")
            return {'CANCELLED'}
        hidden = entering and rig.hide_get(view_layer=layer)
        if hidden:
            rig.hide_set(False, view_layer=layer)
        view = context.space_data if context.area and context.area.type == 'VIEW_3D' else None
        if not target.visible_get(view_layer=layer, viewport=view) or target.hide_select:
            if hidden:
                rig.hide_set(True, view_layer=layer)
            self.report({'WARNING'}, "Make the target visible and selectable in this viewport")
            return {'CANCELLED'}

        previous = context.active_object
        active_group = source.vertex_groups.active
        group_name = active_group.name if active_group else ""
        selection = list(context.selected_objects)
        rig_was_posing = rig.mode == 'POSE'
        try:
            if entering or not session.rig_was_posing:
                set_mode('OBJECT')
            restore = [] if entering else [item.object for item in session.selection]
            select_for_mode(context, target, restore)
            mode = 'POSE' if entering else 'WEIGHT_PAINT'
            if target.mode != mode:
                set_mode(mode)
        except RuntimeError as exc:
            if target.mode != 'OBJECT' and layer.objects.active == target and not (entering and rig_was_posing):
                set_mode('OBJECT')
            select_for_mode(context, previous, selection)
            if previous.mode == 'OBJECT':
                set_mode('WEIGHT_PAINT' if entering else 'POSE')
            if hidden:
                rig.hide_set(True, view_layer=layer)
            self.report({'WARNING'}, str(exc))
            return {'CANCELLED'}

        from xbone_rigging import set_controls_visible
        if entering:
            session.controls_auto_shown = set_controls_visible(rig, True)
            session.source, session.rig = source, rig
            session.rig_was_hidden, session.rig_was_posing = hidden, rig_was_posing
            session.group_name = group_name
            session.selection.clear()
            for obj in selection:
                session.selection.add().object = obj
            if rig.data.pose_position == 'REST':
                rig.data.pose_position = 'POSE'
            if view:
                view.overlay.show_bones = True
        else:
            if session.controls_auto_shown:
                set_controls_visible(rig, False)
            group = source.vertex_groups.get(session.group_name)
            if group:
                source.vertex_groups.active_index = group.index
            if session.rig_was_hidden:
                rig.hide_set(True, view_layer=layer)
            layer.property_unset("skin_pose_session")
        return {'FINISHED'}


class PAINT_OT_skin_front(PaintRigTool, Operator):
    bl_idname = "paint.skin_front"
    bl_label = "Bones In Front"
    bl_description = "Toggle the bound armature in front of geometry"
    bl_options = {'UNDO'}

    def execute(self, context):
        rig = skin.rig_modifier(context.active_object).object
        if not rig.is_editable:
            return {'CANCELLED'}
        rig.show_in_front = not rig.show_in_front
        if rig.show_in_front:
            if context.view_layer.objects.get(rig.name):
                rig.hide_set(False)
            for area in context.screen.areas:
                if area.type == 'VIEW_3D':
                    area.spaces.active.overlay.show_bones = True
        return {'FINISHED'}


class PAINT_OT_skin_closest(LayerTool, Operator):
    bl_idname = "paint.skin_closest"
    bl_label = "Assign from Closest Joint"
    bl_options = {'REGISTER', 'UNDO'}
    scope: EnumProperty(name="Joints", items=[('ALL', "All Deform Bones", ""), ('SELECTED', "Selected Bones", "")])

    def execute(self, context):
        obj = context.active_object
        layer = skin.current_layer(obj.skin_layers)
        if (error := skin.brush_error(obj)) or layer.is_group:
            self.report({'WARNING'}, error or "Choose a paint layer")
            return {'CANCELLED'}
        rig = skin.rig_modifier(obj).object
        bones = [bone for bone in rig.data.bones if bone.use_deform and
                 (self.scope == 'ALL' or rig.pose.bones[bone.name].select)]
        indices = np.flatnonzero(skin.paintable_vertices(obj.data))
        if not bones or not len(indices):
            self.report({'WARNING'}, "Choose deform bones and paintable vertices")
            return {'CANCELLED'}
        skin.unique_storage(obj)
        tree = KDTree(len(bones))
        for i, bone in enumerate(bones):
            tree.insert(rig.matrix_world @ bone.head_local, i)
        tree.balance()
        matrix = obj.matrix_world
        nearest = np.array([tree.find(matrix @ obj.data.vertices[int(i)].co)[1] for i in indices])
        prefix = skin.layer_key(obj.skin_layers, layer) + "_"
        targets = {group_for_bone(obj, bones[j].name).skin_channel: j for j in np.unique(nearest)}
        for group in skin.channels(obj):
            key = prefix + str(group.skin_channel)
            if key in obj.data.attributes or group.skin_channel in targets:
                weights = skin.read_values(obj.data, key)
                weights[indices] = nearest == targets.get(group.skin_channel, -1)
                skin.write_values(obj.data, key, weights)
        skin.composite(obj)
        return {'FINISHED'}


def current_mirror_target(obj):
    group = next((g for g in skin.channels(obj) if g.skin_channel == obj.skin_layers.influence), None)
    if group is None:
        raise ValueError("Choose a deform bone to mirror")
    name = mirror_name(obj, group)
    return group, name


def mirror_one_channel(obj, prefix, source, counterpart, vertices, reflected):
    """Mirror the entire active influence, including weights painted across the plane."""
    mesh = obj.data
    target = group_for_bone(obj, counterpart)
    source_key = prefix + str(source.skin_channel)
    target_key = prefix + str(target.skin_channel)
    source_values = skin.read_values(mesh, source_key)
    target_values = skin.read_values(mesh, target_key)
    original = source_values[vertices]
    mirrored = source_values[reflected]
    # Both sides must agree even if the source spills heavily across the plane.
    # If the pair alone exceeds capacity, preserve their ratio on both vertices.
    divisor = np.maximum(1., original + mirrored)
    original, mirrored = original / divisor, mirrored / divisor
    make_mirror_room(obj, prefix, vertices, original + mirrored, {source.skin_channel, target.skin_channel})
    source_values[vertices], target_values[vertices] = original, mirrored
    skin.write_values(mesh, source_key, source_values)
    skin.write_values(mesh, target_key, target_values)


def make_mirror_room(obj, prefix, vertices, reserved, channels):
    mesh = obj.data
    other_keys = [prefix + str(g.skin_channel) for g in skin.channels(obj)
                  if g.skin_channel not in channels and prefix + str(g.skin_channel) in mesh.attributes]
    if other_keys:
        total = sum(skin.read_values(mesh, key)[vertices] for key in other_keys)
        room = np.maximum(0., 1 - reserved)
        over = total > room
        if np.any(over):
            scale = room[over] / total[over]
            for key in other_keys:
                values = skin.read_values(mesh, key)
                values[vertices[over]] *= scale
                skin.write_values(mesh, key, values)


def mirror_layer_fields(mesh, fields, vertices, reflected, blend, default=0.):
    # Read every source before writing either side. A zero/absent input must
    # replace old destination weights just as a positive input does.
    samples = {key: skin.read_values(mesh, key, default)[reflected] for key in fields.values()}
    for target, source in fields.items():
        values = skin.read_values(mesh, target, default)
        values[vertices] = (1 - blend) * values[vertices] + blend * samples[source]
        skin.write_values(mesh, target, values)


def mirror_layers(state):
    active = skin.current_layer(state)
    return [layer for layer in state.layers if layer.selected] if active.selected else [active]


def mirror_native_groups(obj, scope, direction, seam_width):
    mod = skin.rig_modifier(obj)
    bones = mod.object.data.bones if mod else None
    other = "_paint_other_groups" in obj
    excluded = skin.deform_bone_names(obj) if other else set()
    groups = [obj.vertex_groups.active] if scope == 'CURRENT' else list(obj.vertex_groups)
    sources = [g for g in groups if g and g.name not in excluded and (other or scope == 'CURRENT' or bones is None or
               (g.name in bones and bones[g.name].use_deform))]
    x, pairs = mirror_geometry(obj.data)
    ids = np.flatnonzero(pairs >= 0)
    if not sources or not len(ids):
        raise ValueError("No vertex groups or matching vertices across local X")
    weights = skin.native_weights(obj, {g.index: g.name for g in obj.vertex_groups})
    zero = np.zeros(len(x), dtype=np.float32)
    delta = x[ids] - x[pairs[ids]]
    if direction == 'NEGATIVE':
        delta = -delta
    blend = (np.clip(.5 - delta / seam_width, 0., 1.) if seam_width else .5 - .5 * np.sign(delta))
    targets = {}
    for g in sources:
        name = mirror_name(obj, g) if not other and bones is not None and g.name in bones else bpy.utils.flip_name(g.name)
        if name in excluded:
            continue
        targets[name] = g.name
        if scope == 'ALL':
            targets.setdefault(g.name, name)
    changed = False
    for name, source in targets.items():
        group = obj.vertex_groups.get(name)
        if group and group.lock_weight:
            continue
        original = weights.get(name, zero)[ids]
        reflected = weights.get(source, zero)[pairs[ids]]
        values = (reflected if direction == 'FLIP' or (scope == 'CURRENT' and name != source)
                  else original + blend * (reflected - original))
        differences = np.flatnonzero(values != original)
        if not len(differences):
            continue
        if group is None:
            group = obj.vertex_groups.new(name=name)
        for i in differences:
            if values[i] > 0:
                group.add([int(ids[i])], float(values[i]), 'REPLACE')
            else:
                group.remove([int(ids[i])])
        changed = True
    if changed:
        obj.data.update()
    return changed


class PAINT_OT_skin_mirror(LayerTool, Operator):
    bl_idname = "paint.skin_mirror"
    bl_label = "Mirror"
    bl_description = "Mirror weights or masks on the selected layers"
    bl_options = {'REGISTER', 'UNDO'}
    scope: EnumProperty(name="Bones", items=[
        ('ALL', "All Bones", "Copy the full weight distribution of this layer"),
        ('CURRENT', "Current Bone", "Copy the entire active influence to its counterpart, including across the seam"),
    ])
    direction: EnumProperty(name="Direction", items=[
        ('POSITIVE', "Left to Right (+X to -X)", ""),
        ('NEGATIVE', "Right to Left (-X to +X)", ""),
        ('FLIP', "Flip Both Sides", "Exchange both sides from their original values"),
    ])

    seam_width: FloatProperty(name="Seam Width", subtype='DISTANCE', min=0, default=.001,
                              precision=4, description="Blend across the local X plane in mesh units")

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (obj and obj.type == 'MESH' and obj.mode in {'OBJECT', 'WEIGHT_PAINT'} and
                obj.is_editable and obj.data.is_editable and
                (LayerTool.poll(context) if "_skin_source" in obj else bool(obj.vertex_groups)))

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self, width=360, confirm_text="Mirror")

    def draw(self, context):
        obj = context.active_object
        if "_skin_source" not in obj:
            if "_paint_other_groups" in obj:
                row = self.layout.row(align=True)
                row.prop_enum(self, "scope", 'ALL', text="All Groups")
                row.prop_enum(self, "scope", 'CURRENT', text="Current Group")
            else:
                self.layout.prop(self, "scope", expand=True)
            self.layout.prop(self, "direction")
            if self.direction != 'FLIP':
                self.layout.prop(self, "seam_width")
            return
        state = obj.skin_layers
        layers = mirror_layers(state)
        layout = self.layout
        if len(layers) == 1:
            layer = layers[0]
            layout.label(text=layer.name, icon='FILE_FOLDER' if layer.is_group else 'MOD_VERTEX_WEIGHT')
        else:
            layout.label(text=f"{len(layers)} selected layers")
        if all(layer.is_group for layer in layers) or state.target == 'MASK':
            layout.label(text="Layer Mask", icon='MOD_MASK')
        else:
            layout.row(align=True).prop(self, "scope", expand=True)
            if self.scope == 'CURRENT':
                try:
                    source, counterpart = current_mirror_target(obj)
                except ValueError as exc:
                    layout.label(text=str(exc), icon='INFO')
                    return
                layout.label(text=f"{source.name} → {counterpart}", icon='BONE_DATA')
                if counterpart != source.name and not any(layer.is_group for layer in layers):
                    return
        layout.prop(self, "direction", text="Direction")
        if self.direction != 'FLIP':
            layout.prop(self, "seam_width")

    def execute(self, context):
        obj = context.active_object
        if "_skin_source" not in obj:
            try:
                changed = mirror_native_groups(obj, self.scope, self.direction, self.seam_width)
            except ValueError as exc:
                self.report({'WARNING'}, str(exc))
                return {'CANCELLED'}
            if not changed:
                self.report({'INFO'}, "No unlocked weights changed")
            return {'FINISHED'}
        state, mesh = obj.skin_layers, obj.data
        layers = mirror_layers(state)
        plans = []
        source = counterpart = None
        try:
            for layer in layers:
                if error := skin.brush_error(obj, layer):
                    raise ValueError(f"{layer.name}: {error}")
                mask = layer.is_group or state.target == 'MASK'
                single = self.scope == 'CURRENT' and not mask
                names = {}
                if single:
                    source, counterpart = current_mirror_target(obj)
                elif not mask:
                    used = skin.used_channels(obj, layer)
                    names = {g.skin_channel: mirror_name(obj, g) for g in skin.channels(obj) if g.skin_channel in used}
                plans.append((layer, mask, single, names))
        except ValueError as exc:
            self.report({'WARNING'}, str(exc))
            return {'CANCELLED'}
        x, pair = mirror_geometry(mesh)
        vertices = np.flatnonzero(pair >= 0)
        if not len(vertices):
            self.report({'WARNING'}, "No matching vertices across local X")
            return {'CANCELLED'}
        reflected = pair[vertices]
        skin.unique_storage(obj)
        if self.direction == 'FLIP':
            blend = 1.
        else:
            dx = x[vertices] - x[reflected]
            if self.direction == 'NEGATIVE':
                dx = -dx
            blend = (np.clip(.5 - dx / self.seam_width, 0., 1.) if self.seam_width
                     else .5 - .5 * np.sign(dx))
        for layer, mask, single, names in plans:
            prefix = skin.layer_key(state, layer) + "_"
            if single and counterpart != source.name:
                mirror_one_channel(obj, prefix, source, counterpart, vertices, reflected)
                continue
            if mask:
                fields = {prefix + "mask": prefix + "mask"}
            elif single:
                key = prefix + str(source.skin_channel)
                fields = {key: key}
            else:
                fields = {}
                for channel, name in names.items():
                    left = prefix + str(channel)
                    right = prefix + str(group_for_bone(obj, name).skin_channel)
                    fields[left], fields[right] = right, left
            mirror_layer_fields(mesh, fields, vertices, reflected, blend, default=1. if mask else 0.)
            if single:
                make_mirror_room(obj, prefix, vertices, skin.read_values(mesh, key)[vertices], {source.skin_channel})
        skin.composite(obj)
        self.report({'INFO'}, "Mirrored %d matched vertices; %d unmatched" % (len(vertices), np.sum(pair < 0)))
        return {'FINISHED'}


class PAINT_OT_skin_pick_pose_influence(LayerTool, Operator):
    bl_idname = "paint.skin_pick_pose_influence"
    bl_label = "Pick Skin Layer Influence"
    bl_description = "Click a pose bone to make it the active Skin Tools paint influence"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        if (context.mode != 'PAINT_WEIGHT' or not context.area or context.area.type != 'VIEW_3D'
                or not context.region or context.region.type != 'WINDOW'):
            return False
        obj = context.active_object
        return "_paint_other_groups" in obj or LayerTool.poll(context)

    def invoke(self, context, event):
        obj = context.active_object
        if "_paint_other_groups" in obj:
            result = pick_surface_influence(context, event, False, self.report)
            return {'CANCELLED'} if result == {'RUNNING_MODAL'} else result
        rig = skin.rig_modifier(obj).object
        bone = context.region_data.pick_deform_bone(rig, (event.mouse_region_x, event.mouse_region_y))
        if bone is None:
            return {'CANCELLED'}
        skin.select_influence(obj, bone)
        return {'FINISHED'}


class PAINT_OT_skin_pick(LayerTool, Operator):
    bl_idname = "paint.skin_pick"
    bl_label = "Pick Bone from Surface"
    bl_description = "Click the mesh to select the strongest interpolated influence"
    bl_options = {'UNDO', 'BLOCKING'}
    sample_weight: BoolProperty(options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (obj and obj.type == 'MESH' and obj.is_editable and
                (LayerTool.poll(context) if "_skin_source" in obj else obj.mode == 'WEIGHT_PAINT'))

    @classmethod
    def description(cls, context, properties):
        if properties.sample_weight:
            return "Set the brush weight from the current preview channel at the clicked surface point"
        return cls.bl_description

    def invoke(self, context, event):
        context.window.cursor_modal_set('EYEDROPPER')
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        context.window.cursor_modal_restore()

    def modal(self, context, event):
        if event.type in {'RIGHTMOUSE', 'ESC'}:
            self.cancel(context)
            return {'CANCELLED'}
        if event.type != 'LEFTMOUSE' or event.value != 'PRESS':
            return {'RUNNING_MODAL'}
        result = (pick_surface_influence(context, event, self.sample_weight, self.report)
                  if self.poll(context) else {'CANCELLED'})
        if result != {'RUNNING_MODAL'}:
            self.cancel(context)
        return result


def pick_surface_influence(context, event, sample_weight, report):
    from bpy_extras.view3d_utils import region_2d_to_origin_3d, region_2d_to_vector_3d
    from mathutils.interpolate import poly_3d_calc
    obj = context.active_object
    for area in context.screen.areas:
        if area.type != 'VIEW_3D':
            continue
        r = next((r for r in area.regions if r.type == 'WINDOW' and
                  r.x <= event.mouse_x < r.x + r.width and r.y <= event.mouse_y < r.y + r.height), None)
        if r is None:
            continue
        xy = (event.mouse_x - r.x, event.mouse_y - r.y)
        with context.temp_override(area=area, region=r):
            view = context.region_data
            ob = obj.evaluated_get(context.evaluated_depsgraph_get())
            inv = ob.matrix_world.inverted_safe()
            origin = region_2d_to_origin_3d(r, view, xy)
            ray = region_2d_to_vector_3d(r, view, xy)
            # Object.ray_cast returns an original polygon index. Sample attributes on
            # the actual evaluated triangle, including when subdivision adds vertices.
            from mathutils.bvhtree import BVHTree
            mesh = ob.data
            mesh.calc_loop_triangles()
            triangles = [tri.vertices[:] for tri in mesh.loop_triangles]
            if not triangles:
                continue
            tree = BVHTree.FromPolygons([v.co for v in mesh.vertices], triangles, all_triangles=True)
            point, _, face, _ = tree.ray_cast(inv @ origin, inv.to_3x3() @ ray)
            if face is None:
                continue
            ids = triangles[face]
            coords = [mesh.vertices[i].co for i in ids]
            factors = poly_3d_calc(coords, point)
            if "_skin_source" not in obj:
                weights = {}
                for vertex, factor in zip(ids, factors):
                    for member in mesh.vertices[vertex].groups:
                        weights[member.group] = weights.get(member.group, 0.) + factor * member.weight
                if sample_weight:
                    settings = context.tool_settings.weight_paint
                    brush = settings.brush
                    if not brush or not obj.vertex_groups.active:
                        report({'WARNING'}, "Select a weight paint brush and an active vertex group")
                        return {'CANCELLED'}
                    owner = settings.unified_paint_settings if brush.use_unified_weight else brush
                    if ("_paint_other_groups" in obj and
                            obj.vertex_groups.active.name in skin.deform_bone_names(obj)):
                        return {'CANCELLED'}
                    owner.weight = max(0., min(1., weights.get(obj.vertex_groups.active_index, 0.)))
                else:
                    rigs = skin.weight_rigs(obj)
                    other = "_paint_other_groups" in obj
                    for index in sorted(weights, key=weights.get, reverse=True):
                        if weights[index] <= 0 or index >= len(ob.vertex_groups):
                            continue
                        name = ob.vertex_groups[index].name
                        group = obj.vertex_groups.get(name)
                        rig = next((r for r in rigs if name in r.data.bones and r.data.bones[name].use_deform), None)
                        if other:
                            if group and rig is None:
                                obj.vertex_groups.active_index = group.index
                                break
                            continue
                        if rig and group:
                            obj.vertex_groups.active_index = group.index
                            if rig.is_editable and rig.data.is_editable:
                                for pb in rig.pose.bones:
                                    pb.select = pb.name == name
                                rig.data.bones.active = rig.data.bones[name]
                            break
                    else:
                        report({'INFO'}, "No non-bone group influences this surface point" if other
                                    else "No bone influences this surface point")
                        return {'RUNNING_MODAL'}
                return {'FINISHED'}
            state = obj.skin_layers
            if sample_weight:
                key = obj["_skin_preview"]
                attr = mesh.attributes.get(key)
                if attr:
                    a, b, c = (attr.data[i].value for i in ids)
                    # Affine interpolation preserves constant weights exactly,
                    # even if float barycentric coordinates sum to just under one.
                    state.value = a + factors[1] * (b - a) + factors[2] * (c - a)
                else:
                    state.value = float(key.endswith("_mask"))
                return {'FINISHED'}
            layer = skin.current_layer(state)
            prefix = state.prefix + "_r" if state.display == 'FINAL' or layer.is_group else skin.layer_key(state, layer) + "_"
            strongest, best = None, 0.0
            for group in skin.channels(obj):
                attr = ob.data.attributes.get(prefix + str(group.skin_channel))
                if attr:
                    value = sum(f * attr.data[i].value for f, i in zip(factors, ids))
                    if value > best:
                        strongest, best = group.name, value
            if strongest:
                skin.select_influence(obj, skin.rig_modifier(obj).object.data.bones[strongest])
                return {'FINISHED'}
            report({'INFO'}, "No bone influences this surface point")
            return {'RUNNING_MODAL'}
    report({'INFO'}, "Click the active mesh in the 3D Viewport")
    return {'RUNNING_MODAL'}


def register():
    bpy.app.handlers.load_pre.append(clear_weight_clipboard)
    bpy.types.ViewLayer.skin_pose_session = PointerProperty(type=SkinPoseSession)


def unregister():
    _mirror_geometry.cache_clear()
    bpy.app.handlers.load_pre.remove(clear_weight_clipboard)
    clear_weight_clipboard(None)
    del bpy.types.ViewLayer.skin_pose_session


classes = (PAINT_OT_skin_toggle_influence, PAINT_OT_skin_bone_weights, SkinPoseSelection, SkinPoseSession, PAINT_OT_skin_switch_pose, PAINT_OT_skin_reparent, PAINT_OT_skin_rest_pose, PAINT_OT_skin_front, PAINT_OT_skin_closest, PAINT_OT_skin_mirror, PAINT_OT_skin_pick_pose_influence, PAINT_OT_skin_pick)
