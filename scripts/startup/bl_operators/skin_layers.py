# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Layered skin authoring. Point attributes follow the mesh through deformation.
Only the Armature selected during initialization consumes the composite channels.
"""

import uuid

import bpy
import numpy as np
from bpy.props import (
    BoolProperty, CollectionProperty, EnumProperty, FloatProperty,
    IntProperty, PointerProperty, StringProperty,
)
from bpy.types import Operator, PropertyGroup

from .skin_layers_storage import (
    active_topology_error, channels, clear_topology_check, copy_marker, deform_bone_names, invalidate_mesh_topology,
    layer_key, original_vertex_order, read_values, rig_modifier,
    token, topology_error, unique_storage, weight_rigs, write_values,
)


def current_layer(state):
    return state.layers[min(state.index, len(state.layers) - 1)] if state.layers else None


def children(state, parent=""):
    return [item for item in state.layers if item.parent_key == parent]


def subtree(state, item):
    yield item
    for child in children(state, item.key):
        yield from subtree(state, child)


def layer_index(state, key):
    return next(i for i, item in enumerate(state.layers) if item.key == key)


_influences = {}


@bpy.app.handlers.persistent
def clear_influence_cache(*_):
    _influences.clear()


def used_channels(obj, layer):
    cache_key = (obj.session_uid, obj.data.session_uid, layer.key)
    if cache_key not in _influences:
        if layer.is_group:
            used = set()
            for child in children(obj.skin_layers, layer.key):
                used.update(used_channels(obj, child))
        else:
            prefix = layer_key(obj.skin_layers, layer) + "_"
            used = {int(name[len(prefix):]) for name in obj.data.attributes.keys()
                    if name.startswith(prefix) and name[len(prefix):].isdigit()
                    and np.any(read_values(obj.data, name) > 0)}
        _influences[cache_key] = used
    return _influences[cache_key]


def update_preview(self, context):
    obj = self.id_data
    state = obj.skin_layers
    layer = current_layer(state)
    if not layer or "_skin_source" not in obj:
        return
    if state.display == 'MASK' or (state.display in {'LAYER', 'AUTO'} and (state.target == 'MASK' or layer.is_group)):
        key = layer_key(state, layer) + "_mask"
    elif state.display in {'FINAL', 'AUTO'}:
        key = state.prefix + "_r" + str(state.influence)
    else:
        key = layer_key(state, layer) + "_" + str(state.influence)
    obj["_skin_preview"] = key
    obj["_skin_active_channel"] = state.influence
    obj.data.update_gpu_tag()
    obj.update_tag(refresh={'DATA'})


def layer_contribution(weights, mix, group_coverage=None):
    """Weights and occupied capacity after applying this layer's mask and opacity."""
    if group_coverage is not None:
        return {j: w * mix for j, w in weights.items()}, mix * group_coverage
    total = sum(weights.values())
    factor = mix / np.maximum(1.0, total)
    return {j: w * factor for j, w in weights.items()}, mix * np.minimum(1.0, total)


def stack_contributions(obj, layers, joint_ids):
    mesh = obj.data
    for layer in layers:
        if not layer.enabled or layer.opacity <= 0:
            continue
        prefix = layer_key(obj.skin_layers, layer) + "_"
        if layer.is_group:
            weights, coverage = compose_stack(obj, children(obj.skin_layers, layer.key), joint_ids)
        else:
            coverage = None
            weights = {j: read_values(mesh, prefix + str(j)) for j in joint_ids
                       if mesh.attributes.get(prefix + str(j)) is not None}
        if weights:
            mix = layer.opacity * read_values(mesh, prefix + "mask", 1)
            yield layer_contribution(weights, mix, coverage)


def mix_contributions(layers, count, initial_coverage=None):
    # ngSkinTools fills spare capacity first. Attenuate what is already in the
    # stack only when its sum with the incoming contribution would exceed one.
    occupied = np.zeros(count, dtype=np.float32) if initial_coverage is None else initial_coverage
    passes = []
    for weights, coverage in layers:
        keep = np.ones(count, dtype=np.float32)
        np.divide(1 - coverage, occupied, out=keep, where=(occupied + coverage > 1) & (occupied > 0))
        passes.append((weights, keep))
        occupied = np.minimum(1.0, occupied + coverage)
    # Apply each lower layer's accumulated attenuation once per channel.
    result = {}
    gain = np.ones(count, dtype=np.float32)
    for weights, keep in reversed(passes):
        for joint, values in weights.items():
            contribution = values * gain
            if joint in result:
                result[joint] += contribution
            else:
                result[joint] = contribution
        gain *= keep
    return result, occupied


def compose_stack(obj, layers, joint_ids):
    return mix_contributions(stack_contributions(obj, layers, joint_ids), len(obj.data.vertices))


def muted_channels(obj):
    return {int(key) for key in obj.get("_skin_muted", {})}


def composite(obj):
    clear_influence_cache()
    state = obj.skin_layers
    mesh = obj.data
    ids = {g.skin_channel for g in channels(obj)} - muted_channels(obj)
    results, _ = compose_stack(obj, children(state), ids)
    result_prefix = state.prefix + "_r"
    for key in tuple(mesh.attributes.keys()):
        if key.startswith(result_prefix) and key[len(result_prefix):].isdigit():
            if int(key[len(result_prefix):]) not in results:
                mesh.attributes.remove(mesh.attributes[key])
    for j, values in results.items():
        write_values(mesh, result_prefix + str(j), values)
    obj["_skin_mix_version"] = 3
    update_preview(state, None)
    mesh.update()


def on_mix_changed(self, context):
    obj = self.id_data
    if obj.skin_layers.prefix and not active_topology_error(obj):
        unique_storage(obj)
        composite(obj)


class SkinWeightLayer(PropertyGroup):
    selected: BoolProperty(options={'HIDDEN'})
    parent_key: StringProperty()
    is_group: BoolProperty()
    restore_leaf: BoolProperty()  # A painted layer acts as a group while it has children.
    expanded: BoolProperty(name="Show Children", default=True)
    key: StringProperty()
    enabled: BoolProperty(name="Visible", default=True, update=on_mix_changed)
    opacity: FloatProperty(name="Opacity", subtype='FACTOR', default=1, min=0, max=1,
                           update=on_mix_changed)


def select_bone_row(state, context):
    obj = state.id_data
    mod = rig_modifier(obj)
    if mod and "_skin_source" in obj and not active_topology_error(obj) and state.bone_index < len(mod.object.data.bones):
        select_influence(obj, mod.object.data.bones[state.bone_index])


def select_influence(obj, bone):
    if not bone.use_deform:
        return
    from .skin_layers_tools import group_for_bone
    group = group_for_bone(obj, bone.name)
    rig = rig_modifier(obj).object
    if rig.is_editable:
        for pb in rig.pose.bones:
            pb.select = pb.name == bone.name
        if rig.data.is_editable:
            rig.data.bones.active = bone
    obj.skin_layers.influence = group.skin_channel
    obj.skin_layers["bone_index"] = rig_modifier(obj).object.data.bones.find(bone.name)


def ensure_paint_influence(obj, groups):
    if any(g.skin_channel == obj.skin_layers.influence for g in groups):
        return groups
    bones = rig_modifier(obj).object.data.bones
    bone = bones.active
    if not bone or not bone.use_deform:
        bone = next((b for b in bones if b.use_deform), None)
    if bone:
        select_influence(obj, bone)
        return channels(obj)
    return []


PREVIEW_PRESETS = (
    ('LINEAR', "Linear", 1.0, 1.0),
    ('LOW', "Low Weights", 0.5, 1.0),
    ('TRACE', "Trace Weights (0-0.1)", 0.5, 0.1),
    ('HIGH', "High Weights", 2.0, 1.0),
)


class PAINT_OT_skin_preview_preset(Operator):
    bl_idname = "paint.skin_preview_preset"
    bl_label = "Weight Display Preset"
    bl_options = {'UNDO'}

    preset: EnumProperty(items=[(key, label, "") for key, label, _, _ in PREVIEW_PRESETS])

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and obj.is_editable and "_skin_source" in obj and not active_topology_error(obj))

    def execute(self, context):
        state = context.active_object.skin_layers
        for key, _, exponent, white in PREVIEW_PRESETS:
            if self.preset == key:
                state.preview_exponent, state.preview_white = exponent, white
                break
        return {'FINISHED'}


def update_display_mapping(self, context):
    self.id_data.update_tag()


# Radius and target weight are saved per mesh object. Undoing a
# stroke should preserve these settings for the next stroke.
_brush_settings = {}


def redraw_brush_settings(self, context):
    # A sample initiated in the Weight Layers editor also changes the value
    # shown in the 3D View's tool header, which has its own redraw cycle.
    for window in context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == 'VIEW_3D':
                for region in area.regions:
                    if region.type in {'TOOL_HEADER', 'WINDOW'}:
                        region.tag_redraw()


def remember_brush_settings(self, context):
    _brush_settings[self.id_data.session_uid] = (self.radius, self.value)
    redraw_brush_settings(self, context)


@bpy.app.handlers.persistent
def restore_brush_settings(_):
    if _brush_settings:
        for obj in bpy.data.objects:
            saved = _brush_settings.get(obj.session_uid)
            if saved is not None and obj.is_editable:
                radius, value = saved
                if obj.skin_layers.radius != radius:
                    obj.skin_layers.radius = radius
                if obj.skin_layers.value != value:
                    obj.skin_layers.value = value


@bpy.app.handlers.persistent
def clear_brush_settings(_):
    _brush_settings.clear()


def native_bone_index(state):
    if state.id_data.type != 'ARMATURE':
        return -1
    bones = state.id_data.data.bones
    return bones.find(bones.active.name) if bones.active else -1


def paint_group_index(state):
    return state.id_data.vertex_groups.active_index


def set_paint_group_index(state, value):
    obj = state.id_data
    if not 0 <= value < len(obj.vertex_groups):
        return
    group = obj.vertex_groups[value]
    other = "_paint_other_groups" in obj
    if (group.name not in deform_bone_names(obj)) != other:
        return
    obj.vertex_groups.active_index = value
    if not other:
        for rig in weight_rigs(obj):
            bone = rig.data.bones.get(group.name)
            if bone and bone.use_deform and rig.is_editable and rig.data.is_editable:
                for pb in rig.pose.bones:
                    pb.select = pb.name == group.name
                rig.data.bones.active = bone
                break


def set_native_bone_index(state, value):
    rig = state.id_data
    obj = bpy.context.active_object
    if not obj or obj.type != 'MESH' or "_skin_source" in obj or "_paint_other_groups" in obj:
        return
    if rig not in weight_rigs(obj) or not 0 <= value < len(rig.data.bones):
        return
    bone = rig.data.bones[value]
    if not bone.use_deform or not obj.is_editable or not obj.data.is_editable or obj.mode == 'EDIT':
        return
    group = obj.vertex_groups.get(bone.name) or obj.vertex_groups.new(name=bone.name)
    obj.vertex_groups.active_index = group.index
    if rig.is_editable and rig.data.is_editable:
        for pb in rig.pose.bones:
            pb.select = pb.name == bone.name
        rig.data.bones.active = bone


class SkinWeightSettings(PropertyGroup):
    paint_group_index: IntProperty(get=paint_group_index, set=set_paint_group_index, options={'HIDDEN'})
    native_bone_index: IntProperty(get=native_bone_index, set=set_native_bone_index, options={'HIDDEN'})
    native_group: StringProperty()
    other_group: StringProperty()
    transfer_source: PointerProperty(name="Source Mesh", type=bpy.types.Object, options={'SKIP_SAVE'},
                                     poll=lambda self, obj: obj != self.id_data and obj.type == 'MESH'
                                     and ("_skin_source" not in self.id_data or rig_modifier(obj) is not None))
    prefix: StringProperty()
    vertex_count: IntProperty()
    native_tool: StringProperty(default="builtin.brush")
    layers: CollectionProperty(type=SkinWeightLayer)
    index: IntProperty(min=0, update=update_preview)
    bone_index: IntProperty(min=0, update=select_bone_row)
    influence: IntProperty(min=0, update=update_preview)
    only_influenced: BoolProperty(name="Influenced Only", description="Show bones with a positive authored weight in this layer")
    search: StringProperty(name="Filter Bones", options={'TEXTEDIT_UPDATE'})
    target: EnumProperty(name="Paint Target", items=[
        ('WEIGHT', "Weight", "Paint joint weights"), ('MASK', "Mask", "Paint layer coverage")],
        update=update_preview)
    display: EnumProperty(name="Preview", default='LAYER', items=[
        ('LAYER', "Layer Only", "Weights authored on the selected layer"),
        ('MASK', "Layer Mask", "Mask of the selected layer"),
        ('FINAL', "Stack Result", "Composited weights used for deformation"),
        ('AUTO', "Paint Result", "Show the stack result for weights and the active mask for mask painting")],
        update=update_preview)
    preview_exponent: FloatProperty(name="Exponent", default=0.5, min=0.1, max=4, precision=2,
                                    description="Lower values brighten small weights", update=update_display_mapping)
    preview_white: FloatProperty(name="White Point", default=1, min=0.001, max=1, precision=3,
                                 description="Weight displayed at full intensity", update=update_display_mapping)
    use_active_weight_ramp: BoolProperty(name="Active Bone Color Ramp", update=update_display_mapping,
                                         description="Show the current bone's weight using the weight paint gradient")
    show_vertex_weights: BoolProperty(name="Vertex Weight Values", update=update_display_mapping,
                                      description="Show numeric weights at mesh vertices; zoom in to separate labels")
    brush: EnumProperty(name="Brush", items=[
        ('REPLACE', "Replace", ""), ('ADD', "Add", ""), ('SCALE', "Scale", ""), ('SMOOTH', "Smooth", ""),
        ('HARD', "Hard Replace", "Set every vertex inside the radius to the target value in one dab")])
    brush_area: EnumProperty(name="Brush Area", default='SURFACE', items=[
        ('SURFACE', "Surface", "Paint connected vertices around the hit face"),
        ('VOLUME', "Volume", "Paint vertices on any shell of this mesh inside the 3D brush sphere")])
    value: FloatProperty(name="Weight", default=1, min=0, max=1, update=remember_brush_settings)
    strength: FloatProperty(name="Strength", default=1.0, min=0, max=1)
    radius: IntProperty(name="Radius", subtype='PIXEL', min=1, max=2000, default=50, update=remember_brush_settings)
    box_depth: EnumProperty(name="Box Fill Depth", items=(
        ('VIEW', "Follow Viewport", "Use the viewport X-Ray setting"),
        ('VISIBLE', "Visible Only", "Fill visible vertices"),
        ('THROUGH', "Select Through", "Fill front and back vertices inside the box")), default='VIEW')


def add_layer(obj, name, parent="", group=False):
    state = obj.skin_layers
    layer = state.layers.add()
    layer.name = name
    layer.key = token()
    layer.parent_key = parent
    layer.is_group = group
    write_values(obj.data, layer_key(state, layer) + "_mask",
                 np.ones(len(obj.data.vertices), dtype=np.float32))
    state.index = len(state.layers) - 1
    return layer


def assign_channel(group, used):
    while not group.skin_channel or group.skin_channel in used:
        group.skin_channel = int(uuid.uuid4().hex[:7], 16)
    used.add(group.skin_channel)


def native_weights(obj, groups):
    weights = {}
    for vertex in obj.data.vertices:
        for membership in vertex.groups:
            if membership.group in groups and membership.weight:
                key = groups[membership.group]
                if key not in weights:
                    weights[key] = np.zeros(len(obj.data.vertices), dtype=np.float32)
                weights[key][vertex.index] = membership.weight
    return weights


def initialize(obj, mod, *, include_base=True):
    state = obj.skin_layers
    mesh = obj.data
    state.prefix = ".skin_" + token()
    state.vertex_count = len(mesh.vertices)
    copy_marker(mesh, None, state.prefix)
    used = set()
    groups = {}
    for group in obj.vertex_groups:
        bone = mod.object.data.bones.get(group.name)
        if bone and bone.use_deform:
            assign_channel(group, used)
            groups[group.index] = group.skin_channel
    if include_base:
        base = add_layer(obj, "Base")
        for channel, values in native_weights(obj, groups).items():
            write_values(mesh, layer_key(state, base) + "_" + str(channel), values)
    state.influence = groups.get(obj.vertex_groups.active_index, next(iter(groups.values()), 0))
    chosen = next((g for g in obj.vertex_groups if g.skin_channel == state.influence and state.influence), None)
    if chosen:
        state["bone_index"] = mod.object.data.bones.find(chosen.name)
    obj["_skin_modifier"] = mod.persistent_uid
    obj["_skin_vertex_count"] = state.vertex_count
    obj["_skin_armature"] = mod.object


def activate_paint_tool(context, obj, layered):
    if context.mode != 'PAINT_WEIGHT' or not context.screen:
        return
    view = next((a for a in context.screen.areas if a.type == 'VIEW_3D'), None)
    if view is None:
        return
    with context.temp_override(area=view, region=next(r for r in view.regions if r.type == 'WINDOW')):
        current = context.workspace.tools.from_space_view3d_mode('PAINT_WEIGHT', create=False)
        if layered and current and current.idname != "builtin.skin_layer_brush":
            obj.skin_layers.native_tool = current.idname
        tool = "builtin.skin_layer_brush" if layered else obj.skin_layers.native_tool
        bpy.ops.wm.tool_set_by_id(name=tool, space_type='VIEW_3D')


def select_remembered_weight_group(obj, *, other):
    state = obj.skin_layers
    bones = deform_bone_names(obj)
    candidates = {g.name: g for g in obj.vertex_groups if (g.name not in bones) == other}
    preferred = state.other_group if other else state.native_group
    group = candidates.get(preferred) or next(iter(candidates.values()), None)
    if group is None:
        if other:
            group = new_other_group(obj)
        elif bones:
            group = obj.vertex_groups.new(name=next(b.name for r in weight_rigs(obj)
                                                    for b in r.data.bones if b.use_deform))
        else:
            group = obj.vertex_groups.get(preferred)
    if group:
        obj.vertex_groups.active_index = group.index


def set_other_group_paint(context, obj, enabled):
    if enabled == ("_paint_other_groups" in obj):
        return
    state = obj.skin_layers
    group = obj.vertex_groups.active
    if enabled:
        if "_skin_source" in obj:
            obj["_skin_deform_source"] = obj["_skin_source"]
        elif group:
            state.native_group = group.name
        obj["_paint_other_groups"] = True
        for key in ("_skin_source", "_skin_preview", "_skin_active_channel"):
            if key in obj:
                del obj[key]
        select_remembered_weight_group(obj, other=True)
    else:
        if group and group.name not in deform_bone_names(obj):
            state.other_group = group.name
        del obj["_paint_other_groups"]
        if "_skin_deform_source" in obj:
            obj["_skin_source"] = obj["_skin_deform_source"]
            del obj["_skin_deform_source"]
            if not topology_error(obj):
                update_preview(state, context)
        else:
            select_remembered_weight_group(obj, other=False)
    activate_paint_tool(context, obj, "_skin_source" in obj)
    obj.data.update()
    obj.update_tag(refresh={'DATA'})


class PAINT_OT_skin_toggle_other_groups(Operator):
    bl_idname = "paint.skin_toggle_other_groups"
    bl_label = "Paint Non-Bone Groups"
    bl_description = "Paint non-bone vertex groups while keeping the current skinning source"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and obj.is_editable and obj.data.is_editable and obj.mode != 'EDIT')

    def execute(self, context):
        obj = context.active_object
        set_other_group_paint(context, obj, "_paint_other_groups" not in obj)
        return {'FINISHED'}


class PAINT_OT_skin_source(Operator):
    bl_idname = "paint.skin_source"
    bl_label = "Weight Paint Source"
    bl_options = {'REGISTER', 'UNDO'}
    layered: BoolProperty(default=True)
    other_groups: BoolProperty(default=False, options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj and obj.type == 'MESH' and obj.is_editable and obj.mode != 'EDIT'

    def invoke(self, context, event):
        return self.switch_source(context, offer_recovery=True)

    def execute(self, context):
        return self.switch_source(context, offer_recovery=False)

    def switch_source(self, context, *, offer_recovery):
        obj = context.active_object
        state = obj.skin_layers
        if self.other_groups:
            if not obj.data.is_editable:
                return {'CANCELLED'}
            set_other_group_paint(context, obj, True)
            return {'FINISHED'}
        if "_paint_other_groups" in obj:
            self.report({'WARNING'}, "Turn off Non-Bone Groups before switching the skinning source")
            return {'CANCELLED'}
        group = obj.vertex_groups.active
        if group and "_skin_source" not in obj:
            state.native_group = group.name
        if not self.layered:
            for key in ("_skin_source", "_skin_preview", "_skin_active_channel"):
                if key in obj:
                    del obj[key]
            select_remembered_weight_group(obj, other=False)
        else:
            mod = rig_modifier(obj)
            if not mod or not obj.data.is_editable:
                self.report({'ERROR'}, "Select an editable mesh with one vertex-group Armature modifier")
                return {'CANCELLED'}
            if not obj.skin_layers.prefix:
                initialize(obj, mod)
            elif obj.get("_skin_modifier") != mod.persistent_uid or obj.get("_skin_armature") != mod.object:
                self.report({'ERROR'}, "Restore the original armature modifier and rig")
                return {'CANCELLED'}
            elif error := topology_error(obj):
                if offer_recovery:
                    return bpy.ops.wm.call_menu(name="WEIGHT_LAYERS_MT_recover_topology")
                self.report({'ERROR'}, error)
                return {'CANCELLED'}
            unique_storage(obj)
            obj["_skin_source"] = obj.skin_layers.prefix
            ensure_paint_influence(obj, channels(obj))
            composite(obj)
        activate_paint_tool(context, obj, self.layered)
        obj.data.update()
        obj.update_tag(refresh={'DATA'})
        return {'FINISHED'}


def new_other_group(obj):
    used = deform_bone_names(obj) | set(obj.vertex_groups.keys())
    name = "Mask"
    index = 0
    while name in used:
        index += 1
        name = f"Mask.{index:03d}"
    return obj.vertex_groups.new(name=name)


class PAINT_OT_add_other_group(Operator):
    bl_idname = "paint.add_other_weight_group"
    bl_label = "Add Non-Bone Vertex Group"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and "_paint_other_groups" in obj
                    and obj.is_editable and obj.data.is_editable and obj.mode != 'EDIT')

    def execute(self, context):
        obj = context.active_object
        obj.vertex_groups.active_index = new_other_group(obj).index
        return {'FINISHED'}


def remove_subtree(obj, root):
    state = obj.skin_layers
    keys = {item.key for item in subtree(state, root)}
    prefixes = tuple(state.prefix + "_" + key + "_" for key in keys)
    for name in tuple(obj.data.attributes.keys()):
        if name.startswith(prefixes):
            obj.data.attributes.remove(obj.data.attributes[name])
    for i in reversed(range(len(state.layers))):
        if state.layers[i].key in keys:
            state.layers.remove(i)


def make_parent_layer(layer):
    if not layer.is_group:
        layer.is_group = True
        layer.restore_leaf = True
    layer.expanded = True


def restore_empty_parent(state, key):
    if key and not children(state, key):
        parent = state.layers[layer_index(state, key)]
        if parent.restore_leaf:
            parent.is_group = parent.restore_leaf = False


def duplicate_subtree(obj, item, parent):
    state = obj.skin_layers
    key, name, opacity, enabled, group = item.key, item.name, item.opacity, item.enabled, item.is_group
    restore_leaf = item.restore_leaf
    child_keys = [child.key for child in children(state, key)]
    clone = add_layer(obj, name + " Copy", parent, group)
    clone.restore_leaf = restore_leaf
    clone_key = clone.key
    clone["opacity"], clone["enabled"] = opacity, enabled
    src, dst = state.prefix + "_" + key + "_", layer_key(state, clone) + "_"
    for attr in tuple(obj.data.attributes.keys()):
        if attr.startswith(src):
            write_values(obj.data, dst + attr[len(src):], read_values(obj.data, attr))
    for child_key in child_keys:
        duplicate_subtree(obj, state.layers[layer_index(state, child_key)], clone_key)
    return clone_key


def merge_down(obj, lower, upper):
    state = obj.skin_layers
    name, parent = lower.name, lower.parent_key
    peers = [item.key for item in children(state, parent)]
    rank = peers.index(upper.key)
    ids = {g.skin_channel for g in channels(obj)}
    _, below_coverage = compose_stack(obj, children(state, parent)[:rank - 1], ids)
    values, _ = mix_contributions(stack_contributions(obj, (lower, upper), ids),
                                  len(obj.data.vertices), initial_coverage=below_coverage)
    next_key = peers[rank + 1] if rank + 1 < len(peers) else None
    upper_key = upper.key
    remove_subtree(obj, lower)
    remove_subtree(obj, state.layers[layer_index(state, upper_key)])
    merged = add_layer(obj, name, parent)
    prefix = layer_key(state, merged) + "_"
    # The sum of the merged contributions already encodes their coverage.
    for channel, weight in values.items():
        write_values(obj.data, prefix + str(channel), weight)
    if next_key:
        destination = layer_index(state, next_key)
        state.layers.move(len(state.layers) - 1, destination)
        state.index = destination


class PAINT_OT_skin_layer_drop(Operator):
    bl_idname = "paint.skin_layer_drop"
    bl_label = "Move Weight Layers"
    bl_options = {'UNDO', 'INTERNAL'}
    source: StringProperty()
    target: StringProperty()
    position: EnumProperty(items=[('ABOVE', "Above", ""), ('BELOW', "Below", ""), ('INTO', "Into", ""),
                                 ('ROOT', "Root", "")])

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and obj.is_editable and obj.data.is_editable and "_skin_source" in obj
                    and not active_topology_error(obj))

    def execute(self, context):
        obj = context.active_object
        state = obj.skin_layers
        layers = {layer.key: layer for layer in state.layers}
        if self.source not in layers or (self.position != 'ROOT' and self.target not in layers):
            return {'CANCELLED'}
        if error := topology_error(obj):
            self.report({'WARNING'}, error)
            return {'CANCELLED'}
        selected = ({k for k, layer in layers.items() if layer.selected}
                    if layers[self.source].selected else {self.source})
        target = layers.get(self.target)
        parent = ""
        if self.position != 'ROOT':
            parent = target.key if self.position == 'INTO' else target.parent_key
        ancestor = target.key if target else ""
        while ancestor:
            if ancestor in selected:
                return {'CANCELLED'}
            ancestor = layers[ancestor].parent_key

        # Collect selected subtree roots in visible top-to-bottom order.
        siblings = {}
        for key, layer in layers.items():
            siblings.setdefault(layer.parent_key, []).append(key)
        moving = []

        def collect(parent_key):
            for key in reversed(siblings.get(parent_key, ())):
                if key in selected:
                    moving.append(key)
                else:
                    collect(key)

        collect("")
        moving_set = set(moving)
        remaining = [k for k in layers if k not in moving_set]
        # Siblings in storage are bottom-first.
        insertion = (len(remaining) if self.position in {'ROOT', 'INTO'} else
                     remaining.index(target.key) + int(self.position == 'ABOVE'))
        order = remaining[:insertion] + moving[::-1] + remaining[insertion:]
        old_parents = {layers[k].parent_key for k in moving}
        active = current_layer(state).key
        if active not in selected:
            active = self.source
        unique_storage(obj)
        for key, layer in layers.items():
            layer.selected = key in selected
            if key in moving_set:
                layer.parent_key = parent
        if self.position == 'INTO':
            make_parent_layer(target)
        for old_parent in old_parents:
            restore_empty_parent(state, old_parent)
        current = list(layers)
        for i, key in enumerate(order):
            if current[i] != key:
                j = current.index(key, i)
                state.layers.move(j, i)
                current.insert(i, current.pop(j))
        state.index = order.index(active)
        composite(obj)
        return {'FINISHED'}


class PAINT_OT_skin_layer_edit(Operator):
    bl_idname = "paint.skin_layer_edit"
    bl_label = "Edit Skin Layer"
    bl_options = {'REGISTER', 'UNDO'}
    action: EnumProperty(items=[(x, x.title(), "") for x in
                                ('ADD', 'GROUP', 'CHILD', 'MERGE', 'DUPLICATE', 'DELETE', 'UP', 'DOWN')])

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj and obj.type == 'MESH' and "_skin_source" in obj and not active_topology_error(obj)

    def execute(self, context):
        obj = context.active_object
        state = obj.skin_layers
        if (error := topology_error(obj)):
            self.report({'ERROR'}, error)
            return {'CANCELLED'}
        i = state.index
        layer = current_layer(state)
        parent, key = layer.parent_key, layer.key
        siblings = [item.key for item in children(state, parent)]
        rank = siblings.index(key)
        if self.action == 'MERGE' and rank == 0:
            self.report({'WARNING'}, "No lower sibling in this group")
            return {'CANCELLED'}
        if self.action == 'DELETE' and len(list(subtree(state, layer))) == len(state.layers):
            self.report({'WARNING'}, "Keep at least one root layer")
            return {'CANCELLED'}
        if self.action in {'UP', 'DOWN'}:
            next_rank = rank + (1 if self.action == 'UP' else -1)
            if not 0 <= next_rank < len(siblings):
                return {'CANCELLED'}

        unique_storage(obj)
        if self.action in {'ADD', 'GROUP'}:
            group = self.action == 'GROUP'
            item = add_layer(obj, "Group" if group else "Layer %d" % len(state.layers), parent, group)
            state.layers.move(layer_index(state, item.key), i + 1)
            state.index = i + 1
        elif self.action == 'CHILD':
            make_parent_layer(layer)
            add_layer(obj, "Child Layer", key)
        elif self.action == 'MERGE':
            merge_down(obj, state.layers[layer_index(state, siblings[rank - 1])], layer)
        elif self.action == 'DUPLICATE':
            new_key = duplicate_subtree(obj, layer, parent)
            state.layers.move(layer_index(state, new_key), i + 1)
            state.index = i + 1
        elif self.action == 'DELETE':
            remove_subtree(obj, layer)
            restore_empty_parent(state, parent)
            state.index = min(i, len(state.layers) - 1)
        else:
            destination = layer_index(state, siblings[next_rank])
            state.layers.move(i, destination)
            state.index = destination
        composite(obj)
        return {'FINISHED'}


class PAINT_OT_skin_influence(Operator):
    bl_idname = "paint.skin_influence"
    bl_label = "Paint Influence"
    bl_options = {'UNDO'}
    bone: StringProperty()

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and "_skin_source" in obj and not active_topology_error(obj))

    def execute(self, context):
        obj = context.active_object
        mod = rig_modifier(obj)
        bone = mod.object.data.bones.get(self.bone) if mod else None
        if not bone or not bone.use_deform or "_skin_source" not in obj:
            return {'CANCELLED'}
        select_influence(obj, bone)
        return {'FINISHED'}


class PAINT_OT_skin_bake(Operator):
    bl_idname = "paint.skin_bake"
    bl_label = "Bake to Vertex Groups"
    bl_description = "Replace native deform weights with the layered result and retain the layer stack"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and "_skin_source" in obj and not active_topology_error(obj))

    def invoke(self, context, event):
        return context.window_manager.invoke_confirm(self, event, message="Replace native bone weights with the layered result?")

    def execute(self, context):
        obj = context.active_object
        if not rig_modifier(obj) or "_skin_source" not in obj or obj.mode == 'EDIT':
            return {'CANCELLED'}
        mod = rig_modifier(obj)
        if obj.get("_skin_armature") != mod.object or obj.get("_skin_modifier") != mod.persistent_uid:
            self.report({'ERROR'}, "Restore the original rig before baking")
            return {'CANCELLED'}
        if obj.data.users > 1 or topology_error(obj):
            self.report({'ERROR'}, "Bake requires a single-user mesh with the original topology")
            return {'CANCELLED'}
        bones = mod.object.data.bones
        groups = [g for g in obj.vertex_groups if (bone := bones.get(g.name)) and bone.use_deform]
        indices = list(range(len(obj.data.vertices)))
        locked = {g.index: np.zeros(len(indices), dtype=np.float32) for g in groups if g.lock_weight}
        if locked:
            for vertex in obj.data.vertices:
                for membership in vertex.groups:
                    if membership.group in locked:
                        locked[membership.group][vertex.index] = membership.weight
            for group in groups:
                if group.index in locked and not np.array_equal(
                    locked[group.index], read_values(obj.data, obj.skin_layers.prefix + "_r" + str(group.skin_channel))
                ):
                    self.report({'ERROR'}, "Unlock the conflicting vertex group: " + group.name)
                    return {'CANCELLED'}
        for g in groups:
            if g.lock_weight:
                continue
            values = read_values(obj.data, obj.skin_layers.prefix + "_r" + str(g.skin_channel))
            g.remove(indices)
            for i in np.flatnonzero(values):
                g.add([int(i)], float(values[i]), 'REPLACE')
        obj.data.update()
        return {'FINISHED'}


def empty_selection_mask(mesh):
    for prop, elements in (("use_paint_mask", mesh.polygons), ("use_paint_mask_vertex", mesh.vertices)):
        if getattr(mesh, prop):
            selected = np.empty(len(elements), dtype=bool)
            elements.foreach_get("select", selected)
            if not selected.any():
                return prop
    return None


def paintable_vertices(mesh):
    allowed = np.ones(len(mesh.vertices), dtype=bool)
    if mesh.use_paint_mask_vertex:
        mesh.vertices.foreach_get("select", allowed)
    if mesh.use_paint_mask:
        faces = np.zeros(len(mesh.vertices), dtype=bool)
        for face in mesh.polygons:
            if face.select and not face.hide:
                faces[list(face.vertices)] = True
        allowed &= faces
    hidden = mesh.attributes.get(".hide_vert")
    if hidden:
        hidden_verts = np.empty(len(mesh.vertices), dtype=bool)
        hidden.data.foreach_get("value", hidden_verts)
        allowed &= ~hidden_verts
    return allowed


def brush_surface_matches(obj, depsgraph):
    surface = obj.evaluated_get(depsgraph).data
    marker = surface.attributes.get(obj.skin_layers.prefix)
    count = len(obj.data.vertices)
    if len(surface.vertices) == count:
        return original_vertex_order(marker, count)
    # Subsurf retains the coarse vertices first. Only use that prefix when
    # every source ID verifies; interpolated subdivision samples are never written.
    mods = [m for m in obj.modifiers if m.show_viewport]
    if (len(mods) < 2 or mods[0] != rig_modifier(obj) or any(m.type != 'SUBSURF' for m in mods[1:])
            or marker is None or marker.domain != 'POINT' or marker.data_type != 'INT' or len(marker.data) < count):
        return False
    ids = np.empty(len(marker.data), dtype=np.int32)
    marker.data.foreach_get("value", ids)
    return np.array_equal(ids[:count], np.arange(1, count + 1, dtype=np.int32))


class SkinBrush:
    def __init__(self, obj, *, stroke=False):
        self.obj = obj
        self.mesh = mesh = obj.data
        state = obj.skin_layers
        self.layer = current_layer(state)
        self.prefix = layer_key(state, self.layer) + "_"
        self.mask = state.target == 'MASK' or self.layer.is_group
        self.weights = {}
        self.original = {}
        self.allowed = paintable_vertices(mesh)
        if not self.allowed.any():
            mask = empty_selection_mask(mesh)
            if mask == "use_paint_mask":
                raise ValueError("Face Selection Mask is on. Select faces or turn off the face mask to paint")
            if mask == "use_paint_mask_vertex":
                raise ValueError("Vertex Selection Mask is on. Select vertices or turn off the vertex mask to paint")
            raise ValueError("No visible vertices are available in the current paint selection")
        groups = channels(obj)
        if not self.mask:
            groups = ensure_paint_influence(obj, groups)
            if not groups:
                raise ValueError("Choose a deform bone to paint")
        muted = muted_channels(obj)
        if not self.mask and state.influence in muted:
            raise ValueError("Enable this bone's skin influence before painting it")
        groups = [g for g in groups if g.skin_channel not in muted]
        self.active = "mask" if self.mask else str(state.influence)
        self.mirror_pair = None
        if stroke and obj.use_mesh_mirror_x:
            from .skin_layers_tools import mirror_geometry, mirrored_bone, group_for_bone
            if self.mask:
                self.mirror_active = self.active
                self.mirror_x, self.mirror_pair = mirror_geometry(mesh)
            else:
                group = next(g for g in groups if g.skin_channel == state.influence)
                other = mirrored_bone(obj, group)
                if other:
                    other_channel = group_for_bone(obj, other.name).skin_channel
                    if other_channel not in muted:
                        self.mirror_active = str(other_channel)
                        groups = [g for g in channels(obj) if g.skin_channel not in muted]
                        self.mirror_x, self.mirror_pair = mirror_geometry(mesh)
        for channel in (["mask"] if self.mask else [str(g.skin_channel) for g in groups]):
            key = self.prefix + channel
            if key in mesh.attributes or channel == self.active or (self.mirror_pair is not None and channel == self.mirror_active):
                self.weights[channel] = read_values(mesh, key, 1.0 if self.mask else 0.0)
                self.original[channel] = self.weights[channel].copy() if key in mesh.attributes else None
        self.muted_members = (used_channels(obj, self.layer) & muted) if muted and not self.mask else set()
        self.nonzero_counts = {key: np.count_nonzero(values) for key, values in self.weights.items()} if not self.mask else {}
        # Cache siblings once per stroke. The capacity available to each upper
        # sibling can change with the dab, so keep their contributions separate.
        ids = [g.skin_channel for g in groups]
        self.contexts = []
        node = self.layer
        while True:
            siblings = children(state, node.parent_key)
            rank = next(i for i, item in enumerate(siblings) if item.key == node.key)
            below = compose_stack(obj, siblings[:rank], ids)
            above = list(stack_contributions(obj, siblings[rank + 1:], ids))
            parent_mix = None
            if node.parent_key:
                node = state.layers[layer_index(state, node.parent_key)]
                parent_mix = node.opacity * read_values(mesh, layer_key(state, node) + "_mask", 1)
            self.contexts.append((below, above, parent_mix))
            if parent_mix is None:
                break
        self.group_coverage = None
        self.local = {int(k): v for k, v in self.weights.items() if k != "mask"}
        if self.layer.is_group:
            self.local, self.group_coverage = compose_stack(obj, children(state, self.layer.key), ids)
        elif self.mask:
            self.local = {j: read_values(mesh, self.prefix + str(j)) for j in ids
                          if self.prefix + str(j) in mesh.attributes}
        self.layer_mask = self.weights["mask"] if self.mask else read_values(mesh, self.prefix + "mask", 1)
        self.output = {}
        self.edge_offsets = None
        self.adjacent = None

    def build_adjacency(self):
        if self.edge_offsets is not None:
            return
        edges = np.empty(len(self.mesh.edges) * 2, dtype=np.int32)
        self.mesh.edges.foreach_get("vertices", edges)
        a, b = edges.reshape(-1, 2).T
        origins = np.concatenate((a, b))
        destinations = np.concatenate((b, a))
        counts = np.bincount(origins, minlength=len(self.mesh.vertices))
        self.edge_offsets = np.concatenate(([0], np.cumsum(counts)))
        self.adjacent = destinations[np.argsort(origins, kind='stable')]

    def neighbors(self, i):
        return self.adjacent[self.edge_offsets[i]:self.edge_offsets[i + 1]]

    def smooth(self, indices, amount):
        self.build_adjacency()
        first = self.edge_offsets[indices]
        counts = self.edge_offsets[np.asarray(indices) + 1] - first
        valid = counts != 0
        vertices = np.asarray(indices)[valid]
        if not len(vertices):
            return
        counts = counts[valid]
        stops = np.cumsum(counts)
        starts = stops - counts
        edges = np.repeat(first[valid] - starts, counts) + np.arange(stops[-1])
        neighbors = self.adjacent[edges]
        strength = amount if np.isscalar(amount) else amount[valid]
        for values in self.weights.values():
            averages = np.add.reduceat(values[neighbors], starts) / counts
            values[vertices] += strength * (averages - values[vertices])

    def paint(self, indices, amount, mode, *, value=None):
        if not len(indices):
            return False
        state = self.obj.skin_layers
        active = self.weights[self.active]
        previous_counts = {key: np.count_nonzero(self.weights[key][indices]) for key in self.nonzero_counts}
        if mode == 'SMOOTH':
            self.smooth(indices, amount)
        else:
            old = active[indices]
            if mode == 'HARD':
                new = np.full_like(old, state.value) if value is None else value
            elif mode == 'ADD':
                new = np.minimum(1.0, old + amount * state.value)
            elif mode == 'SCALE':
                new = old * (1.0 + amount * (state.value - 1.0))
            else:
                new = old + amount * (state.value - old)
            others = [v for k, v in self.weights.items() if k != self.active]
            if others:
                total = sum(v[indices] for v in others)
                scale = np.minimum(1, (1 - new) / np.maximum(total, 1e-12))
                for values in others:
                    values[indices] *= scale
            active[indices] = new
        for channel, values in self.weights.items():
            self.store_changed(self.prefix + channel, values, indices)
        k = self.layer.opacity * self.layer_mask[indices]
        coverage = self.group_coverage[indices] if self.group_coverage is not None else None
        result, coverage = layer_contribution({j: w[indices] for j, w in self.local.items()}, k, coverage)

        def subset(contribution):
            weights, occupied = contribution
            return {j: w[indices] for j, w in weights.items()}, occupied[indices]

        for below, above, parent_mix in self.contexts:
            layers = [subset(below), (result, coverage)]
            layers.extend(subset(sibling) for sibling in above)
            result, coverage = mix_contributions(layers, len(indices))
            if parent_mix is not None:
                result, coverage = layer_contribution(result, parent_mix[indices], coverage)
        for j, value in result.items():
            key = state.prefix + "_r" + str(j)
            if j not in self.output:
                self.output[j] = read_values(self.mesh, key)
            if np.array_equal(self.output[j][indices], value):
                continue
            self.output[j][indices] = value
            self.store_changed(key, self.output[j], indices)
        if not self.mask:
            for key, old in previous_counts.items():
                self.nonzero_counts[key] += np.count_nonzero(self.weights[key][indices]) - old
            cache_key = (self.obj.session_uid, self.mesh.session_uid)
            members = {int(key) for key, count in self.nonzero_counts.items() if count}
            _influences[(*cache_key, self.layer.key)] = members | self.muted_members
            parent = self.layer.parent_key
            while parent:
                _influences.pop((*cache_key, parent), None)
                parent = state.layers[layer_index(state, parent)].parent_key
        self.mesh.update_gpu_tag()
        self.obj.update_tag(refresh={'DATA'})
        return True

    def store_changed(self, key, values, indices):
        # foreach_set crosses the RNA boundary once. For a tiny dab update only its cells.
        attr = self.mesh.attributes.get(key)
        if attr and len(indices) < min(32, len(values) // 32):
            for i in indices:
                attr.data[int(i)].value = float(values[i])
        else:
            write_values(self.mesh, key, values)

    def cancel(self):
        for channel, original in self.original.items():
            key = self.prefix + channel
            if original is not None:
                write_values(self.mesh, key, original)
            elif key in self.mesh.attributes:
                self.mesh.attributes.remove(self.mesh.attributes[key])
        composite(self.obj)

    def surface_vertices(self, evaluated, face, world, radius):
        vertices = evaluated.data.vertices
        matrix = evaluated.matrix_world
        queue = list(self.mesh.polygons[face].vertices)
        # Walk along the hit surface. Disconnected or overlapping shells stay independent.
        self.build_adjacency()
        visited = set()
        picked, distances = [], []
        while queue:
            i = int(queue.pop())
            if i in visited:
                continue
            visited.add(i)
            if not self.allowed[i]:
                continue
            distance = (matrix @ vertices[i].co - world).length
            if distance >= radius:
                continue
            picked.append(i)
            distances.append(distance)
            queue.extend(self.neighbors(i))
        return np.asarray(picked, dtype=np.intp), np.asarray(distances)

    def volume_vertices(self, evaluated, location, radius):
        # A dab can change the deformed mesh. Read current positions each time and
        # measure world distances so a scaled object still has a spherical brush.
        vertices = evaluated.data.vertices
        coordinates = np.empty(len(vertices) * 3, dtype=np.float32)
        vertices.foreach_get("co", coordinates)
        coarse = coordinates.reshape(-1, 3)[:len(self.allowed)]
        delta = (coarse - np.asarray(location)) @ np.asarray(evaluated.matrix_world.to_3x3()).T
        squared = np.einsum('ij,ij->i', delta, delta)
        picked = np.flatnonzero(self.allowed & (squared < radius * radius))
        return picked, np.sqrt(squared[picked])

    def dab(self, context, event):
        from bpy_extras.view3d_utils import (
            region_2d_to_location_3d, region_2d_to_origin_3d, region_2d_to_vector_3d,
        )
        pressure = event.pressure if event.is_tablet else 1.0
        if pressure <= 0:
            return False
        region, view = context.region, context.region_data
        mouse = (event.mouse_region_x, event.mouse_region_y)
        origin = region_2d_to_origin_3d(region, view, mouse)
        direction = region_2d_to_vector_3d(region, view, mouse)
        evaluated = self.obj.evaluated_get(context.evaluated_depsgraph_get())
        matrix = evaluated.matrix_world
        inv = matrix.inverted_safe()
        ray = inv @ origin, inv.to_3x3() @ direction
        # Object.ray_cast reports the source face index, including on a subdivided surface.
        hit, location, _, face = evaluated.ray_cast(*ray)
        if not hit or not 0 <= face < len(self.mesh.polygons):
            return False
        world = matrix @ location
        state = self.obj.skin_layers
        edge_world = region_2d_to_location_3d(region, view, (mouse[0] + state.radius, mouse[1]), world)
        radius = max((edge_world - world).length, 1e-10)
        if state.brush_area == 'VOLUME':
            picked, distances = self.volume_vertices(evaluated, location, radius)
        else:
            picked, distances = self.surface_vertices(evaluated, face, world, radius)
            if not len(picked):
                # On a coarse polygon a small brush can hit the surface without
                # containing a vertex. Use its nearest corner, respecting paint masks.
                corners = self.mesh.polygons[face].vertices
                closest = min(corners, key=lambda i: (matrix @ evaluated.data.vertices[i].co - world).length_squared)
                if self.allowed[closest]:
                    picked, distances = np.array([closest]), np.zeros(1)
        t = 1 - distances / radius
        falloff = t * t * (3 - 2 * t)
        mode = 'SMOOTH' if event.shift else state.brush
        amounts = falloff * state.strength * pressure
        if mode == 'SMOOTH':
            # Keep the center in the brush stencil, even at full mouse pressure.
            # Otherwise successive dabs can swap neighboring high and low values.
            amounts *= .5
        if self.mirror_pair is None or not len(picked):
            return self.paint(picked, amounts, mode)
        ids = np.asarray(picked)
        # Choose the closest hit, then determine its mirror side in rest space.
        sign = 1 if self.mirror_x[ids[np.argmin(distances)]] >= 0 else -1
        keep = ((self.mirror_x[ids] * sign >= 0) | (self.mirror_pair[ids] < 0) |
                (self.mirror_pair[ids] == ids))
        ids, amounts = ids[keep], amounts[keep]
        self.paint(ids, amounts, mode)
        dest = self.mirror_pair[ids]
        matched = (dest >= 0) & (dest != ids)
        matched &= self.allowed[np.maximum(dest, 0)]
        original = self.active
        try:
            self.active = self.mirror_active
            self.paint(dest[matched], amounts[matched], mode)
        finally:
            self.active = original
        return True

    def event_dab(self, context, event):
        xy = (event.mouse_region_x, event.mouse_region_y)
        previous = getattr(self, "last_dab", None)
        spacing = max(1., min(5., self.obj.skin_layers.radius * .1))
        if previous and sum((a - b) ** 2 for a, b in zip(xy, previous)) < spacing ** 2:
            return False
        if self.dab(context, event):
            self.last_dab = xy
            return True
        return False


def brush_error(obj, layer=None):
    mod = rig_modifier(obj)
    if not mod or "_skin_source" not in obj:
        return "Select Skin Tools on a mesh with one Armature modifier"
    if obj.get("_skin_modifier") != mod.persistent_uid or obj.get("_skin_armature") != mod.object:
        return "Restore the original Armature modifier and rig before painting"
    state = obj.skin_layers
    node = layer if layer is not None else current_layer(state)
    while node:
        if not node.enabled:
            return "Enable the active layer and its parent groups before painting"
        node = state.layers[layer_index(state, node.parent_key)] if node.parent_key else None
    return topology_error(obj)


class PAINT_OT_native_weight_mask_toggle(Operator):
    bl_idname = "paint.native_weight_mask_toggle"
    bl_label = "Toggle Native Weight Paint Selection Mask"
    bl_options = {'UNDO'}

    target: EnumProperty(items=[('FACE', "Face", ""), ('VERTEX', "Vertex", "")])

    @classmethod
    def poll(cls, context):
        return context.mode == 'PAINT_WEIGHT' and "_skin_source" not in context.active_object

    def execute(self, context):
        mesh = context.active_object.data
        if self.target == 'FACE':
            mesh.use_paint_mask = not mesh.use_paint_mask
        else:
            mesh.use_paint_mask_vertex = not mesh.use_paint_mask_vertex
        return {'FINISHED'}


class PAINT_OT_weight_brush_scale_size(Operator):
    bl_idname = "paint.weight_brush_scale_size"
    bl_label = "Scale Weight Paint Brush Radius"

    scalar: FloatProperty(name="Scale", default=1, min=0, max=2)

    @classmethod
    def poll(cls, context):
        return context.mode == 'PAINT_WEIGHT' and not active_topology_error(context.active_object)

    def execute(self, context):
        obj = context.active_object
        if "_skin_source" not in obj:
            return bpy.ops.brush.scale_size(scalar=self.scalar)

        state = obj.skin_layers
        radius = state.radius
        scaled = round(radius * self.scalar)
        if scaled == radius and self.scalar != 1:
            scaled += 1 if self.scalar > 1 else -1
        state.radius = scaled
        return {'FINISHED'}


def fill_target_error(obj):
    if "_skin_source" in obj:
        return brush_error(obj)
    group = obj.vertex_groups.active
    if not group or group.lock_weight:
        return "Select an unlocked vertex group"
    if "_paint_other_groups" in obj and group.name in deform_bone_names(obj):
        return "Select a non-bone vertex group"


class PAINT_OT_skin_flood(Operator):
    bl_idname = "paint.skin_flood"
    bl_label = "Flood Layer Target"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (obj and obj.type == 'MESH' and obj.is_editable and obj.data.is_editable and not active_topology_error(obj)
                and (obj.mode == 'WEIGHT_PAINT' or ("_skin_source" in obj and obj.mode == 'OBJECT')))

    def execute(self, context):
        obj = context.active_object
        if (error := fill_target_error(obj)):
            self.report({'WARNING'}, error)
            return {'CANCELLED'}
        if "_skin_source" not in obj:
            return bpy.ops.paint.weight_set()
        unique_storage(obj)
        try:
            brush = SkinBrush(obj)
        except ValueError as exc:
            self.report({'WARNING'}, str(exc))
            return {'CANCELLED'}
        if not brush.paint(np.flatnonzero(brush.allowed), obj.skin_layers.strength, obj.skin_layers.brush):
            return {'CANCELLED'}
        return {'FINISHED'}


class PAINT_OT_skin_weight_edge(Operator):
    bl_idname = "paint.skin_weight_edge"
    bl_label = "Filter Weight Edges"
    bl_description = "Filter the current bone weights or mask along connected mesh edges"
    bl_options = {'REGISTER', 'UNDO'}
    mode: EnumProperty(items=(('BLUR', "Blur", ""), ('GROW', "Grow", ""), ('SHRINK', "Shrink", "")))
    steps: IntProperty(name="Steps", default=1, min=1, max=100)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (obj is not None and obj.type == 'MESH' and obj.mode in {'OBJECT', 'WEIGHT_PAINT'}
                and obj.is_editable and obj.data.is_editable and not active_topology_error(obj)
                and ("_skin_source" in obj or
                     (obj.vertex_groups.active is not None and not obj.vertex_groups.active.lock_weight)))

    def execute(self, context):
        obj = context.active_object
        if error := fill_target_error(obj):
            self.report({'WARNING'}, error)
            return {'CANCELLED'}
        brush = None
        if "_skin_source" in obj:
            unique_storage(obj)
            try:
                brush = SkinBrush(obj)
            except ValueError as exc:
                self.report({'WARNING'}, str(exc))
                return {'CANCELLED'}
            original = brush.weights[brush.active]
            allowed = brush.allowed
        else:
            group = obj.vertex_groups.active
            original = native_weights(obj, {group.index: group.index}).get(group.index)
            if original is None:
                return {'CANCELLED'}
            allowed = paintable_vertices(obj.data)
        mesh = obj.data
        edges = np.empty(len(mesh.edges) * 2, dtype=np.int32)
        mesh.edges.foreach_get("vertices", edges)
        a, b = edges.reshape(-1, 2).T
        visible = np.ones(len(a), dtype=bool)
        for domain in ('.hide_edge', '.hide_vert'):
            attr = mesh.attributes.get(domain)
            if attr:
                hidden = np.empty(len(attr.data), dtype=bool)
                attr.data.foreach_get("value", hidden)
                visible &= ~(hidden if domain == '.hide_edge' else hidden[a] | hidden[b])
        a, b = a[visible], b[visible]
        values = original.copy()
        if self.mode == 'BLUR':
            degree = np.bincount(a, minlength=len(values)) + np.bincount(b, minlength=len(values))
            movable = allowed & (degree > 0)
        for _ in range(self.steps):
            if self.mode == 'BLUR':
                total = (np.bincount(a, weights=values[b], minlength=len(values)) +
                         np.bincount(b, weights=values[a], minlength=len(values)))
                values[movable] = .5 * (values[movable] + total[movable] / degree[movable])
            else:
                adjacent = values.copy()
                reduce = np.maximum if self.mode == 'GROW' else np.minimum
                reduce.at(adjacent, a, values[b])
                reduce.at(adjacent, b, values[a])
                values[allowed] = adjacent[allowed]
        changed = np.flatnonzero(values != original)
        if not len(changed):
            return {'CANCELLED'}
        if brush is not None:
            brush.paint(changed, 1., 'HARD', value=values[changed])
        else:
            for index in changed:
                if values[index] > 0:
                    group.add([int(index)], float(values[index]), 'REPLACE')
                else:
                    group.remove([int(index)])
            mesh.update()
        return {'FINISHED'}


def box_fill(context, rect):
    """Use the viewport's posed, depth-tested box selection for the fill."""
    obj = context.active_object
    mesh = obj.data
    if error := fill_target_error(obj):
        raise ValueError(error)
    layered = "_skin_source" in obj
    if layered and not brush_surface_matches(obj, context.evaluated_depsgraph_get()):
        raise ValueError("Painting requires a viewport mesh with original vertex correspondence")

    face_mask = mesh.use_paint_mask
    vertex_mask = mesh.use_paint_mask_vertex
    allowed = paintable_vertices(mesh) if face_mask else None
    # Vertex mask users keep the new box selection. With any other paint target,
    # selection is only used for picking and its previous state must survive.
    previous = []
    for elements in (mesh.vertices, mesh.edges, mesh.polygons):
        selected = np.empty(len(elements), dtype=bool)
        elements.foreach_get("select", selected)
        previous.append((elements, selected))
    filled = False
    try:
        if not vertex_mask:
            mesh.use_paint_mask_vertex = True
            context.view_layer.update()
        xmin, ymin, xmax, ymax = rect
        shading = context.space_data.shading
        wire = shading.type == 'WIREFRAME'
        flag = "show_xray_wireframe" if wire else "show_xray"
        alpha = "xray_alpha_wireframe" if wire else "xray_alpha"
        was_xray, was_alpha = getattr(shading, flag), getattr(shading, alpha)
        depth = obj.skin_layers.box_depth
        try:
            if depth != 'VIEW':
                setattr(shading, flag, depth == 'THROUGH')
                if depth == 'THROUGH' and was_alpha == 1:
                    setattr(shading, alpha, .5)
            bpy.ops.view3d.select_box('EXEC_DEFAULT', False, xmin=xmin, ymin=ymin, xmax=xmax, ymax=ymax, mode='SET')
        finally:
            if getattr(shading, flag) != was_xray:
                setattr(shading, flag, was_xray)
            if getattr(shading, alpha) != was_alpha:
                setattr(shading, alpha, was_alpha)
        selected = paintable_vertices(mesh)
        if allowed is not None:
            selected &= allowed
        indices = np.flatnonzero(selected)
        if not len(indices):
            return 0
        if layered:
            unique_storage(obj)
            brush = SkinBrush(obj)
            brush.paint(indices, 1.0, 'HARD')
        else:
            mesh.vertices.foreach_set("select", selected)
            mesh.update()
            if 'FINISHED' not in bpy.ops.paint.weight_set():
                return 0
        filled = True
        return len(indices)
    finally:
        if not vertex_mask or not filled:
            mesh.use_paint_mask_vertex = vertex_mask
            mesh.use_paint_mask = face_mask
            for elements, selected in previous:
                elements.foreach_set("select", selected)
            mesh.update()


class PAINT_OT_skin_box_fill(Operator):
    bl_idname = "paint.skin_box_fill"
    bl_label = "Box Fill"
    bl_description = "Drag a box in the 3D Viewport to assign the current weight to its vertices"
    bl_options = {'UNDO', 'BLOCKING'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (context.mode == 'PAINT_WEIGHT' and obj is not None
                and obj.is_editable and obj.data.is_editable and not active_topology_error(obj) and context.screen is not None
                and any(a.type == 'VIEW_3D' for a in context.screen.areas))

    def invoke(self, context, event):
        if error := fill_target_error(context.active_object):
            self.report({'WARNING'}, error)
            return {'CANCELLED'}
        self.obj = context.active_object
        self.area = self.region = self.handle = None
        context.window.cursor_modal_set('CROSSHAIR')
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def draw_box(self):
        if bpy.context.region != self.region:
            return
        import gpu
        from gpu_extras.batch import batch_for_shader
        x, y = self.start
        u, v = self.end
        coords = ((x, y), (u, y), (u, v), (x, v))
        shader = gpu.shader.from_builtin('UNIFORM_COLOR')
        blend = gpu.state.blend_get()
        try:
            gpu.state.blend_set('ALPHA')
            shader.bind()
            shader.uniform_float("color", (.3, .55, 1, .16))
            batch_for_shader(shader, 'TRI_FAN', {"pos": coords}).draw(shader)
            shader.uniform_float("color", (.8, .9, 1, 1))
            batch_for_shader(shader, 'LINE_STRIP', {"pos": (*coords, coords[0])}).draw(shader)
        finally:
            gpu.state.blend_set(blend)

    def cancel(self, context):
        if self.handle is not None:
            bpy.types.SpaceView3D.draw_handler_remove(self.handle, 'WINDOW')
            self.handle = None
        if self.area and self.area in context.screen.areas[:]:
            self.area.tag_redraw()
        context.window.cursor_modal_restore()

    def modal(self, context, event):
        if (event.type in {'ESC', 'RIGHTMOUSE', 'WINDOW_DEACTIVATE'} or
                context.active_object != self.obj or context.mode != 'PAINT_WEIGHT'):
            self.cancel(context)
            return {'CANCELLED'}
        if self.region is None:
            if event.type == 'LEFTMOUSE' and event.value == 'PRESS':
                for area in context.screen.areas:
                    if area.type != 'VIEW_3D':
                        continue
                    for region in area.regions:
                        x, y = event.mouse_x - region.x, event.mouse_y - region.y
                        if region.type == 'WINDOW' and 0 <= x < region.width and 0 <= y < region.height:
                            self.area, self.region = area, region
                            self.start = self.end = (x, y)
                            self.handle = bpy.types.SpaceView3D.draw_handler_add(self.draw_box, (), 'WINDOW', 'POST_PIXEL')
                            return {'RUNNING_MODAL'}
            return {'RUNNING_MODAL'}
        self.end = (min(max(0, event.mouse_x - self.region.x), self.region.width - 1),
                    min(max(0, event.mouse_y - self.region.y), self.region.height - 1))
        self.area.tag_redraw()
        if event.type == 'LEFTMOUSE' and event.value == 'RELEASE':
            xmin, xmax = sorted((self.start[0], self.end[0]))
            ymin, ymax = sorted((self.start[1], self.end[1]))
            try:
                if xmin == xmax or ymin == ymax:
                    return {'CANCELLED'}
                with context.temp_override(area=self.area, region=self.region):
                    count = box_fill(context, (xmin, ymin, xmax, ymax))
                if not count:
                    self.report({'INFO'}, "No paintable vertices inside the box")
                    return {'CANCELLED'}
                return {'FINISHED'}
            except (ValueError, RuntimeError) as exc:
                self.report({'WARNING'}, str(exc))
                return {'CANCELLED'}
            finally:
                self.cancel(context)
        return {'RUNNING_MODAL'}


class PAINT_OT_skin_layer_stroke(Operator):
    bl_idname = "paint.skin_layer_stroke"
    bl_label = "Paint Skin Layer"
    bl_options = {'UNDO', 'BLOCKING'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and obj.type == 'MESH' and "_skin_source" in obj and not active_topology_error(obj))

    def invoke(self, context, event):
        obj = context.active_object
        if context.mode != 'PAINT_WEIGHT' or not context.region_data:
            return {'CANCELLED'}
        if (error := brush_error(obj)):
            self.report({'WARNING'}, error)
            return {'CANCELLED'}
        if not brush_surface_matches(obj, context.evaluated_depsgraph_get()):
            self.report({'WARNING'}, "Painting requires a viewport mesh with original vertex correspondence")
            return {'CANCELLED'}
        unique_storage(obj)
        try:
            self.stroke = SkinBrush(obj, stroke=True)
        except ValueError as exc:
            self.report({'WARNING'}, str(exc))
            return {'CANCELLED'}
        self.button = event.type
        self.changed = self.stroke.event_dab(context, event)
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if event.type in {'ESC', 'RIGHTMOUSE'} or context.active_object != self.stroke.obj:
            self.cancel(context)
            return {'CANCELLED'}
        if event.type == self.button and event.value == 'RELEASE':
            if not self.changed:
                self.report({'INFO'}, "No paintable vertices under the brush; check the radius and selection mask")
                return {'CANCELLED'}
            return {'FINISHED'}
        if event.type in {'MOUSEMOVE', 'INBETWEEN_MOUSEMOVE'}:
            self.changed |= self.stroke.event_dab(context, event)
            if event.type == 'MOUSEMOVE':
                context.area.tag_redraw()
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        self.stroke.cancel()


classes = (
    SkinWeightLayer, SkinWeightSettings, PAINT_OT_skin_preview_preset, PAINT_OT_skin_source, PAINT_OT_skin_toggle_other_groups, PAINT_OT_add_other_group, PAINT_OT_skin_layer_edit, PAINT_OT_skin_layer_drop,
    PAINT_OT_skin_influence, PAINT_OT_skin_bake, PAINT_OT_native_weight_mask_toggle, PAINT_OT_weight_brush_scale_size, PAINT_OT_skin_flood,
    PAINT_OT_skin_weight_edge, PAINT_OT_skin_box_fill, PAINT_OT_skin_layer_stroke,
)


_subscription_owner = object()
_active_pose_rigs = set()


def synchronize_tools():
    posing = set()
    for window in bpy.context.window_manager.windows:
        with bpy.context.temp_override(window=window):
            context = bpy.context
            obj = context.active_object
            if context.mode == 'POSE' and obj and obj.get("rigging_role") == "RIG":
                posing.add(obj.session_uid)
                if obj.session_uid not in _active_pose_rigs:
                    from xbone_rigging import set_controls_visible
                    set_controls_visible(obj, True)
            if context.mode != 'PAINT_WEIGHT' or not obj:
                continue
            tool = context.workspace.tools.from_space_view3d_mode('PAINT_WEIGHT', create=False)
            is_layer_brush = tool and tool.idname == "builtin.skin_layer_brush"
            layered = "_skin_source" in obj
            if layered and not obj.skin_layers.is_property_set("display") and obj.is_editable:
                update_preview(obj.skin_layers, context)
            if bool(is_layer_brush) != layered:
                activate_paint_tool(context, obj, layered)
    _active_pose_rigs.clear()
    _active_pose_rigs.update(posing)


def queue_tool_sync():
    if not bpy.app.background and not bpy.app.timers.is_registered(synchronize_tools):
        bpy.app.timers.register(synchronize_tools)


@bpy.app.handlers.persistent
def subscribe_tools(_):
    _active_pose_rigs.clear()
    bpy.msgbus.clear_by_owner(_subscription_owner)
    for key in ((bpy.types.LayerObjects, "active"), (bpy.types.Window, "workspace"), (bpy.types.Object, "mode")):
        bpy.msgbus.subscribe_rna(key=key, owner=_subscription_owner, args=(), notify=queue_tool_sync)
    queue_tool_sync()


@bpy.app.handlers.persistent
def refresh_saved_composites(_):
    # The modifier reads serialized result attributes directly, even in Object Mode.
    for obj in bpy.data.objects:
        if (obj.type == 'MESH' and obj.is_editable and obj.data.is_editable and
                "_skin_source" in obj and obj.get("_skin_mix_version", 0) < 3 and
                rig_modifier(obj) and not topology_error(obj)):
            composite(obj)


def register():
    bpy.app.handlers.depsgraph_update_post.append(invalidate_mesh_topology)
    bpy.types.Object.skin_layers = PointerProperty(type=SkinWeightSettings)
    bpy.app.handlers.load_pre.append(clear_brush_settings)
    for handlers in (bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        handlers.append(restore_brush_settings)
    for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        handlers.append(clear_influence_cache)
        handlers.append(clear_topology_check)
    bpy.app.handlers.load_post.append(refresh_saved_composites)
    bpy.app.handlers.load_post.append(subscribe_tools)
    subscribe_tools(None)


def unregister():
    bpy.app.handlers.depsgraph_update_post.remove(invalidate_mesh_topology)
    clear_topology_check()
    bpy.app.handlers.load_pre.remove(clear_brush_settings)
    for handlers in (bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        handlers.remove(restore_brush_settings)
    _brush_settings.clear()
    for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        handlers.remove(clear_influence_cache)
        handlers.remove(clear_topology_check)
    clear_influence_cache()
    bpy.app.handlers.load_post.remove(refresh_saved_composites)
    bpy.app.handlers.load_post.remove(subscribe_tools)
    bpy.msgbus.clear_by_owner(_subscription_owner)
    if bpy.app.timers.is_registered(synchronize_tools):
        bpy.app.timers.unregister(synchronize_tools)
    del bpy.types.Object.skin_layers
