# SPDX-License-Identifier: GPL-2.0-or-later
"""ngSkinTools 2 JSON interchange for layered skin weights."""

import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import bpy
import numpy as np
from bpy.props import BoolProperty, EnumProperty, StringProperty
from bpy.types import Operator
from bpy_extras.io_utils import ExportHelper, ImportHelper
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import barycentric_transform

from . import skin_layers as skin
from .skin_layers_storage import original_vertex_order
from .skin_layers_tools import group_for_bone, mirrored_bone


def maya_points(points, matrix, unit):
    """ngSkinTools stores world space coordinates, in Maya centimeters (Y up)."""
    m = np.asarray(matrix, dtype=np.float64)
    world = np.asarray(points) @ m[:3, :3].T + m[:3, 3]
    return world[..., [0, 2, 1]] * np.array((unit, unit, -unit))


def positions(obj, unit):
    coords = np.empty(len(obj.data.vertices) * 3, dtype=np.float32)
    obj.data.vertices.foreach_get("co", coords)
    return maya_points(coords.reshape(-1, 3), obj.matrix_world, unit)


def triangles(mesh):
    mesh.calc_loop_triangles()
    verts = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int32)
    loops = np.empty_like(verts)
    mesh.loop_triangles.foreach_get("vertices", verts)
    mesh.loop_triangles.foreach_get("loops", loops)
    return verts.reshape(-1, 3), loops.reshape(-1, 3)


def corner_uvs(mesh):
    layer = mesh.uv_layers.active
    if layer is None:
        raise ValueError(f"{mesh.name} needs an active UV map")
    values = np.empty(len(mesh.loops) * 2, dtype=np.float32)
    layer.uv.foreach_get("vector", values)
    if not np.isfinite(values).all():
        raise ValueError(f"{mesh.name} contains invalid UVs")
    return values.reshape(-1, 2)


def export_data(obj, unit, *, for_file=True):
    def pack(values):
        return values.ravel().tolist() if for_file else values

    state, mesh = obj.skin_layers, obj.data
    rig = skin.rig_modifier(obj).object
    verts, loops = triangles(mesh)
    mesh_data = dict(triangles=pack(verts), vertPositions=pack(positions(obj, unit)))
    extra = {"groups": []}
    if for_file and mesh.uv_layers.active:
        extra["triangleUVs"] = corner_uvs(mesh)[loops].ravel().tolist()
    influences = []
    channel_index = {}
    for group in skin.channels(obj):
        bone = rig.data.bones[group.name]
        path = "|" + "|".join(p.name for p in [*reversed(bone.parent_recursive), bone])
        channel_index[group.skin_channel] = len(influences)
        pivot = maya_points(bone.head_local, rig.matrix_world, unit).tolist()
        influences.append(dict(index=len(influences), path=path, pivot=pivot, labelText="", labelSide=0))
        if "xbiped_legacy_name" in bone:
            extra.setdefault("legacyBones", {})[bone.name] = bone["xbiped_legacy_name"]
    if not influences:
        raise ValueError("The source mesh has no skin influences")
    layers = []
    ids = {layer.key: i for i, layer in enumerate(state.layers, 1)}
    for layer in state.layers:
        prefix = skin.layer_key(state, layer) + "_"
        children = [ids[l.key] for l in skin.children(state, layer.key)]
        if layer.is_group and not layer.restore_leaf:
            extra["groups"].append(ids[layer.key])
        weights = {str(i): pack(skin.read_values(mesh, prefix + str(ch)))
                   for ch, i in channel_index.items() if prefix + str(ch) in mesh.attributes}
        layers.append(dict(id=ids[layer.key], name=layer.name, enabled=layer.enabled, opacity=layer.opacity,
                           parentId=ids.get(layer.parent_key), children=children,
                           index=next(i for i, l in enumerate(skin.children(state, layer.parent_key)) if l == layer),
                           paintTarget=None, paintTargets=[], mask=pack(skin.read_values(mesh, prefix + "mask", 1)),
                           influences=weights, effects=dict(mirrorMask=False, mirrorWeights=False,
                                                            mirrorDq=False, mirrorDirection=1)))
    return dict(mesh=mesh_data, influences=influences, layers=layers, xblender=extra)


def array(value, width, label, integer=False):
    data = np.asarray(value)
    if data.size % width or (integer and data.size and data.dtype.kind not in 'iu'):
        raise ValueError(f"Invalid {label}")
    data = data.astype(np.int64 if integer else np.float64).reshape(-1, width)
    if not np.isfinite(data).all():
        raise ValueError(f"Invalid {label}")
    return data


def geometry(data):
    coords = array(data["mesh"]["vertPositions"], 3, "source vertex positions")
    tris = array(data["mesh"]["triangles"], 3, "source triangles", integer=True)
    if not len(coords) or np.any(tris < 0) or np.any(tris >= len(coords)):
        raise ValueError("Invalid source vertex or triangle indices")
    return coords, tris


def surface_map(source, tris, surface, queries, target_positions):
    """One interpolation per vertex. Resolve equal UV hits by 3D distance, then triangle order."""
    valid = np.flatnonzero(np.linalg.norm(np.cross(surface[:, 1] - surface[:, 0],
                                                   surface[:, 2] - surface[:, 0]), axis=1) > 1e-18)
    if not len(valid):
        raise ValueError("No non-degenerate source triangles for this matching mode")
    corners = surface[valid].reshape(-1, 3)
    tree = BVHTree.FromPolygons(corners.tolist(), np.arange(len(corners)).reshape(-1, 3).tolist(), all_triangles=True)
    basis = tuple(Vector(v) for v in np.eye(3))
    indices = np.empty((len(queries), 3), dtype=np.int64)
    factors = np.empty((len(queries), 3), dtype=np.float64)
    for i, samples in enumerate(queries):
        best = None
        for sample in samples:
            hit = tree.find_nearest(sample)
            if hit[2] is None:
                raise ValueError(f"No source triangle near vertex {i}")
            hits = (hit,) if target_positions is None else tree.find_nearest_range(sample, hit[3] + 1e-7)
            for point, _, face, distance in hits or (hit,):
                face = valid[face]
                bary = np.clip(barycentric_transform(point, *map(Vector, surface[face]), *basis), 0, 1)
                total = bary.sum()
                if not np.isfinite(total) or total == 0:
                    raise ValueError("Cannot interpolate a degenerate source triangle")
                bary /= total
                spatial = 0 if target_positions is None else np.linalg.norm(
                    bary @ source[tris[face]] - target_positions[i])
                key = (round(distance, 7), spatial, face)
                if best is None or key < best:
                    best = key
                    indices[i], factors[i] = tris[face], bary
        if best is None:
            raise ValueError(f"Target vertex {i} has no UV coordinates")
    return indices, factors


def vertex_map(data, obj, mode, unit, uv_source):
    source, tris = geometry(data)
    if mode == 'vertexId':
        if len(source) != len(obj.data.vertices):
            raise ValueError("Vertex ID matching requires the same vertex count and order")
        state = obj.skin_layers
        if (state.prefix and not original_vertex_order(obj.data.attributes.get(state.prefix), state.vertex_count) and
                not np.allclose(source, positions(obj, unit), rtol=0, atol=1e-6)):
            raise ValueError("Vertex order cannot be verified after a topology edit; "
                             "choose Closest Surface Point or UV Space")
        return len(source), None
    target = positions(obj, unit)
    if mode == 'closestPoint':
        mapping = surface_map(source, tris, source[tris], target[:, None, :], None)
    elif mode == 'uvSpace':
        raw = data.get("xblender", {}).get("triangleUVs")
        if raw is not None:
            uv = array(raw, 2, "source UV coordinates")
            if len(uv) != tris.size:
                raise ValueError("Source UV count does not match triangles")
            uv = uv.reshape(-1, 3, 2)
        else:
            if uv_source is None or uv_source.type != 'MESH' or len(uv_source.data.vertices) != len(source):
                raise ValueError("File contains no UVs: choose the original source mesh with matching vertex IDs")
            tris, loops = triangles(uv_source.data)
            uv = corner_uvs(uv_source.data)[loops]
        surface = np.pad(uv, ((0, 0), (0, 0), (0, 1)))
        samples = [set() for _ in target]
        for loop, (u, v) in zip(obj.data.loops, corner_uvs(obj.data)):
            samples[loop.vertex_index].add((float(u), float(v), 0.0))
        mapping = surface_map(source, tris, surface, samples, target)
    else:
        raise ValueError("Unknown matching method")
    return len(source), mapping


def transfer(values, count, mapping):
    vec = np.asarray(values, dtype=np.float32)
    if vec.shape != (count,) or not np.isfinite(vec).all() or np.any(vec < 0) or np.any(vec > 1.000001):
        raise ValueError("Invalid layer weight or mask array")
    if mapping is None:
        return vec
    inds, bary = mapping
    return np.einsum('ij,ij->i', vec[inds], bary).astype(np.float32)


def plan_import(data, obj, mode, unit, uv_source):
    count, mapping = vertex_map(data, obj, mode, unit, uv_source)
    bones = skin.rig_modifier(obj).object.data.bones
    aliases = {b["xbiped_legacy_name"]: b for b in bones if "xbiped_legacy_name" in b}
    source_aliases = data.get("xblender", {}).get("legacyBones", {})
    influences = {}
    for influence in data["influences"]:
        index = str(influence["index"])
        if index in influences:
            raise ValueError(f"Duplicate influence {index}")
        name = (influence.get("path") or influence["name"]).split("|")[-1]
        short = name.rsplit(":", 1)[-1]
        bone = bones.get(name) or bones.get(short) or aliases.get(short)
        if bone is None and short in source_aliases:
            legacy = source_aliases[short]
            bone = aliases.get(legacy) or bones.get(legacy)
        influences[index] = (name, bone.name if bone and bone.use_deform else None)
    nodes = {l["id"]: l for l in data["layers"]}
    if not nodes or len(nodes) != len(data["layers"]) or None in nodes:
        raise ValueError("Missing layers or duplicate layer IDs")
    children = {}
    for lid, node in nodes.items():
        parent = node["parentId"]
        if parent is not None and parent not in nodes:
            raise ValueError("Unknown parent layer")
        children.setdefault(parent, []).append(lid)
    groups = set(data.get("xblender", {}).get("groups", []))

    def ordered(parent):
        return sorted(children.get(parent, ()), key=lambda lid: nodes[lid]["index"])
    pending = ordered(None)[::-1]
    plan = []
    bound = {}
    while pending:
        lid = pending.pop()
        node = nodes[lid]
        kids = ordered(lid)
        if "children" in node and set(node["children"]) != set(kids):
            raise ValueError("Inconsistent layer hierarchy")
        pending.extend(reversed(kids))
        is_group = bool(kids) or lid in groups
        if node.get("dq") or any(node.get("effects", {}).get(k) for k in ("mirrorWeights", "mirrorMask", "mirrorDq")):
            raise ValueError(f"Layer {node['name']} uses unsupported DQ weights or live mirror effects")
        opacity = float(node["opacity"])
        if not 0 <= opacity <= 1 or not isinstance(node["name"], str):
            raise ValueError("Invalid layer name or opacity")
        weights = {}
        for index, values in node["influences"].items():
            name, target = influences[index]
            vec = transfer(values, count, mapping)
            if target is None:
                if np.any(vec):
                    raise ValueError(f"No matching deform bone for {name}")
                continue
            if target in weights or bound.setdefault(target, index) != index:
                raise ValueError(f"Ambiguous bone mapping for {target}")
            weights[target] = vec
        mask = node.get("mask")
        mask = transfer(mask, count, mapping) if mask is not None and len(mask) else None
        plan.append((lid, node["parentId"], node["name"], bool(node["enabled"]), opacity, is_group,
                     bool(kids) and lid not in groups, mask, weights))
    if len(plan) != len(nodes):
        raise ValueError("Cyclic layer hierarchy")
    return plan


def check_binding(obj):
    mod = skin.rig_modifier(obj)
    if mod is None:
        raise ValueError("Select a mesh bound to one armature")
    if obj.skin_layers.prefix:
        if obj.get("_skin_armature") != mod.object or obj.get("_skin_modifier") != mod.persistent_uid:
            raise ValueError("Restore the original armature binding")
    return mod


def layer_path(state, layer):
    """Name and occurrence at each level, independent of regenerated layer IDs."""
    path = []
    while layer:
        siblings = skin.children(state, layer.parent_key)
        matches = [s.key for s in siblings if s.name == layer.name and s.is_group == layer.is_group]
        path.append((layer.name, layer.is_group, matches.index(layer.key)))
        layer = state.layers[skin.layer_index(state, layer.parent_key)] if layer.parent_key else None
    return tuple(reversed(path))


def append_layers(context, obj, plan, *, replace=False, reset_mutes=False):
    if "_paint_other_groups" in obj:
        raise ValueError("Turn off Non-Bone Groups before changing skin layers")
    mod = check_binding(obj)
    state, mesh = obj.skin_layers, obj.data
    if not obj.is_editable or not mesh.is_editable or obj.mode == 'EDIT':
        raise ValueError("The target mesh must be editable and outside Edit Mode")
    # All mapping and file validation has finished. Keep enough of the original
    # stack to undo partial attribute/group creation if Blender rejects a write.
    previous = {k: obj[k] for k in obj.keys() if k.startswith("_skin_")}
    settings = {k: getattr(state, k) for k in ("prefix", "vertex_count", "index", "influence", "bone_index")}
    attrs = set(mesh.attributes.keys())
    channels = {g.name: g.skin_channel for g in obj.vertex_groups}
    group_index = obj.vertex_groups.active_index
    previous_count = len(state.layers)
    old_prefix = state.prefix
    include_base = not replace
    replace = bool(old_prefix and (replace or skin.topology_error(obj)))
    previous_path = layer_path(state, skin.current_layer(state)) if replace else None
    try:
        if reset_mutes and "_skin_muted" in previous:
            previous["_skin_muted"] = dict(obj["_skin_muted"])
            del obj["_skin_muted"]
        if replace:
            # Stage a new namespace. The old layers have no attributes in it, so
            # they contribute nothing during compositing and remain intact on failure.
            state.prefix = ".skin_" + skin.token()
            state.vertex_count = len(mesh.vertices)
            skin.copy_marker(mesh, None, state.prefix)
            obj["_skin_vertex_count"] = state.vertex_count
        elif state.prefix:
            skin.unique_storage(obj)
        else:
            skin.initialize(obj, mod, include_base=include_base)
        keys = {}
        for lid, parent, name, enabled, opacity, group, restore_leaf, mask, weights in plan:
            layer = state.layers.add()
            layer.name, layer.key = name, skin.token()
            layer.parent_key, layer.is_group = keys.get(parent, ""), group
            layer.restore_leaf = restore_leaf
            layer["enabled"], layer["opacity"] = enabled, opacity
            keys[lid] = layer.key
            prefix = skin.layer_key(state, layer) + "_"
            skin.write_values(mesh, prefix + "mask", np.ones(len(mesh.vertices),
                              dtype=np.float32) if mask is None else mask)
            for bone, vec in weights.items():
                channel = group_for_bone(obj, bone).skin_channel
                skin.write_values(mesh, prefix + str(channel), vec)
        # A half-mesh may only have weights for one side. Mirror still needs a
        # destination channel for the other bone, even if no layer painted it.
        if any(m.type == 'MIRROR' and m.use_mirror_vertex_groups for m in obj.modifiers):
            bones = mod.object.data.bones
            for channel in skin.channels(obj):
                opposite = bpy.utils.flip_name(channel.name)
                if opposite != channel.name and opposite in bones and bones[opposite].use_deform:
                    group_for_bone(obj, opposite)
        obj["_skin_source"] = state.prefix
        skin.ensure_paint_influence(obj, skin.channels(obj))
        state.index = len(state.layers) - 1
        skin.composite(obj)
    except Exception:
        while len(state.layers) > previous_count:
            state.layers.remove(len(state.layers) - 1)
        for key in set(mesh.attributes.keys()) - attrs:
            mesh.attributes.remove(mesh.attributes[key])
        for group in reversed(list(obj.vertex_groups)):
            if group.name not in channels:
                obj.vertex_groups.remove(group)
            elif group.skin_channel != channels[group.name]:
                group.skin_channel = channels[group.name]
        if group_index >= 0:
            obj.vertex_groups.active_index = group_index
        for key, value in settings.items():
            state[key] = value
        for key in list(obj.keys()):
            if key.startswith("_skin_") and key not in previous:
                del obj[key]
        for key, value in previous.items():
            obj[key] = value
        if previous_count and not replace:
            skin.composite(obj)
        raise
    if replace:
        for _ in range(previous_count):
            state.layers.remove(0)
        state.index = next((i for i, layer in enumerate(state.layers) if layer_path(state, layer) == previous_path),
                           len(state.layers) - 1)
        if not any(other != obj and other.type == 'MESH' and other.data == mesh and
                   other.skin_layers.prefix == old_prefix for other in bpy.data.objects):
            for key in attrs:
                if key == old_prefix or key.startswith((old_prefix + "_", old_prefix + ".")):
                    mesh.attributes.remove(mesh.attributes[key])
    for key in ("_paint_other_groups", "_skin_deform_source"):
        if key in obj:
            del obj[key]
    skin.activate_paint_tool(context, obj, True)


def native_bone_layer_plan(obj, mod):
    bones = mod.object.data.bones
    groups = {g.index: g.name for g in obj.vertex_groups if (bone := bones.get(g.name)) and bone.use_deform}
    weights = skin.native_weights(obj, groups)
    if not weights:
        raise ValueError("No native weights on deform bones")

    # A single Base layer caps a vertex's total at one. Preserve its result even
    # for unnormalized input, while keeping the native values editable per bone.
    total = np.maximum(1.0, sum(weights.values()))
    over_capacity = np.any(total > 1)
    plan = []
    for name in groups.values():
        if name not in weights:
            continue
        members = {name: weights.pop(name)}
        opposite = mirrored_bone(obj, obj.vertex_groups[name])
        if opposite and opposite.name in weights:
            members[opposite.name] = weights.pop(opposite.name)
        mask = None
        if over_capacity:
            subtotal = sum(members.values())
            mask = np.where(subtotal > 0, np.maximum(1.0, subtotal) / total, 1.0)
        plan.append((len(plan), None, " / ".join(members), True, 1.0, False, False, mask, members))
    return plan


class PAINT_OT_skin_rebuild_layers(Operator):
    bl_idname = "paint.skin_rebuild_layers"
    bl_label = "Clear Layers and Rebuild from Native Weights"
    bl_description = "Replace the old layer stack with one Base layer using this mesh's current deform weights"
    bl_options = {'INTERNAL', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(skin.rig_modifier(obj) and obj.is_editable and obj.data.is_editable and
                    obj.mode != 'EDIT' and obj.skin_layers.prefix and "_paint_other_groups" not in obj)

    def execute(self, context):
        obj = context.active_object
        try:
            mod = check_binding(obj)
            if not skin.topology_error(obj):
                self.report({'WARNING'}, "The layer stack already matches the current mesh")
                return {'CANCELLED'}
            bones = mod.object.data.bones
            groups = {g.index: g.name for g in obj.vertex_groups
                      if (bone := bones.get(g.name)) and bone.use_deform}
            base = (0, None, "Base", True, 1.0, False, False, None, skin.native_weights(obj, groups))
            append_layers(context, obj, [base], replace=True, reset_mutes=True)
        except (ValueError, RuntimeError) as exc:
            self.report({'ERROR'}, f"Could not rebuild skin layers: {exc}")
            return {'CANCELLED'}
        self.report({'INFO'}, "Rebuilt the Base layer from the current native weights")
        return {'FINISHED'}


class PAINT_OT_skin_convert_native(Operator):
    bl_idname = "paint.skin_convert_native"
    bl_label = "Convert to Skin Tools by Bone"
    bl_description = "Split native deform weights into layers, keeping mirrored bones together"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(skin.rig_modifier(obj) and obj.is_editable and obj.data.is_editable
                    and obj.mode != 'EDIT' and "_skin_source" not in obj and "_paint_other_groups" not in obj)

    def invoke(self, context, event):
        if context.active_object.skin_layers.layers:
            return context.window_manager.invoke_confirm(
                self, event, message="Replace existing Skin Tools layers with the current native weights?")
        return self.execute(context)

    def execute(self, context):
        obj = context.active_object
        try:
            mod = check_binding(obj)
            plan = native_bone_layer_plan(obj, mod)
            active = obj.vertex_groups.active
            index = next((i for i, node in enumerate(plan) if active and active.name in node[-1]), 0)
            members = plan[index][-1]
            bone_name = active.name if active and active.name in members else next(iter(members))
            append_layers(context, obj, plan, replace=True, reset_mutes=True)
        except (ValueError, RuntimeError) as exc:
            self.report({'WARNING'}, str(exc))
            return {'CANCELLED'}
        obj.skin_layers.index = index
        skin.select_influence(obj, mod.object.data.bones[bone_name])
        self.report({'INFO'}, f"Converted native weights to {len(plan)} layers")
        return {'FINISHED'}


class PAINT_OT_skin_export_layers(Operator, ExportHelper):
    bl_idname = "paint.skin_export_layers"
    bl_label = "Export Skin Layers"
    bl_description = "Export the full skin layer hierarchy, masks and weights as ngSkinTools 2 JSON"
    filename_ext = ".json"
    filter_glob: StringProperty(default="*.json", options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return skin.rig_modifier(obj) is not None and bool(obj.skin_layers.layers) and obj.mode != 'EDIT'

    def execute(self, context):
        obj = context.active_object
        temporary = None
        try:
            check_binding(obj)
            state = obj.skin_layers
            edited = not original_vertex_order(obj.data.attributes.get(state.prefix), state.vertex_count)
            if edited:
                # Mesh edit operations carry point attributes to the edited vertices.
                # Export those surviving values with the geometry they now belong to.
                for layer in obj.skin_layers.layers:
                    mask = obj.data.attributes.get(skin.layer_key(obj.skin_layers, layer) + "_mask")
                    if mask is None or mask.domain != 'POINT' or mask.data_type != 'FLOAT':
                        raise ValueError(f"Layer data missing on the edited mesh ({layer.name}); "
                                         "import the JSON saved before editing topology")
            data = export_data(obj, context.scene.unit_settings.scale_length * 100)
            path = Path(self.filepath)
            with NamedTemporaryFile(mode="w", dir=path.parent, delete=False, encoding="utf8") as stream:
                temporary = Path(stream.name)
                json.dump(data, stream, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
            os.replace(temporary, path)
        except (OSError, ValueError, RuntimeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        finally:
            if temporary and temporary.exists():
                temporary.unlink()
        suffix = " from the current mesh topology" if edited else ""
        self.report({'INFO'}, f"Exported {len(data['layers'])} skin layers{suffix}")
        return {'FINISHED'}


class PAINT_OT_skin_import_layers(Operator, ImportHelper):
    bl_idname = "paint.skin_import_layers"
    bl_label = "Import Skin Layers"
    bl_description = "Transfer layers onto the current mesh; replace the old stack when its topology has changed"
    bl_options = {'UNDO'}
    filename_ext = ".json"
    filter_glob: StringProperty(default="*.json", options={'HIDDEN'})
    mode: EnumProperty(name="Vertex Matching", default='closestPoint', items=(
        ('closestPoint', "Closest Surface Point", "Interpolate on the closest source triangle in 3D"),
        ('uvSpace', "UV Space", "Interpolate on triangles of the active UV maps"),
        ('vertexId', "Vertex ID", "Copy weights by index for meshes with the same vertex order"),
    ))
    replace_existing: BoolProperty(name="Replace Existing Layers", default=False,
                                  description="Use the imported stack instead of appending above the existing layers")
    source_uv_mesh: StringProperty(name="Source UV Mesh",
                                   description="Original mesh with matching source vertex order for files without UVs")

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (skin.rig_modifier(obj) is not None and obj.is_editable and obj.data.is_editable
                and obj.mode != 'EDIT' and "_paint_other_groups" not in obj)

    def draw(self, context):
        obj = context.active_object
        if obj and obj.type == 'MESH' and obj.skin_layers.prefix:
            if skin.topology_error(obj):
                self.layout.label(text="Topology changed: import replaces existing layers", icon='INFO')
            else:
                self.layout.prop(self, "replace_existing")
        self.layout.prop(self, "mode")
        if self.mode == 'uvSpace':
            self.layout.prop_search(self, "source_uv_mesh", bpy.data, "objects", text="Source UV Mesh")

    def execute(self, context):
        obj = context.active_object
        try:
            check_binding(obj)
            with open(self.filepath, encoding="utf-8-sig") as stream:
                data = json.load(stream)
            source = bpy.data.objects.get(self.source_uv_mesh) if self.source_uv_mesh else None
            unit = context.scene.unit_settings.scale_length * 100
            plan = plan_import(data, obj, self.mode, unit, source)
            append_layers(context, obj, plan, replace=self.replace_existing)
        except (OSError, ValueError, TypeError, KeyError, IndexError, OverflowError, AttributeError, RuntimeError) as exc:
            self.report({'ERROR'}, f"Could not import skin layers: {exc}")
            return {'CANCELLED'}
        # A topology edit can discard the selection but leave paint masking enabled.
        # Retain nonempty selections and the authored masks on every skin layer.
        message = f"Imported {len(plan)} skin layers"
        empty = skin.empty_selection_mask(obj.data)
        if empty:
            setattr(obj.data, empty, False)
            label = "face" if empty == "use_paint_mask" else "vertex"
            message += f"; turned off empty {label} selection mask"
        self.report({'INFO'}, message)
        return {'FINISHED'}


def object_transfer_data(source, unit):
    mod = skin.rig_modifier(source)
    if mod is None or source.mode == 'EDIT':
        raise ValueError("Choose a source mesh bound to one armature outside Edit Mode")
    if "_skin_source" in source or "_skin_deform_source" in source:
        check_binding(source)
        error = skin.topology_error(source)
        if error:
            raise ValueError(error)
        return export_data(source, unit, for_file=False)

    bones = mod.object.data.bones
    groups = {g.index: g.name for g in source.vertex_groups if g.name in bones and bones[g.name].use_deform}
    weights = skin.native_weights(source, groups)
    if not weights:
        raise ValueError("The source mesh has no weighted deform groups")
    tris, _ = triangles(source.data)
    return dict(mesh=dict(vertPositions=positions(source, unit), triangles=tris),
                influences=[dict(index=i, name=name) for i, name in enumerate(weights)],
                layers=[dict(id=1, parentId=None, index=0, name=source.name, enabled=True, opacity=1.0,
                             influences={str(i): vec for i, vec in enumerate(weights.values())})],
                xblender=dict(legacyBones={name: bones[name]["xbiped_legacy_name"] for name in weights
                                          if "xbiped_legacy_name" in bones[name]}))


def prune_mapped_layers(plan):
    """Keep sampled paint with coverage on the target and its ancestor groups."""
    masks = {}
    keep = set()
    for lid, parent, _, _, _, group, _, mask, weights in plan:
        coverage = masks.get(parent)
        if mask is not None:
            coverage = mask > 0 if coverage is None else coverage & (mask > 0)
        if group:
            masks[lid] = coverage
        elif any(np.any(values > 0, where=coverage) if coverage is not None else np.any(values > 0)
                 for values in weights.values()):
            keep.add(lid)
    for lid, parent, *_ in reversed(plan):
        if lid in keep and parent is not None:
            keep.add(parent)
    return [entry for entry in plan if entry[0] in keep]


def order_mapped_modifiers(target, source, armature):
    # Shrinkwrap to the posed donor is a finishing step. Running it before skinning
    # moves vertices toward the posed body and then deforms them a second time.
    modifiers = target.modifiers
    before_armature = list(modifiers)[:modifiers.find(armature.name)]
    wraps = [m for m in before_armature if m.type == 'SHRINKWRAP' and m.target == source]
    if wraps:
        last_mirror = max((i for i, m in enumerate(before_armature) if m.type == 'MIRROR'), default=-1)
        insertion = max(last_mirror + 1, modifiers.find(wraps[0].name))
        modifiers.move(modifiers.find(armature.name), insertion)
        for wrap in reversed(wraps):
            index = modifiers.find(wrap.name)
            arm_index = modifiers.find(armature.name)
            if index < arm_index:
                modifiers.move(index, arm_index)


def map_native_weights(source, target, replace):
    """Sample the donor's active weight source onto native vertex groups in rest space."""
    if source.type != 'MESH' or source.mode == 'EDIT' or not target.data.vertices:
        raise ValueError("Choose a source mesh outside Edit Mode and a target with vertices")
    src_mod, dst_mod = skin.rig_modifier(source), skin.rig_modifier(target)
    bones = src_mod.object.data.bones if src_mod else None
    other = "_paint_other_groups" in target
    if other:
        excluded = skin.deform_bone_names(source) | skin.deform_bone_names(target)
        groups = [g for g in source.vertex_groups if g.name not in excluded]
    else:
        groups = [g for g in source.vertex_groups if bones is None or
                  (g.name in bones and bones[g.name].use_deform)]
    if not other and ("_skin_source" in source or "_skin_deform_source" in source):
        check_binding(source)
        if error := skin.topology_error(source):
            raise ValueError(error)
        weights = {g.name: skin.read_values(source.data, source.skin_layers.prefix + "_r" + str(g.skin_channel))
                   for g in groups if g.skin_channel}
    else:
        weights = skin.native_weights(source, {g.index: g.name for g in groups})
    target_bones = dst_mod.object.data.bones if dst_mod else None
    coords = positions(source, 1.)
    tris, _ = triangles(source.data)
    mapping = surface_map(coords, tris, coords[tris], positions(target, 1.)[:, None, :], None)
    mapped = {}
    for name, values in weights.items():
        if not other and target_bones is not None and (name not in target_bones or not target_bones[name].use_deform):
            continue
        group = target.vertex_groups.get(name)
        if group and (group.lock_weight or not replace):
            continue
        mapped[name] = transfer(values, len(coords), mapping)
    if not mapped:
        raise ValueError("No matching unlocked vertex groups to transfer")
    if target.data.users > 1:
        target.data = target.data.copy()
    if not other and src_mod and not any(m.type == 'ARMATURE' for m in target.modifiers):
        mod = target.modifiers.new("Armature", 'ARMATURE')
        mod.object = src_mod.object
        mod.use_deform_preserve_volume = src_mod.use_deform_preserve_volume
    vertices = list(range(len(target.data.vertices)))
    for name, values in mapped.items():
        group = target.vertex_groups.get(name)
        if group:
            group.remove(vertices)
        else:
            group = target.vertex_groups.new(name=name)
        for i in np.flatnonzero(values):
            group.add([int(i)], float(values[i]), 'REPLACE')
    armature = skin.rig_modifier(target)
    if armature and not other:
        if any(m.type == 'MIRROR' and m.use_mirror_vertex_groups for m in target.modifiers):
            for name in mapped:
                flipped = bpy.utils.flip_name(name)
                if flipped in armature.object.data.bones and flipped not in target.vertex_groups:
                    target.vertex_groups.new(name=flipped)
        order_mapped_modifiers(target, source, armature)
    target.data.update()
    return len(mapped)


class PAINT_OT_skin_map_from_object(Operator):
    bl_idname = "paint.skin_map_from_object"
    bl_label = "Map Weights from Object"
    bl_description = "Sample the closest surface of the source mesh in its bind position"
    bl_options = {'UNDO'}

    replace_existing: BoolProperty(name="Replace Existing Layers", default=True)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (obj is not None and obj.type == 'MESH' and obj.is_editable and obj.data.is_editable
                and obj.mode != 'EDIT' and not skin.active_topology_error(obj)
                and ("_skin_source" not in obj or skin.rig_modifier(obj) is not None or
                                            not any(m.type == 'ARMATURE' for m in obj.modifiers)))

    def invoke(self, context, event):
        self._target = context.active_object
        self._target.skin_layers.transfer_source = None
        return context.window_manager.invoke_props_dialog(self, width=360)

    def draw(self, context):
        target = self._target
        self.layout.label(text=target.name, icon='IMPORT')
        self.layout.prop(target.skin_layers, "transfer_source")
        if target.skin_layers.prefix or target.vertex_groups:
            self.layout.prop(self, "replace_existing", text="Replace Existing Layers" if "_skin_source" in target
                             else "Replace Matching Groups")

    def cancel(self, context):
        self._target.skin_layers.transfer_source = None

    def execute(self, context):
        target = getattr(self, "_target", context.active_object)
        if "_skin_source" in target and (error := skin.topology_error(target)):
            self.report({'WARNING'}, error)
            return {'CANCELLED'}
        source = target.skin_layers.transfer_source
        target.skin_layers.transfer_source = None
        if source is None or source == target:
            self.report({'ERROR'}, "Choose a different mesh as the source")
            return {'CANCELLED'}
        if "_skin_source" not in target:
            try:
                count = map_native_weights(source, target, self.replace_existing)
            except (ValueError, RuntimeError) as exc:
                self.report({'ERROR'}, str(exc))
                return {'CANCELLED'}
            self.report({'INFO'}, f"Mapped {count} native vertex groups from {source.name}")
            return {'FINISHED'}
        new_mod = None
        shared_mesh = None
        try:
            unit = context.scene.unit_settings.scale_length * 100
            data = object_transfer_data(source, unit)
            if not any(m.type == 'ARMATURE' for m in target.modifiers):
                source_mod = skin.rig_modifier(source)
                new_mod = target.modifiers.new("Armature", 'ARMATURE')
                new_mod.object = source_mod.object
                new_mod.use_deform_preserve_volume = source_mod.use_deform_preserve_volume
            armature = check_binding(target)
            mapped = plan_import(data, target, 'closestPoint', unit, None)
            plan = prune_mapped_layers(mapped)
            if not plan:
                raise ValueError("No mapped layers have weight coverage on the target")
            if target.data.users > 1:
                shared_mesh = target.data
                target.data = shared_mesh.copy()
            append_layers(context, target, plan, replace=self.replace_existing)
        except (ValueError, TypeError, KeyError, IndexError, OverflowError, AttributeError, RuntimeError) as exc:
            if shared_mesh is not None and target.data != shared_mesh:
                copy = target.data
                target.data = shared_mesh
                bpy.data.meshes.remove(copy)
            if new_mod is not None:
                target.modifiers.remove(new_mod)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        order_mapped_modifiers(target, source, armature)
        self.report({'INFO'}, f"Mapped {len(plan)} layers from {source.name} to {target.name}; "
                              f"skipped {len(mapped) - len(plan)} empty layers")
        return {'FINISHED'}


classes = (PAINT_OT_skin_import_layers, PAINT_OT_skin_export_layers, PAINT_OT_skin_map_from_object,
           PAINT_OT_skin_convert_native, PAINT_OT_skin_rebuild_layers)
