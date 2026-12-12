# SPDX-License-Identifier: GPL-2.0-or-later
"""Run Blender Cloth on a reduced skinned surface and transfer displacements to its display mesh."""
import sys
import uuid

import bpy
import numpy as np
from bpy.app.translations import pgettext_iface as iface_
from bpy.props import BoolProperty, EnumProperty, FloatProperty, FloatVectorProperty, IntProperty, PointerProperty, StringProperty
from _xblender_cloth_layers import cloth_binding
from _xblender_soft_body_region import DEFORM_TYPES, group_weights
import _xbone_collision as collision
from _xcloth_capsule import sync_shape
from _xblender_live import indented, redraw_preview_controls
import _xbone_interactive_preview as mesh_player

TAG = "_xblender_proxy_cloth"
THICKNESS = ".proxy_cloth_thickness"
SOURCE = ".proxy_cloth_source"
PARTNER = ".proxy_cloth_partner"
BARY = ".proxy_cloth_weights"
IDS = [".proxy_cloth_index_" + str(i) for i in range(3)]
# Public: what this cloth adds to its skinned surface, for garments that ride on it.
OFFSET = "proxy_cloth_offset"
FOLLOW_IDS = [".proxy_cloth_follow_" + str(i) for i in range(3)]
FOLLOW_WEIGHTS = ".proxy_cloth_follow_weights"
_preview = None
_wire_handler = None


def get_enabled(settings):
    if "enabled" in settings:
        return settings["enabled"]
    # Files saved before the switch already have an active binding.
    return bool(internal_solver(settings.id_data) or owned_mods(settings.id_data))


def set_enabled(settings, value):
    settings["enabled"] = value
    if value:
        settings["added"] = True


def has_proxy_cloth(obj):
    cfg = obj.proxy_cloth
    return cfg.enabled or cfg.get("added", False) or bool(proxy_solver(obj))


def set_modifier_enabled(mod, state, key, enabled):
    if not enabled and key not in state:
        state[key] = [mod.show_viewport, mod.show_render]
        mod.show_viewport = mod.show_render = False
    elif enabled and key in state:
        mod.show_viewport, mod.show_render = map(bool, state[key])
        del state[key]


def sync_proxy(settings, context):
    obj = settings.id_data
    if not settings.enabled and _preview and _preview.owner == obj:
        stop_preview()
    if not settings.enabled:
        import _xbone_collision_view as view
        editor = view.editing()
        if editor and editor.rig == obj:
            view.finish_editor()
    solver = internal_solver(obj)
    if solver:
        set_modifier_enabled(solver, settings, "solver_visibility", settings.enabled)
    for m in transfer_mods(obj):
        set_modifier_enabled(m, settings, m.node_group[TAG] + "_visibility", settings.enabled)
    for mod in owned_mods(obj):
        group = mod.node_group
        set_modifier_enabled(mod, settings, group[TAG] + "_visibility", settings.enabled)
        proxy = group.get('proxy')
        if not proxy:
            continue
        # Duplicated objects can share the same binding until one is rebuilt.
        owners = [settings] if group.users == 1 else [
            o.proxy_cloth for o in bpy.data.objects if o.type == 'MESH' and
            any(m.node_group == group for m in owned_mods(o))]
        cloth = next((m for m in proxy.modifiers if m.type == 'CLOTH'), None)
        if cloth:
            set_modifier_enabled(cloth, proxy, TAG + "_visibility", any(s.enabled for s in owners))
        if context.view_layer and proxy.name in context.view_layer.objects:
            proxy.hide_set(not any(s.enabled and s.show_proxy for s in owners))
        proxy.color = (*settings.wire_color, 1.)
        sync_local_views(context, proxy, [s.id_data for s in owners])
    if solver and not bpy.app.background:
        redraw_preview_controls()


def sync_local_views(context, proxy, owners):
    # The cage can be rebuilt after entering Local View. Each area owns a separate
    # membership mask, so only join views containing one of this binding's owners.
    for win in context.window_manager.windows:
        if win.view_layer.objects.get(proxy.name) != proxy:
            continue
        for area in win.screen.areas:
            space = area.spaces.active
            if area.type == 'VIEW_3D' and space.local_view and any(o.local_view_get(space) for o in owners):
                proxy.local_view_set(space, True)
                area.tag_redraw()


def proxy_collision_distance(mesh, world_matrix, prop):
    # Collision distances are in world units. A fixed 15 mm shell can span a
    # whole triangle on a collar and push it away from an otherwise valid pose.
    coords = np.empty((len(mesh.vertices), 3), dtype=np.float32)
    mesh.vertices.foreach_get('co', coords.ravel())
    edges = np.empty((len(mesh.edges), 2), dtype=np.int32)
    mesh.edges.foreach_get('vertices', edges.ravel())
    delta = (coords[edges[:, 1]] - coords[edges[:, 0]]) @ np.asarray(world_matrix.to_3x3()).T
    lengths = np.linalg.norm(delta, axis=1)
    lengths = lengths[np.isfinite(lengths) & (lengths > 0)]
    if not len(lengths):
        return prop.default
    return float(np.clip(.1 * np.median(lengths), prop.hard_min, prop.default))


def update_collision_distance(settings, _context):
    proxy = settings.id_data
    cloth = internal_solver(proxy) if settings.cage else next((m for m in proxy.modifiers if m.type == 'CLOTH'), None)
    if settings.auto_collision_distance and cloth and not cloth.point_cache.is_baked:
        params = cloth.collision_settings
        params.distance_min = proxy_collision_distance(
            settings.cage or proxy.data, proxy.matrix_world, params.bl_rna.properties['distance_min'])


def initialize_collision_distance(proxy, cloth, previous=None):
    # Store the choice on the actual proxy, so shared display bindings agree.
    settings = proxy.proxy_cloth
    if previous and previous.proxy_cloth.is_property_set('auto_collision_distance'):
        automatic = previous.proxy_cloth.auto_collision_distance
    else:
        params = cloth.collision_settings
        automatic = (not cloth.point_cache.is_baked and not (previous or proxy).animation_data and
                     params.distance_min == params.bl_rna.properties['distance_min'].default)
    settings.auto_collision_distance = automatic


@bpy.app.handlers.persistent
def upgrade_proxies(_):
    for obj in bpy.data.objects:
        if obj.type != 'MESH':
            continue
        solver = internal_solver(obj)
        if solver and obj.is_editable and not obj.proxy_cloth.is_property_set('auto_collision_distance'):
            initialize_collision_distance(obj, solver)
        for mod in owned_mods(obj):
            proxy = mod.node_group.get('proxy')
            if not proxy or not proxy.is_editable:
                continue
            proxy.color = (*obj.proxy_cloth.wire_color, 1.)
            sync_local_views(bpy.context, proxy, [obj])
            cloth = next((m for m in proxy.modifiers if m.type == 'CLOTH'), None)
            if cloth and not proxy.get("_xcloth_solver_version") and not cloth.point_cache.is_baked:
                cloth.settings.solver_method = 'XPBD'
                proxy["_xcloth_solver_version"] = 1
            if cloth and not proxy.proxy_cloth.is_property_set('auto_collision_distance'):
                initialize_collision_distance(proxy, cloth)


def update_capsule_rig(settings, context):
    obj = settings.id_data
    if collision.CLOTH_CAPSULE in obj:
        sync_shape(obj)
    else:
        settings.capsule_joint = ""
        cloth = proxy_solver(obj)
        if cloth:
            # Request the same dependency rebuild used when changing a collision collection.
            params = cloth.collision_settings
            params.collection = params.collection


def update_capsule_display(settings, context):
    import _xbone_collision_view as view
    editor = view.editing()
    if not settings.show_capsules and editor and editor.rig == settings.id_data:
        view.finish_editor()
    redraw_preview_controls()


def change_preview_mode(settings, context):
    if _preview and _preview.owner == settings.id_data:
        stop_preview()


class ProxyClothSettings(bpy.types.PropertyGroup):
    cage: PointerProperty(type=bpy.types.Mesh, options={'HIDDEN'})
    binding: PointerProperty(type=bpy.types.Mesh, options={'HIDDEN'})
    capsule_armature: PointerProperty(name="Armature", type=bpy.types.Object,
                                      poll=lambda self, obj: obj.type == 'ARMATURE',
                                      update=update_capsule_rig)
    capsule_index: IntProperty(min=0, options=set())
    capsule_joint: StringProperty(name="Initial Joint", description="Leave empty to use the active joint", options=set())
    show_capsules: BoolProperty(name="Show Cloth Capsules", default=True, options=set(), update=update_capsule_display)
    simulation_mode: EnumProperty(name="Preview Mode", items=(
        ('TIMELINE', "Timeline", "Simulate at the timeline frame, including skipped frames"),
        ('LIVE', "Real Time", "Play the evaluated meshes in an independent preview window")),
        default='TIMELINE', options=set(), update=change_preview_mode)
    enabled: BoolProperty(name="Proxy Mesh Cloth", get=get_enabled, set=set_enabled,
                          description="Enable proxy cloth in the viewport and renders",
                          update=sync_proxy, options=set())
    region: StringProperty(name="Simulation Group")
    pins: StringProperty(name="Pin Group")
    detail: EnumProperty(name="Proxy Detail", items=[
        ('FINE', "Fine", "Retain more cloth detail"), ('MEDIUM', "Medium", "Balance mesh detail and solver cost"),
        ('COARSE', "Coarse", "Use a coarser simulation surface"), ('ORIGINAL', "Original", "Keep all simulation surface vertices"),
    ], default='MEDIUM')
    show_proxy: BoolProperty(name="Show Proxy Wire", update=sync_proxy)
    auto_collision_distance: BoolProperty(name="Automatic Collision Distance", default=True,
                                          description="Limit the object collision margin to one tenth of the "
                                                      "median proxy edge length at setup, in world space",
                                          options=set(), update=update_collision_distance)
    wire_color: FloatVectorProperty(name="Wire Color", subtype='COLOR', size=3, default=(.025, .85, .72),
                                    min=0., max=1., update=sync_proxy)
    merge_layers: BoolProperty(name="Merge Cloth Layers", default=True, options=set(),
                               description="Simulate matching front and back surfaces of this mesh as one sheet")
    follow: PointerProperty(name="Ride On", type=bpy.types.Object,
                            poll=lambda self, obj: obj.type == 'MESH' and obj != self.id_data,
                            description="Move with this proxy cloth before simulating, like a scarf lying on a shirt. "
                                        "Its displacement at the nearest surface carries this mesh, pinned parts "
                                        "included, so the two do not clip. Rebuild to apply")
    layer_distance: FloatProperty(name="Max Layer Gap", subtype='DISTANCE', min=0., precision=4,
                                  description="Maximum separation of paired surfaces; zero chooses it from the region size and edge length",
                                  options=set())


def owned_mods(obj):
    return [m for m in obj.modifiers if m.type == 'NODES' and m.node_group and m.node_group.get(TAG) in {'bind', 'apply'}]


def transfer_mods(obj):
    return [m for m in obj.modifiers if m.type == 'NODES' and m.node_group and
            m.node_group.get(TAG) in {'capture', 'transfer', 'finish', 'follow'}]


def transfer_graph(tree, role, rest, delta):
    for io in ('INPUT', 'OUTPUT'):
        tree.interface.new_socket(name="Geometry", in_out=io, socket_type='NodeSocketGeometry')
    def node(kind, x, y=0):
        n = tree.nodes.new(kind)
        n.location = (x, y)
        return n
    link = tree.links.new
    geometry = node('NodeGroupInput', 0).outputs[0]
    pos = node('GeometryNodeInputPosition', 0, -200).outputs[0]
    if role != 'capture':
        attr = node('GeometryNodeInputNamedAttribute', 0, -360)
        attr.data_type = 'FLOAT_VECTOR'
        attr.inputs['Name'].default_value = rest if role == 'transfer' else delta
        value = attr.outputs['Attribute']
    if role != 'finish':
        field = pos
        if role == 'transfer':
            diff = node('ShaderNodeVectorMath', 200, -200)
            diff.operation = 'SUBTRACT'
            link(pos, diff.inputs[0])
            link(value, diff.inputs[1])
            field = diff.outputs[0]
        store = node('GeometryNodeStoreNamedAttribute', 420)
        store.data_type = 'FLOAT_VECTOR'
        store.inputs['Name'].default_value = rest if role == 'capture' else delta
        link(geometry, store.inputs['Geometry'])
        link(field, store.inputs['Value'])
        geometry = store.outputs[0]
    if role != 'capture':
        move = node('GeometryNodeSetPosition', 660)
        link(geometry, move.inputs['Geometry'])
        link(value, move.inputs['Position' if role == 'transfer' else 'Offset'])
        if role == 'finish':
            public = node('GeometryNodeStoreNamedAttribute', 770, 120)
            public.data_type = 'FLOAT_VECTOR'
            public.inputs['Name'].default_value = OFFSET
            link(move.outputs[0], public.inputs['Geometry'])
            link(value, public.inputs['Value'])
            move = public
        clean = node('GeometryNodeRemoveAttribute', 880)
        clean.inputs['Name'].default_value = rest if role == 'transfer' else delta
        link(move.outputs[0], clean.inputs[0])
        geometry = clean.outputs[0]
    link(geometry, node('NodeGroupOutput', 1100).inputs[0])


def follow_graph(tree, leader):
    """Offset each vertex by the leader's published cloth displacement at its bound vertices."""
    for io in ('INPUT', 'OUTPUT'):
        tree.interface.new_socket(name="Geometry", in_out=io, socket_type='NodeSocketGeometry')
    def node(kind, x, y=0):
        n = tree.nodes.new(kind)
        n.location = (x, y)
        return n
    link = tree.links.new
    info = node('GeometryNodeObjectInfo', 0, 300)
    info.inputs['Object'].default_value = leader
    offset = node('GeometryNodeInputNamedAttribute', 0, 100)
    offset.data_type = 'FLOAT_VECTOR'
    offset.inputs['Name'].default_value = OFFSET
    weights = node('GeometryNodeInputNamedAttribute', 0, -500)
    weights.data_type = 'FLOAT_VECTOR'
    weights.inputs['Name'].default_value = FOLLOW_WEIGHTS
    split = node('ShaderNodeSeparateXYZ', 200, -500)
    link(weights.outputs['Attribute'], split.inputs[0])
    total = None
    for i, key in enumerate(FOLLOW_IDS):
        index = node('GeometryNodeInputNamedAttribute', 0, -100 - 120 * i)
        index.data_type = 'INT'
        index.inputs['Name'].default_value = key
        sample = node('GeometryNodeSampleIndex', 400, -150 * i)
        sample.data_type = 'FLOAT_VECTOR'
        sample.domain = 'POINT'
        link(info.outputs['Geometry'], sample.inputs['Geometry'])
        link(offset.outputs['Attribute'], sample.inputs['Value'])
        link(index.outputs['Attribute'], sample.inputs['Index'])
        scale = node('ShaderNodeVectorMath', 600, -150 * i)
        scale.operation = 'SCALE'
        link(sample.outputs[0], scale.inputs[0])
        link(split.outputs[i], scale.inputs['Scale'])
        if total is None:
            total = scale.outputs[0]
        else:
            add = node('ShaderNodeVectorMath', 800, -150 * i)
            add.operation = 'ADD'
            link(total, add.inputs[0])
            link(scale.outputs[0], add.inputs[1])
            total = add.outputs[0]
    move = node('GeometryNodeSetPosition', 1000)
    link(node('NodeGroupInput', 0, 500).outputs[0], move.inputs['Geometry'])
    link(total, move.inputs['Offset'])
    link(move.outputs[0], node('NodeGroupOutput', 1200).inputs[0])


def follow_binding(obj, leader):
    """Three nearest leader vertices per vertex in the rest pose, inverse-distance weighted."""
    from mathutils import kdtree
    if leader.matrix_world.to_3x3() != obj.matrix_world.to_3x3():
        raise ValueError("The cloth to ride on must have the same rotation and scale")
    tree = kdtree.KDTree(len(leader.data.vertices))
    for v in leader.data.vertices:
        tree.insert(leader.matrix_world @ v.co, v.index)
    tree.balance()
    ids = np.zeros((len(obj.data.vertices), 3), dtype=np.int32)
    weights = np.zeros((len(obj.data.vertices), 3), dtype=np.float32)
    for v in obj.data.vertices:
        found = tree.find_n(obj.matrix_world @ v.co, 3)
        inv = np.array([1. / max(d, 1e-5) for _, _, d in found])
        ids[v.index, :len(found)] = [i for _, i, _ in found]
        weights[v.index, :len(found)] = inv / inv.sum()
    return ids, weights


def remove_transfers(owner, modifiers):
    for mod in modifiers:
        tree = mod.node_group
        owner.modifiers.remove(mod)
        if tree and not tree.users:
            bpy.data.node_groups.remove(tree)


def painted_weights(obj, name, message):
    group = obj.vertex_groups.get(name)
    prefix = obj.get("_skin_source") or obj.get("_skin_deform_source")
    if group and group.skin_channel and prefix:
        attr = obj.data.attributes.get(f"{prefix}_r{group.skin_channel}")
        if attr and attr.domain == 'POINT' and attr.data_type == 'FLOAT':
            values = np.empty(len(obj.data.vertices), dtype=np.float32)
            attr.data.foreach_get('value', values)
            return values
    return group_weights(obj, name, message)


def copy_solver_settings(source, target):
    for prop in source.bl_rna.properties:
        if not prop.is_readonly and prop.type in {'BOOLEAN', 'INT', 'FLOAT', 'ENUM'}:
            setattr(target, prop.identifier, getattr(source, prop.identifier))


def set_attr(mesh, name, dtype, values):
    attr = mesh.attributes.new(name, dtype, 'POINT')
    vector = dtype == 'FLOAT_VECTOR'
    attr.data.foreach_set('vector' if vector else 'value',
                          np.asarray(values, dtype=np.int32 if dtype == 'INT' else np.float32).ravel())


def discard(objects, meshes, groups, collections=()):
    for obj in objects:
        bpy.data.objects.remove(obj, do_unlink=True)
    for mesh in meshes:
        if not mesh.users:
            bpy.data.meshes.remove(mesh)
    for group in groups:
        if not group.users:
            bpy.data.node_groups.remove(group)
    for collection in collections:
        if collection and not collection.users:
            bpy.data.collections.remove(collection)


def remove_setup(obj, mods):
    groups = [m.node_group for m in mods]
    bind = next((g for g in groups if g.get(TAG) == 'bind'), None)
    for m in mods:
        obj.modifiers.remove(m)
    if bind and not bind.users:
        helpers = [bind.get(key) for key in ('proxy', 'driver', 'mapping') if bind.get(key)]
        meshes = [o.data for o in helpers if o.get(TAG) in {'proxy', 'mapping'}]
        proxy = bind.get('proxy')
        if proxy:
            groups.extend(m.node_group for m in proxy.modifiers
                          if m.type == 'NODES' and m.node_group and m.node_group.get(TAG) == 'skin')
        discard(helpers, meshes, groups, [bind.get('colliders')])
    else:
        discard([], [], groups)


def internal_solver(obj):
    uid = obj.proxy_cloth.get("modifier_uid")
    return next((m for m in obj.modifiers if m.type == 'CLOTH' and m.persistent_uid == uid), None)


def release_meshes(meshes):
    for mesh in meshes:
        if mesh and not mesh.users:
            bpy.data.meshes.remove(mesh)


def build(context, obj):
    cfg = obj.proxy_cloth
    weights = painted_weights(obj, cfg.region, "Choose a simulation vertex group")
    pins = painted_weights(obj, cfg.pins, "Pin vertex group is missing") if cfg.pins else None
    if not np.any((weights > 0.) & (pins < 1. if pins is not None else True)):
        raise ValueError("The region has no movable vertices")
    previous = proxy_solver(obj)
    if previous and (previous.point_cache.is_baked or previous.point_cache.is_baking):
        raise ValueError("Free the cloth bake before rebuilding")
    coords = np.empty((len(obj.data.vertices), 3), dtype=np.float32)
    obj.data.vertices.foreach_get('co', coords.ravel())
    world = coords @ np.asarray(obj.matrix_world.to_3x3()).T + np.asarray(obj.matrix_world.translation)
    region, partners, anchor, ids, bary, thickness, sheets = cloth_binding(
        obj, weights, pins, world, cfg.detail, cfg.merge_layers, cfg.layer_distance)
    old = owned_mods(obj)
    transfers = transfer_mods(obj)
    old_solver = internal_solver(obj)
    old_meshes = (cfg.cage, cfg.binding)
    old_uid = cfg.get("modifier_uid")
    created = []
    new_transfers = []
    old_late = list(cfg.get("late_deforms", ()))
    cloth = None
    try:
        cage = bpy.data.meshes.new(obj.name + " · Cloth Cage")
        created.append(cage)
        cage.from_pydata(((coords[region.ids] + coords[partners]) * .5).tolist(), [], region.faces.tolist())
        cage.update()
        set_attr(cage, SOURCE, 'INT', region.ids)
        if np.any(partners != region.ids):
            set_attr(cage, PARTNER, 'INT', partners)
        set_attr(cage, '.proxy_cloth_pin', 'FLOAT', anchor)
        table = bpy.data.meshes.new(obj.name + " · Cloth Binding")
        created.append(table)
        table.vertices.add(len(coords))
        for i, key in enumerate(IDS):
            set_attr(table, key, 'INT', ids[:, i])
        set_attr(table, BARY, 'FLOAT_VECTOR', bary)
        if sheets:
            set_attr(table, THICKNESS, 'FLOAT', thickness)
        table.update()
        cloth = old_solver or obj.modifiers.new_cloth_proxy()
        if not cloth:
            raise ValueError("This mesh already has a Cloth modifier")
        stack = [m for m in obj.modifiers if m != cloth and m not in old and m not in transfers]
        slot = next((i for i, m in enumerate(stack) if m.type not in DEFORM_TYPES and m.type != 'COLLISION'), len(stack))
        late = [m for m in stack[slot:] if m.type in DEFORM_TYPES]
        def place_before(mod, following):
            idx = obj.modifiers.find(mod.name)
            end = obj.modifiers.find(following.name) if following else len(obj.modifiers)
            obj.modifiers.move(idx, end - (idx < end))
        place_before(cloth, stack[slot] if slot < len(stack) else None)
        if late:
            cfg["late_deforms"] = [m.persistent_uid for m in late]
            key = ".xcloth_" + uuid.uuid4().hex[:12]
            for role, label in (('capture', "Cloth Input"), ('transfer', "Cloth Displacement"), ('finish', "Apply Cloth Displacement")):
                mod = obj.modifiers.new(label, 'NODES')
                new_transfers.append(mod)
                tree = bpy.data.node_groups.new(label, 'GeometryNodeTree')
                tree[TAG] = role
                mod.node_group = tree
                transfer_graph(tree, role, key + "_rest", key)
                if role == 'capture':
                    place_before(mod, cloth)
                elif role == 'transfer':
                    place_before(mod, stack[slot])
                else:
                    after = stack.index(late[-1]) + 1
                    place_before(mod, stack[after] if after < len(stack) else None)
        elif "late_deforms" in cfg:
            del cfg["late_deforms"]
        if cfg.follow:
            if not (cfg.follow.proxy_cloth.enabled and transfer_mods(cfg.follow)):
                raise ValueError("Build the proxy cloth to ride on first. It needs a deform modifier, "
                                 "such as its Armature, after the simulation")
            follow_ids, follow_weights = follow_binding(obj, cfg.follow)
            for i, key in enumerate(FOLLOW_IDS):
                if key in obj.data.attributes:
                    obj.data.attributes.remove(obj.data.attributes[key])
                set_attr(obj.data, key, 'INT', follow_ids[:, i])
            if FOLLOW_WEIGHTS in obj.data.attributes:
                obj.data.attributes.remove(obj.data.attributes[FOLLOW_WEIGHTS])
            set_attr(obj.data, FOLLOW_WEIGHTS, 'FLOAT_VECTOR', follow_weights)
            mod = obj.modifiers.new("Ride On Cloth", 'NODES')
            new_transfers.append(mod)
            tree = bpy.data.node_groups.new("Ride On Cloth", 'GeometryNodeTree')
            tree[TAG] = 'follow'
            mod.node_group = tree
            follow_graph(tree, cfg.follow)
            first = next((m for m in new_transfers if m.node_group[TAG] == 'capture'), cloth)
            place_before(mod, first)
        else:
            for key in (*FOLLOW_IDS, FOLLOW_WEIGHTS):
                if key in obj.data.attributes:
                    obj.data.attributes.remove(obj.data.attributes[key])
        if not old_solver:
            cloth.settings.solver_method = 'XPBD'
            cloth.point_cache.frame_start = context.scene.frame_start
            cloth.point_cache.frame_end = context.scene.frame_end
        if previous and previous != cloth:
            copy_solver_settings(previous.settings, cloth.settings)
            copy_solver_settings(previous.collision_settings, cloth.collision_settings)
            copy_solver_settings(previous.settings.effector_weights, cloth.settings.effector_weights)
            cloth.point_cache.frame_start = previous.point_cache.frame_start
            cloth.point_cache.frame_end = previous.point_cache.frame_end
        cfg["modifier_uid"] = cloth.persistent_uid
        cfg.cage, cfg.binding = cage, table
        if not cfg.capsule_armature and not obj.proxy_cloth_capsules and obj.find_armature():
            cfg.capsule_armature = obj.find_armature()
        cfg["region_vertices"] = int((weights > 0.).sum())
        cfg["paired_sheets"] = sheets
        if previous and not old_solver:
            cfg.auto_collision_distance = previous.id_data.proxy_cloth.auto_collision_distance
        elif not cfg.is_property_set('auto_collision_distance'):
            cfg.auto_collision_distance = True
        update_collision_distance(cfg, context)
        obj.update_tag()
        context.view_layer.update()
    except Exception:
        remove_transfers(obj, new_transfers)
        if old_late:
            cfg["late_deforms"] = old_late
        elif "late_deforms" in cfg:
            del cfg["late_deforms"]
        if cloth and cloth != old_solver:
            obj.modifiers.remove(cloth)
        cfg.cage, cfg.binding = old_meshes
        if old_uid is not None:
            cfg["modifier_uid"] = old_uid
        elif "modifier_uid" in cfg:
            del cfg["modifier_uid"]
        release_meshes(created)
        raise
    if old:
        remove_setup(obj, old)
    remove_transfers(obj, transfers)
    release_meshes(old_meshes)


class XCLOTH_OT_add(bpy.types.Operator):
    bl_idname = "object.add_proxy_cloth"
    bl_label = "Add Proxy Mesh Cloth"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.object
        return (obj and obj.type == 'MESH' and obj.mode == 'OBJECT' and obj.is_editable
                and TAG not in obj and not has_proxy_cloth(obj))

    def execute(self, context):
        context.object.proxy_cloth.enabled = True
        return {'FINISHED'}


class XCLOTH_OT_build(bpy.types.Operator):
    bl_idname = "object.build_proxy_cloth"
    bl_label = "Build Cloth Proxy"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.object
        return (obj and obj.type == 'MESH' and obj.mode == 'OBJECT' and obj.is_editable
                and TAG not in obj and obj.proxy_cloth.enabled)

    def execute(self, context):
        try:
            if _preview and _preview.owner == context.object:
                stop_preview()
            build(context, context.object)
        except (ValueError, RuntimeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


def bone_region_weights(obj, prefix):
    """Final skin weights of the bones whose names start with `prefix`, as a share of all bone weights."""
    rig = obj.find_armature()
    bones = set(rig.data.bones.keys()) if rig else None
    picked = np.zeros(len(obj.data.vertices), dtype=np.float32)
    total = np.zeros_like(picked)
    found = False
    for group in obj.vertex_groups:
        if bones is not None and group.name not in bones:
            continue
        values = painted_weights(obj, group.name, "")
        total += values
        if group.name.startswith(prefix):
            picked += values
            found = True
    if not found:
        raise ValueError("No bone with skin weights on this mesh starts with that prefix")
    return np.where(total > 1e-6, picked / np.maximum(total, 1e-6), 0.)


class XCLOTH_OT_region_from_bones(bpy.types.Operator):
    bl_idname = "object.proxy_cloth_region_from_bones"
    bl_label = "Region from Bone Weights"
    bl_description = ("Make the simulation group from the final skin weights of bones that share a name prefix, "
                      "such as the dynamic bones this cloth replaces. Their full weight simulates freely, "
                      "partial weight blends into the skinning")
    bl_options = {'REGISTER', 'UNDO'}

    prefix: StringProperty(name="Bone Name Prefix")
    extend: BoolProperty(name="Add to Current Region",
                         description="Keep the current simulation group's weights and add these bones' region, "
                                     "so separate panels of one mesh simulate together")

    @classmethod
    def poll(cls, context):
        return XCLOTH_OT_build.poll(context)

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        obj = context.object
        if not self.prefix:
            self.report({'ERROR'}, "Enter a bone name prefix")
            return {'CANCELLED'}
        try:
            weights = bone_region_weights(obj, self.prefix)
        except ValueError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        name = self.prefix.rstrip("_.- ") + " Cloth"
        current = obj.proxy_cloth.region
        if self.extend and current and current in obj.vertex_groups:
            weights = np.maximum(weights, painted_weights(obj, current, ""))
            name = "Proxy Cloth Region" if current != "Proxy Cloth Region" else current
        group = obj.vertex_groups.get(name)
        if group:
            group.remove(range(len(obj.data.vertices)))
        else:
            group = obj.vertex_groups.new(name=name)
        for i in np.flatnonzero(weights > .01):
            group.add([int(i)], float(min(weights[i], 1.)), 'REPLACE')
        obj.proxy_cloth.region = group.name
        self.report({'INFO'}, f"{group.name}: {int((weights > .01).sum())} vertices, {int((weights > .99).sum())} free")
        return {'FINISHED'}


class XCLOTH_OT_remove(bpy.types.Operator):
    bl_idname = "object.remove_proxy_cloth"
    bl_label = "Remove Proxy Cloth"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.object
        return (obj and obj.type == 'MESH' and obj.mode == 'OBJECT' and obj.is_editable
                and TAG not in obj and has_proxy_cloth(obj))

    def execute(self, context):
        if _preview and _preview.owner == context.object:
            stop_preview()
        context.object.proxy_cloth.enabled = True
        obj = context.object
        solver = internal_solver(obj)
        if solver:
            remove_transfers(obj, transfer_mods(obj))
            meshes = (obj.proxy_cloth.cage, obj.proxy_cloth.binding)
            obj.modifiers.remove(solver)
            obj.proxy_cloth.cage = obj.proxy_cloth.binding = None
            del obj.proxy_cloth["modifier_uid"]
            release_meshes(meshes)
        remove_setup(obj, owned_mods(obj))
        obj.proxy_cloth.enabled = False
        del obj.proxy_cloth["added"]
        return {'FINISHED'}


def proxy_solver(obj):
    solver = internal_solver(obj)
    if solver:
        return solver
    bind = next((m.node_group for m in owned_mods(obj) if m.node_group.get(TAG) == 'bind'), None)
    proxy = bind.get('proxy') if bind else None
    return next((m for m in proxy.modifiers if m.type == 'CLOTH'), None) if proxy else None


class XCLOTH_OT_add_capsule(bpy.types.Operator):
    bl_idname = "object.proxy_cloth_add_capsule"
    bl_label = "Add Capsule Collider"
    bl_description = "Initialize a cloth capsule from the active joint"
    bl_options = {'UNDO'}

    bone: StringProperty(name="Attachment Bone", options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return can_edit_capsules(context)

    def execute(self, context):
        import xbone_dynamics as dynamics
        obj = context.object
        cfg = obj.proxy_cloth
        rig = cfg.capsule_armature or obj.find_armature()
        name = self.bone or cfg.capsule_joint
        if name and (not rig or name not in (rig.data.edit_bones if rig.mode == 'EDIT' else rig.data.bones)):
            self.report({'ERROR'}, "Attachment bone is missing")
            return {'CANCELLED'}
        if rig and not cfg.capsule_armature:
            cfg.capsule_armature = rig
        items = obj.proxy_cloth_capsules
        col = items.add()
        col.collider_id = uuid.uuid4().hex
        dynamics.initialize_capsule(rig, col, name)
        if not rig:
            col.offset = obj.matrix_world.inverted_safe() @ context.scene.cursor.location
        cfg.capsule_index = len(items) - 1
        cfg.show_capsules = True
        obj.update_tag()
        return {'FINISHED'}


def can_edit_capsules(context):
    import _xbone_collision_view as view
    obj = context.object
    if not XCLOTH_OT_build.poll(context) or view.editing():
        return False
    cloth = proxy_solver(obj)
    return not cloth or (cloth.collision_settings.use_collision and not cloth.point_cache.is_baked)


class XCLOTH_OT_capsule_list_edit(bpy.types.Operator):
    bl_idname = "object.proxy_cloth_capsule_list_edit"
    bl_label = "Edit Cloth Capsule List"
    bl_options = {'UNDO'}

    action: EnumProperty(items=[('COPY', "Duplicate Collider", ""), ('REMOVE', "Remove Collider", "")])

    @classmethod
    def description(cls, context, properties):
        label = "Duplicate Collider" if properties.action == 'COPY' else "Remove Collider"
        return bpy.app.translations.pgettext_tip(label)

    @classmethod
    def poll(cls, context):
        return can_edit_capsules(context) and collision.cloth_selection(context.object) is not None

    def execute(self, context):
        import xbone_dynamics as dynamics
        obj = context.object
        items = obj.proxy_cloth_capsules
        index = obj.proxy_cloth.capsule_index
        if self.action == 'COPY':
            dynamics.duplicate_collider(items, index)
            items.move(len(items) - 1, index + 1)
            obj.proxy_cloth.capsule_index = index + 1
        else:
            items.remove(index)
            obj.proxy_cloth.capsule_index = max(0, min(index, len(items) - 1))
        obj.update_tag()
        return {'FINISHED'}


class XCLOTH_UL_capsules(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        import xbone_dynamics as dynamics
        layout.label(text=dynamics.collider_label(item, index), icon='MESH_CAPSULE', translate=False)


class XCLOTH_OT_fit_capsule(bpy.types.Operator):
    bl_idname = "object.proxy_cloth_fit_capsule"
    bl_label = "Fit to Attachment Bone"
    bl_options = {'UNDO'}

    auto_height: BoolProperty(options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        obj = context.object
        col = collision.cloth_selection(obj)
        return bool(col and obj.is_editable and collision.attachment(obj, col))

    def execute(self, context):
        obj = context.object
        col = collision.cloth_selection(obj)
        if self.auto_height:
            collision.set_height(col, None)
        else:
            col.end = ""
            col.property_unset('offset')
            col.property_unset('axis_rotation')
            if "cylinder_height" in col:
                del col["cylinder_height"]
        if collision.CLOTH_CAPSULE in obj:
            sync_shape(obj)
        obj.update_tag()
        return {'FINISHED'}


class PHYSICS_PT_xcloth_capsule(bpy.types.Panel):
    bl_label = "Cloth Capsule Collider"
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = 'physics'

    @classmethod
    def poll(cls, context):
        obj = context.object
        return obj and collision.CLOTH_CAPSULE in obj

    def draw(self, context):
        draw_capsule_fields(self.layout, context, context.object, context.object.proxy_cloth_capsule)


def draw_capsule_fields(layout, context, obj, col):
    import xbone_dynamics as dynamics
    editor = dynamics.collision_view.editing()
    if editor and editor.rig == obj and editor.window == context.window:
        dynamics.draw_collider_adjustment(layout, context, editor)
        return
    if collision.CLOTH_CAPSULE in obj:
        layout.prop(obj.proxy_cloth, 'capsule_armature')
    rig = obj.proxy_cloth.capsule_armature
    if rig:
        layout.label(text="Attachment")
        layout.prop_search(col, 'bone', rig.data, 'bones')
        layout.prop_search(col, 'end', rig.data, 'bones')
        if col.bone:
            layout.operator("object.proxy_cloth_fit_capsule", icon='BONE_DATA')
    layout.label(text="Shape")
    layout.prop(col, 'fill_color')
    row = layout.row(align=True)
    row.prop(col, 'height')
    row.operator("object.proxy_cloth_fit_capsule", text="", icon='FILE_REFRESH').auto_height = True
    layout.prop(col, 'separate_radii')
    layout.prop(col, 'radius', text="Start Radius" if col.separate_radii else "Radius")
    if col.separate_radii:
        layout.prop(col, 'end_radius')
    layout.operator("xbone.dynamics_adjust_capsule", text="Adjust Capsule", icon='GIZMO')


class ClothPreview:
    def __init__(self, context, owner):
        self.owner = owner
        self.scene = context.scene
        self.layer = context.view_layer
        self.last = None
        self.seeking = False

    def request(self, steps):
        cloth = proxy_solver(self.owner)
        if not cloth or not cloth.preview_steps(self.layer.depsgraph, steps=steps):
            raise RuntimeError("Cloth preview is unavailable")
        self.layer.update()

    def seek(self):
        if self.seeking:
            return
        scene = self.scene
        cache = proxy_solver(self.owner).point_cache
        target, subframe = scene.frame_current, scene.frame_subframe
        first = min(cache.frame_start, target)
        end = min(target, cache.frame_end)
        self.seeking = True
        try:
            if self.last is None or end < self.last:
                cloth = proxy_solver(self.owner)
                graph = self.layer.depsgraph
                cloth.preview_steps(graph, steps=-1)
                if not cloth.preview_steps(graph, steps=0):
                    raise RuntimeError("Cloth preview is unavailable")
                if target != first or subframe:
                    scene.frame_set(first)
                self.request(0)
                self.last = first
            for f in range(self.last + 1, end + 1):
                if scene.frame_current != f or scene.frame_subframe:
                    scene.frame_set(f)
                self.request(1)
                self.last = f
        finally:
            try:
                if scene.frame_current != target or scene.frame_subframe != subframe:
                    scene.frame_set(target, subframe=subframe)
            finally:
                self.seeking = False


def stop_preview(*, evaluate=True):
    global _preview
    session, _preview = _preview, None
    if session:
        try:
            cloth = proxy_solver(session.owner)
            if cloth and cloth.preview_steps(session.layer.depsgraph, steps=-1) and evaluate:
                session.layer.update()
        except (ReferenceError, RuntimeError):
            pass  # The view layer or its owner may already have been removed.
        redraw_preview_controls()


@bpy.app.handlers.persistent
def preview_frame(scene, graph=None):
    session = _preview
    if session and scene == session.scene and not session.seeking:
        if graph and (graph.mode != 'VIEWPORT' or graph.view_layer != session.layer):
            return
        # This handler is registered before XBone's. Pose its dynamic bones for this frame
        # first, or the cloth steps against the previous frame's chest. XBone skips the
        # second call for the same frame.
        dynamics = sys.modules.get("xbone_dynamics")
        if dynamics:
            dynamics.timeline_frame(scene, graph)
        try:
            session.seek()
        except (RuntimeError, ReferenceError):
            stop_preview(evaluate=False)


@bpy.app.handlers.persistent
def end_preview(*_):
    stop_preview(evaluate=False)


class XCLOTH_OT_preview(bpy.types.Operator):
    bl_idname = "object.proxy_cloth_preview"
    bl_label = "Preview Proxy Cloth"

    @classmethod
    def poll(cls, context):
        obj = context.object
        if not obj or not obj.proxy_cloth.enabled or (_preview and _preview.owner != obj):
            return False
        cloth = proxy_solver(obj)
        return bool(cloth and not cloth.point_cache.is_baking and
                    (obj.proxy_cloth.simulation_mode == 'LIVE' or not cloth.point_cache.is_baked))

    def execute(self, context):
        global _preview
        if context.object.proxy_cloth.simulation_mode == 'LIVE':
            return bpy.ops.object.proxy_cloth_preview_window()
        if _preview:
            stop_preview()
            return {'FINISHED'}
        session = _preview = ClothPreview(context, context.object)
        try:
            session.layer.update()
            session.seek()
            redraw_preview_controls()
            return {'FINISHED'}
        except (RuntimeError, ReferenceError) as exc:
            stop_preview()
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class XCLOTH_OT_preview_window(bpy.types.Operator):
    bl_idname = "object.proxy_cloth_preview_window"
    bl_label = "Mesh Preview Window"
    bl_description = "Play the evaluated meshes in another viewport of the current editor"

    @classmethod
    def poll(cls, context):
        obj = context.object
        if obj and mesh_player.open_for(context, obj):
            return True
        cloth = proxy_solver(obj) if obj and obj.type == 'MESH' and obj.proxy_cloth.enabled else None
        return bool(cloth and not cloth.point_cache.is_baking)

    def execute(self, context):
        try:
            mesh_player.toggle(context, context.object)
        except (OSError, RuntimeError, ValueError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


def draw_proxy_wires():
    import gpu
    from gpu_extras.batch import batch_for_shader
    context = bpy.context
    if not context.space_data.overlay.show_overlays:
        return
    for owner in context.visible_objects:
        if owner.type != 'MESH' or not owner.proxy_cloth.show_proxy or not owner.proxy_cloth.enabled:
            continue
        cfg = owner.proxy_cloth
        if not cfg.cage or not owner.visible_get(viewport=context.space_data):
            continue
        ev = owner.evaluated_get(context.evaluated_depsgraph_get())
        cloth = internal_solver(ev)
        coords = np.asarray(cloth.simulation_positions, dtype=np.float32).reshape((-1, 3)) if cloth else ()
        if len(coords) != len(cfg.cage.vertices):
            continue
        edges = np.empty(len(cfg.cage.edges) * 2, dtype=np.int32)
        cfg.cage.edges.foreach_get('vertices', edges)
        shader = gpu.shader.from_builtin('UNIFORM_COLOR')
        batch = batch_for_shader(shader, 'LINES', {'pos': coords}, indices=edges.reshape((-1, 2)))
        depth = gpu.state.depth_test_get()
        try:
            gpu.state.depth_test_set('NONE')
            shader.bind()
            shader.uniform_float('color', (*cfg.wire_color, 1.))
            batch.draw(shader)
        finally:
            gpu.state.depth_test_set(depth)


class XCLOTH_OT_play(bpy.types.Operator):
    bl_idname = "screen.play_proxy_cloth"
    bl_label = "Play Cloth from Start"

    @classmethod
    def poll(cls, context):
        return context.screen and XCLOTH_OT_build.poll(context) and bool(proxy_solver(context.object))

    def execute(self, context):
        if context.screen.is_animation_playing:
            return bpy.ops.screen.animation_play()
        cloth = proxy_solver(context.object)
        if not cloth:
            return {'CANCELLED'}
        context.scene.frame_set(cloth.point_cache.frame_start)
        return bpy.ops.screen.animation_play()


class XCLOTH_OT_bake(bpy.types.Operator):
    bl_idname = "object.proxy_cloth_bake"
    bl_label = "Bake Proxy Cloth"

    @classmethod
    def poll(cls, context):
        obj = context.object
        cloth = proxy_solver(obj) if obj and obj.proxy_cloth.enabled else None
        return bool(cloth and not cloth.point_cache.is_baked and not cloth.point_cache.is_baking)

    def bake(self, context, mode):
        cache = proxy_solver(context.object).point_cache
        if cache.frame_end < cache.frame_start:
            self.report({'ERROR'}, "End frame must be at or after start frame")
            return {'CANCELLED'}
        stop_preview()
        with context.temp_override(point_cache=cache):
            result = bpy.ops.ptcache.bake(mode, bake=True)
        return {'FINISHED'} if 'RUNNING_MODAL' in result else result

    def invoke(self, context, event):
        return self.bake(context, 'INVOKE_DEFAULT')

    def execute(self, context):
        return self.bake(context, 'EXEC_DEFAULT')


class PHYSICS_PT_xcloth(bpy.types.Panel):
    bl_label = "Proxy Mesh Cloth"
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "physics"
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        obj = context.object
        return obj and obj.type == 'MESH' and TAG not in obj and obj.proxy_cloth.enabled

    def draw(self, context):
        obj = context.object
        cfg = obj.proxy_cloth
        layout = self.layout
        if not cfg.enabled:
            return
        bind = next((m.node_group for m in owned_mods(obj) if m.node_group.get(TAG) == 'bind'), None)
        cloth = proxy_solver(obj)

        header, setup = layout.panel("xcloth_setup", default_closed=False)
        header.label(text="Proxy Setup")
        if setup:
            setup = indented(setup)
            row = setup.row(align=True)
            row.prop_search(cfg, 'region', obj, 'vertex_groups')
            row.operator("object.proxy_cloth_region_from_bones", text="", icon='BONE_DATA')
            setup.prop_search(cfg, 'pins', obj, 'vertex_groups')
            setup.prop(cfg, 'follow')
            setup.prop(cfg, 'detail')
            setup.prop(cfg, 'merge_layers')
            if cfg.merge_layers:
                indented(setup).prop(cfg, 'layer_distance')
            row = setup.row(align=True)
            row.operator("object.build_proxy_cloth", text="Rebuild Cloth Proxy" if cloth else "Build Cloth Proxy")
            if cloth:
                label = iface_("{region} region vertices · {proxy} proxy vertices")
                setup.label(text=label.format(region=(bind or cfg)['region_vertices'],
                                              proxy=len((bind['proxy'].data if bind else cfg.cage).vertices)), translate=False)
                if 'paired_sheets' in (bind or cfg):
                    setup.label(text=iface_("Merged layer pairs: {count}").format(count=(bind or cfg)['paired_sheets']),
                                translate=False)
                if len(obj.data.vertices) != (bind['source_vertices'] if bind else len(cfg.binding.vertices)):
                    setup.label(text="Topology changed. Rebuild the cloth proxy.", icon='ERROR')

        if cloth:
            header, sim = layout.panel("xcloth_solver", default_closed=True)
            header.label(text="Simulation")
            if sim:
                sim = indented(sim)
                sim.enabled = not cloth.point_cache.is_baked
                for prop in ('solver_method', 'quality', 'mass', 'tension_stiffness', 'bending_stiffness'):
                    sim.prop(cloth.settings, prop)
            header, contacts = layout.panel("xcloth_contacts", default_closed=True)
            header.label(text="Collision")
            if contacts:
                contacts = indented(contacts)
                contacts.enabled = not cloth.point_cache.is_baked
                params = cloth.collision_settings
                contacts.prop(params, 'use_collision')
                if params.use_collision:
                    settings = bind['proxy'].proxy_cloth if bind else cfg
                    margin = indented(contacts)
                    margin.prop(settings, 'auto_collision_distance')
                    row = margin.row()
                    row.enabled = not settings.auto_collision_distance
                    row.prop(params, 'distance_min', text="Collision Distance")
                contacts.prop(params, 'use_self_collision')

        header, body = layout.panel("xcloth_capsules", default_closed=False)
        header.label(text="Cloth Capsule Colliders", icon='MESH_CAPSULE')
        if body:
            body = indented(body)
            import _xbone_collision_view as view
            editor = view.editing()
            locked = editor and editor.rig == obj
            body.enabled = not cloth or (cloth.collision_settings.use_collision and not cloth.point_cache.is_baked)
            controls = body.column()
            controls.enabled = not locked
            controls.prop(cfg, 'capsule_armature')
            if cfg.capsule_armature:
                indented(controls).prop_search(cfg, 'capsule_joint', cfg.capsule_armature.data, 'bones')
            row = controls.row()
            row.template_list("XCLOTH_UL_capsules", "", obj, "proxy_cloth_capsules", cfg, "capsule_index", rows=3)
            buttons = row.column(align=True)
            buttons.operator("object.proxy_cloth_add_capsule", text="", icon='ADD')
            buttons.operator("object.proxy_cloth_capsule_list_edit", text="", icon='DUPLICATE').action = 'COPY'
            buttons.operator("object.proxy_cloth_capsule_list_edit", text="", icon='REMOVE').action = 'REMOVE'
            col = collision.cloth_selection(obj)
            if col:
                draw_capsule_fields(body, context, obj, col)

        header, display = layout.panel("xcloth_display", default_closed=True)
        header.label(text="Debug Display")
        if display:
            display = indented(display)
            display.prop(cfg, 'show_capsules')
            display.prop(cfg, 'show_proxy')
            if cfg.show_proxy:
                indented(display).prop(cfg, 'wire_color')
        if cloth:
            cache = cloth.point_cache
            header, playback = layout.panel("xcloth_playback", default_closed=False)
            header.label(text="Playback")
            if playback:
                playback = indented(playback)
                playback.prop(cfg, "simulation_mode")
                active = bool(_preview and _preview.owner == obj)
                if cfg.simulation_mode == 'TIMELINE' and not cache.is_baked:
                    playback.operator("object.proxy_cloth_preview", text="Stop Preview" if active else "Start Timeline Preview",
                                      icon='PAUSE' if active else 'PLAY')
                if cfg.simulation_mode == 'TIMELINE' or cache.is_baked:
                    playback.operator("screen.play_proxy_cloth", text="Pause" if context.screen.is_animation_playing else "Play Cloth from Start",
                                      icon='PAUSE' if context.screen.is_animation_playing else 'PLAY')
                mesh_player.draw_controls(playback, context, "object.proxy_cloth_preview_window", "Open Mesh Preview")
            header, bake = layout.panel("xcloth_bake", default_closed=False)
            header.label(text="Bake")
            if bake:
                bake = indented(bake)
                bake.context_pointer_set("point_cache", cache)
                row = bake.row(align=True)
                row.enabled = not cache.is_baking and not cache.is_baked
                row.prop(cache, "frame_start", text="Start")
                row.prop(cache, "frame_end", text="End")
                if cache.is_baked:
                    bake.operator("ptcache.free_bake", text="Delete Bake")
                else:
                    bake.operator("object.proxy_cloth_bake", icon='REC')


classes = (ProxyClothSettings, XCLOTH_OT_add, XCLOTH_OT_build, XCLOTH_OT_region_from_bones, XCLOTH_OT_remove,
           XCLOTH_OT_add_capsule,
           XCLOTH_OT_capsule_list_edit, XCLOTH_UL_capsules, XCLOTH_OT_fit_capsule,
           XCLOTH_OT_play, XCLOTH_OT_preview, XCLOTH_OT_preview_window, XCLOTH_OT_bake,
           PHYSICS_PT_xcloth, PHYSICS_PT_xcloth_capsule)
_register, _unregister = bpy.utils.register_classes_factory(classes)


def register():
    global _wire_handler
    _register()
    bpy.types.Object.proxy_cloth = PointerProperty(type=ProxyClothSettings)
    bpy.app.handlers.load_post.append(upgrade_proxies)
    bpy.app.handlers.frame_change_post.append(preview_frame)
    for callbacks in (bpy.app.handlers.load_pre, bpy.app.handlers.save_pre, bpy.app.handlers.undo_pre,
                      bpy.app.handlers.redo_pre, bpy.app.handlers.render_pre):
        callbacks.append(end_preview)
    if not bpy.app.background:
        _wire_handler = bpy.types.SpaceView3D.draw_handler_add(draw_proxy_wires, (), 'WINDOW', 'POST_VIEW')


def unregister():
    global _wire_handler
    stop_preview()
    if _wire_handler is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_wire_handler, 'WINDOW')
        _wire_handler = None
    for callbacks in (bpy.app.handlers.load_pre, bpy.app.handlers.save_pre, bpy.app.handlers.undo_pre,
                      bpy.app.handlers.redo_pre, bpy.app.handlers.render_pre):
        callbacks.remove(end_preview)
    bpy.app.handlers.frame_change_post.remove(preview_frame)
    bpy.app.handlers.load_post.remove(upgrade_proxies)
    del bpy.types.Object.proxy_cloth
    _unregister()
