# SPDX-License-Identifier: GPL-2.0-or-later
"""Example-based pose correctives compiled to dependency-tracked Blender drivers."""

import math
import uuid

import bpy
import numpy as np
from bpy.props import (BoolProperty, CollectionProperty, EnumProperty, FloatProperty, FloatVectorProperty,
                       IntProperty, PointerProperty, StringProperty)
from bpy_extras.anim_utils import action_get_channelbag_for_slot
from mathutils import Matrix, Quaternion, Vector


class PD_Value(bpy.types.PropertyGroup):
    basis: FloatVectorProperty(size=16, options={'HIDDEN'})
    pose_matrix: FloatVectorProperty(size=16, options={'HIDDEN'})
    location: FloatVectorProperty(size=3)
    rotation: FloatVectorProperty(size=4, subtype='QUATERNION', default=(1, 0, 0, 0))
    scale: FloatVectorProperty(size=3, default=(1, 1, 1))
    amount: FloatProperty()


class PD_Source(bpy.types.PropertyGroup):
    bone: StringProperty()


class PD_Output(bpy.types.PropertyGroup):
    kind: EnumProperty(items=(('SHAPE', "Shape Key", ""), ('BONE', "Corrective Bone", "")))
    target: StringProperty()
    mesh: PointerProperty(type=bpy.types.Object)
    base: PointerProperty(type=PD_Value)
    bound_keys: PointerProperty(type=bpy.types.Key)


class PD_Sample(bpy.types.PropertyGroup):
    is_base: BoolProperty()
    inputs: CollectionProperty(type=PD_Value)
    outputs: CollectionProperty(type=PD_Value)
    recall_bones: CollectionProperty(type=PD_Value)


class PD_Helper(bpy.types.PropertyGroup):
    obj: PointerProperty(type=bpy.types.Object)


class PD_BaseShape(bpy.types.PropertyGroup):
    keys: PointerProperty(type=bpy.types.Key)
    amount: FloatProperty()
    excluded: BoolProperty()


class PD_Set(bpy.types.PropertyGroup):
    sources: CollectionProperty(type=PD_Source)
    outputs: CollectionProperty(type=PD_Output)
    samples: CollectionProperty(type=PD_Sample)
    base_shapes: CollectionProperty(type=PD_BaseShape)
    helpers: CollectionProperty(type=PD_Helper)
    sample_index: IntProperty(min=0)
    source_index: IntProperty(min=0)
    output_index: IntProperty(min=0)
    pick_source: StringProperty(name="Source Bone")
    pick_bone: StringProperty(name="Corrective Bone")
    pick_mesh: PointerProperty(name="Mesh", type=bpy.types.Object, poll=lambda self, obj: obj.type == 'MESH')
    pick_key: StringProperty(name="Shape Key")
    output_kind: EnumProperty(name="Output Type", items=(('SHAPE', "Shape Key", ""), ('BONE', "Corrective Bone", "")))
    mode: EnumProperty(name="Drive Source", items=(('ROTATION', "Rotation", ""), ('LOCATION', "Translation", "")))
    reference: StringProperty(name="Reference Bone", description="Optional evaluation space; empty uses each source's parent-local space")
    angle_radius: FloatProperty(name="Influence Radius", subtype='ANGLE', default=math.radians(100), min=.001, max=math.pi)
    distance_radius: FloatProperty(name="Influence Radius", subtype='DISTANCE', default=.25, min=.00001)


class PD_Settings(bpy.types.PropertyGroup):
    sets: CollectionProperty(type=PD_Set)
    index: IntProperty(min=0)


def active_rig(context):
    rig = context.scene.pose_driver_rig or context.object
    if rig and rig.type == 'MESH':
        rig = rig.find_armature()
    return rig if rig and rig.type == 'ARMATURE' else None


def active_setup(rig):
    cfg = rig.pose_driver_settings
    return cfg.sets[cfg.index] if cfg.index < len(cfg.sets) else None


def named(collection):
    item = collection.add()
    item.name = uuid.uuid4().hex
    return item


def source_matrix(rig, name, reference):
    bone = rig.pose.bones.get(name)
    if not bone:
        raise ValueError(f"Missing source bone: {name}")
    if reference:
        ref = rig.pose.bones.get(reference)
        if not ref or ref == bone:
            raise ValueError(f"Invalid reference bone: {reference}")
        return ref.matrix.inverted_safe() @ bone.matrix
    return rig.convert_space(pose_bone=bone, matrix=bone.matrix, from_space='POSE', to_space='LOCAL')


def shape_target(out):
    obj = out.mesh
    keys = obj.data.shape_keys if obj and obj.type == 'MESH' else None
    block = keys.key_blocks.get(out.target) if keys else None
    if not block or block == keys.reference_key or not keys.use_relative:
        raise ValueError(f"Choose a relative shape key: {out.target}")
    return block


def read_output(rig, out):
    if out.kind == 'SHAPE':
        return shape_target(out).value
    bone = rig.pose.bones.get(out.target)
    if not bone:
        raise ValueError(f"Missing corrective bone: {out.target}")
    return bone.matrix_basis.copy()


def store_value(item, value):
    if isinstance(value, Matrix):
        item.location, item.rotation, item.scale = value.decompose()
    else:
        item.amount = value


def base_pose(setup):
    if setup.samples and setup.samples[0].is_base:
        return setup.samples[0]


def stored_matrix(values):
    return Matrix([values[i:i+4] for i in range(0, 16, 4)])


def rig_shape_keys(rig):
    seen = set()
    for obj in bpy.context.scene.objects:
        if obj.type != 'MESH' or obj.find_armature() != rig:
            continue
        keys = obj.data.shape_keys
        if not keys or keys in seen or not keys.use_relative or not keys.is_editable:
            continue
        seen.add(keys)
        anim = keys.animation_data
        occupied = set()
        if anim:
            occupied.update(fc.data_path for fc in anim.drivers)
            actions = [(anim.action, anim.action_slot)]
            strips = [strip for track in anim.nla_tracks for strip in track.strips]
            while strips:
                strip = strips.pop()
                if strip.type == 'CLIP':
                    actions.append((strip.action, strip.action_slot))
                elif strip.type == 'META':
                    strips.extend(strip.strips)
            for action, slot in actions:
                if action and slot and (bag := action_get_channelbag_for_slot(action, slot)):
                    occupied.update(fc.data_path for fc in bag.fcurves)
        for key in keys.key_blocks:
            if key != keys.reference_key and key.path_from_id("value") not in occupied:
                yield obj, key


def snapshot_base(rig, setup):
    sample = setup.samples.add()
    sample.is_base = True
    sample.name = "Base Pose"
    evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
    for bone in evaluated.pose.bones:
        item = sample.recall_bones.add()
        item.name = bone.name
        item.basis = [x for row in bone.matrix_basis for x in row]
        item.pose_matrix = [x for row in bone.matrix for x in row]
        store_value(item, source_matrix(evaluated, bone.name, ""))
    for _, key in rig_shape_keys(rig):
        item = setup.base_shapes.add()
        item.keys, item.name, item.amount = key.id_data, key.name, key.value


def sync_base_inputs(setup, sample):
    # Reference space and source bones can be chosen after taking the snapshot.
    ref = sample.recall_bones.get(setup.reference) if setup.reference else None
    if setup.reference and not ref:
        raise ValueError(f"Reference bone missing from Base Pose: {setup.reference}")
    sample.inputs.clear()
    for src in setup.sources:
        bone = sample.recall_bones.get(src.bone)
        if not bone:
            raise ValueError(f"Source bone missing from Base Pose: {src.bone}")
        item = sample.inputs.add()
        item.name, item.basis = src.name, bone.basis[:]
        if ref:
            store_value(item, stored_matrix(ref.pose_matrix).inverted_safe() @ stored_matrix(bone.pose_matrix))
        else:
            item.location, item.rotation, item.scale = bone.location[:], bone.rotation[:], bone.scale[:]


def discover_shape_outputs(rig, setup):
    baselines = {(v.keys, v.name): v for v in setup.base_shapes}
    existing = {(o.mesh.data.shape_keys, o.target) for o in setup.outputs if o.kind == 'SHAPE' and o.mesh}
    for obj, key in rig_shape_keys(rig):
        identity = (key.id_data, key.name)
        saved = baselines.get(identity)
        if identity in existing or (saved and saved.excluded):
            continue
        initial = saved.amount if saved else 0.
        if abs(key.value - initial) > 1e-6:
            append_output(rig, setup, 'SHAPE', obj, key.name, initial)


def capture(rig, setup, sample=None):
    if not setup.sources:
        raise ValueError("Choose a source bone before recording a sample")
    evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
    inputs = [source_matrix(evaluated, src.bone, setup.reference) for src in setup.sources]
    outputs = [read_output(rig, out) for out in setup.outputs]
    has_base = base_pose(setup) is not None
    if has_base:
        first_new = len(setup.outputs)
        discover_shape_outputs(rig, setup)
        outputs.extend(read_output(rig, setup.outputs[i]) for i in range(first_new, len(setup.outputs)))
    if sample is None:
        sample = setup.samples.add()
        sample.name = f"Pose {len(setup.samples) - int(has_base)}"
        setup.sample_index = len(setup.samples) - 1
    sample.inputs.clear()
    sample.outputs.clear()
    for collection, specs, values in ((sample.inputs, setup.sources, inputs), (sample.outputs, setup.outputs, outputs)):
        for spec, value in zip(specs, values):
            item = collection.add()
            item.name = spec.name
            store_value(item, value)
    for src in setup.sources:
        sample.inputs[src.name].basis = [x for row in evaluated.pose.bones[src.bone].matrix_basis for x in row]
    # Keep the rest of the authored pose for Recall without making these bones RBF inputs.
    recorded = {src.bone for src in setup.sources}
    recorded.update(out.target for out in setup.outputs if out.kind == 'BONE')
    sample.recall_bones.clear()
    for bone in rig.pose.bones:
        if bone.name not in recorded:
            item = sample.recall_bones.add()
            item.name = bone.name
            item.basis = [x for row in bone.matrix_basis for x in row]
    return sample


def interpolation(setup):
    # Each target has unit influence at its recorded pose and zero influence at
    # the other samples. The compact kernel also returns to base outside its radius.
    samples = setup.samples
    n = len(samples)
    d2 = np.zeros((n, n))
    for src in setup.sources:
        if setup.mode == 'ROTATION':
            q = np.array([s.inputs[src.name].rotation[:] for s in samples])
            q /= np.linalg.norm(q, axis=1)[:, None]
            distances = 2 * np.arccos(np.clip(np.abs(q @ q.T), 0, 1)) / setup.angle_radius
        else:
            p = np.array([s.inputs[src.name].location[:] for s in samples])
            distances = np.linalg.norm(p[:, None] - p[None, :], axis=2) / setup.distance_radius
        d2 += distances ** 2
    r = np.sqrt(d2 / len(setup.sources))
    kernel = np.maximum(0, 1 - r) ** 4 * (1 + 4 * r)
    if not np.isfinite(kernel).all() or np.linalg.cond(kernel) > 1e8:
        raise ValueError("Samples overlap too closely; recapture a distinct pose or reduce the radius")
    return np.linalg.solve(kernel, np.eye(n))


def helper(setup, name):
    obj = bpy.data.objects.new(".Pose Driver " + name, None)
    setup.helpers.add().obj = obj
    return obj


def prop(key):
    return '["' + key + '"]'


def expression(owner, path, expr, targets, index=None):
    fc = owner.driver_add(path) if index is None else owner.driver_add(path, index)
    driver = fc.driver
    driver.type = 'SCRIPTED'
    for name, obj, channel in targets:
        var = driver.variables.new()
        var.name = name
        if isinstance(channel, str):
            var.type = 'SINGLE_PROP'
            target = var.targets[0]
            target.id, target.data_path = obj, prop(channel)
        else:
            var.type = 'TRANSFORMS'
            target = var.targets[0]
            target.id, target.bone_target, target.transform_space, target.transform_type = obj, *channel
            target.rotation_mode = 'QUATERNION'
    driver.expression = expr
    if driver.expression != expr or not driver.is_simple_expression:
        raise ValueError("Pose driver expression exceeds the native evaluator limits")


def scalar(graph, key, expr, targets):
    graph[key] = 0.
    expression(graph, prop(key), expr, targets)
    return key


def weighted_sum(graph, key, terms, base=0.):
    # Driver expressions have a fixed maximum length. Reduce long sums in blocks.
    terms = [(k, v) for k, v in terms if abs(v) > 1e-12]
    def block(name, items, offset):
        expr = f"{offset:.14g}" + ''.join(f"+v{i}*({v:.14g})" for i, (_, v) in enumerate(items))
        return scalar(graph, name, expr, [(f"v{i}", graph, k) for i, (k, _) in enumerate(items)])
    level = 0
    while len(terms) > 6:
        terms = [(block(f"{key}_l{level}_{i}", terms[i:i+6], 0.), 1.) for i in range(0, len(terms), 6)]
        level += 1
    return block(key, terms, base)


def compile_weights(rig, setup, graph, coeff):
    inputs = []
    for src in setup.sources:
        obj, bone, space = rig, src.bone, 'LOCAL_SPACE'
        if setup.reference:
            obj, bone, space = helper(setup, src.bone), "", 'WORLD_SPACE'
            con = obj.constraints.new('COPY_TRANSFORMS')
            con.target, con.subtarget = rig, src.bone
            con.target_space = 'CUSTOM'
            con.space_object, con.space_subtarget = rig, setup.reference
        inputs.append((obj, bone, space))
    kernels = []
    for j, sample in enumerate(setup.samples):
        terms = []
        for i, (src, (obj, bone, space)) in enumerate(zip(setup.sources, inputs)):
            target = sample.inputs[src.name]
            if setup.mode == 'ROTATION':
                q = Quaternion(target.rotation).normalized()
                dot = '+'.join(f'{k}*({v:.14g})' for k, v in zip("wxyz", q))
                expr = f"pow(2*acos(min(1,abs({dot})))/{setup.angle_radius:.14g},2)"
                vars = [(k, obj, (bone, space, 'ROT_' + k.upper())) for k in 'wxyz']
            else:
                dist = '+'.join(f'pow({k}-({v:.14g}),2)' for k, v in zip("xyz", target.location))
                expr = f"({dist})/({setup.distance_radius ** 2:.14g})"
                vars = [(k, obj, (bone, space, 'LOC_' + k.upper())) for k in 'xyz']
            terms.append((scalar(graph, f"d{j}_{i}", expr, vars), 1 / len(inputs)))
        mean = weighted_sum(graph, f"mean{j}", terms)
        r = scalar(graph, f"r{j}", "sqrt(max(0,x))", [('x', graph, mean)])
        kernels.append(scalar(graph, f"k{j}", "pow(max(0,1-r),4)*(1+4*r)", [('r', graph, r)]))
    weights = []
    for j in range(len(kernels)):
        raw = weighted_sum(graph, f"raw{j}", zip(kernels, coeff[:, j]))
        weights.append(scalar(graph, f"c{j}", "min(1,max(0,x))", [('x', graph, raw)]))
    total = weighted_sum(graph, "total", [(k, 1.) for k in weights])
    graph["solo"] = -1
    for j, k in enumerate(weights):
        scalar(graph, f"w{j}", f"(1 if s=={j} else 0) if s>=0 else c/max(1,t)",
               [('s', graph, 'solo'), ('c', graph, k), ('t', graph, total)])


def validate(rig, setup):
    if not setup.sources or not setup.samples or not setup.outputs:
        raise ValueError("Add a source, a recorded sample and an output")
    sources = {s.bone for s in setup.sources}
    if len(sources) != len(setup.sources) or setup.reference in sources:
        raise ValueError("Choose distinct source and reference bones")
    def inputs(system):
        ancestors = set()
        for name in [s.bone for s in system.sources] + ([system.reference] if system.reference else []):
            pb = rig.pose.bones.get(name)
            if not pb:
                raise ValueError(f"Missing input bone: {name}")
            ancestors.update(b.name for b in [pb, *pb.parent_recursive])
        return ancestors
    forbidden = inputs(setup)
    live = [s for s in rig.pose_driver_settings.sets if s.helpers]
    for out in setup.outputs:
        read_output(rig, out)
        if out.kind == 'SHAPE':
            key = shape_target(out)
            anim = key.id_data.animation_data
            if not key.id_data.is_editable or (anim and anim.drivers.find(key.path_from_id("value"))):
                raise ValueError(f"Shape key is read-only or already driven: {out.target}")
        elif out.target in forbidden:
            raise ValueError("A corrective bone cannot be a source, a reference or an ancestor of either")
        elif any(o.kind == 'BONE' and o.target == out.target for other in live for o in other.outputs):
            raise ValueError(f"Corrective bone is already driven: {out.target}")
    if len({(o.kind, o.mesh.data.shape_keys if o.kind == 'SHAPE' else None, o.target)
            for o in setup.outputs}) != len(setup.outputs):
        raise ValueError("Two outputs point to the same corrective")
    # Follow active outputs downstream; a second setup can close an indirect cycle.
    affected = {o.target for o in setup.outputs if o.kind == 'BONE'}
    edges = [(inputs(s), {o.target for o in s.outputs if o.kind == 'BONE'}) for s in live]
    while affected:
        downstream = {b for reads, writes in edges if reads & affected for b in writes} - affected
        if downstream & forbidden:
            raise ValueError("The selected outputs would create a pose driver cycle")
        if not downstream:
            break
        affected.update(downstream)
    if base := base_pose(setup):
        sync_base_inputs(setup, base)
    return interpolation(setup)


def unbind(rig, setup):
    if not setup.helpers:
        return
    graph = setup.helpers[0].obj
    owned = {h.obj for h in setup.helpers if h.obj}
    # Duplicated armatures can initially point to the same helper network.
    shared = any(other != rig and hasattr(other, "pose_driver_settings") and
                 any(s.helpers and s.helpers[0].obj == graph for s in other.pose_driver_settings.sets)
                 for other in bpy.data.objects if other.type == 'ARMATURE')
    for b in rig.pose.bones:
        for con in list(b.constraints):
            if con.type == 'COPY_TRANSFORMS' and con.target in owned:
                b.constraints.remove(con)
    for i, out in enumerate(setup.outputs):
        keys = out.bound_keys
        if keys and keys.animation_data and not shared:
            for fc in list(keys.animation_data.drivers):
                if any(t.id == graph and t.data_path == prop(f"out{i}") for v in fc.driver.variables for t in v.targets):
                    path = fc.data_path
                    keys.driver_remove(path)
                    try:
                        keys.path_resolve(path.rsplit('.', 1)[0]).value = out.base.amount
                    except ValueError:
                        pass
        out.bound_keys = None
    setup.helpers.clear()
    if not shared:
        for obj in owned:
            bpy.data.objects.remove(obj, do_unlink=True)


def bind(rig, setup):
    coeff = validate(rig, setup)
    graph = helper(setup, setup.name)
    try:
        compile_weights(rig, setup, graph, coeff)
        for i, out in enumerate(setup.outputs):
            base = out.base
            poses = [s.outputs[out.name] for s in setup.samples]
            def blend(key, rest, vals):
                return weighted_sum(graph, key, [(f"w{j}", float(v)-rest) for j, v in enumerate(vals)], rest)
            if out.kind == 'SHAPE':
                key = shape_target(out)
                channel = blend(f"out{i}", base.amount, [p.amount for p in poses])
                out.bound_keys = key.id_data
                expression(key, 'value', 'v', [('v', graph, channel)])
                continue
            target = helper(setup, out.target)
            target.rotation_mode = 'QUATERNION'
            for field in ('location', 'scale'):
                for axis in range(3):
                    k = blend(f"b{i}_{field}{axis}", getattr(base, field)[axis],
                              [getattr(p, field)[axis] for p in poses])
                    expression(target, field, 'v', [('v', graph, k)], axis)
            q0 = Quaternion(base.rotation).normalized()
            qs = [Quaternion(p.rotation).normalized() for p in poses]
            for q in qs:
                q.make_compatible(q0)
            channels = [blend(f"b{i}_q{k}", q0[k], [q[k] for q in qs]) for k in range(4)]
            norm = scalar(graph, f"b{i}_norm", "sqrt(max(1e-20,w*w+x*x+y*y+z*z))",
                          [(k, graph, v) for k, v in zip("wxyz", channels)])
            for k, v in enumerate(channels):
                expression(target, 'rotation_quaternion', 'q/n', [('q', graph, v), ('n', graph, norm)], k)
            con = rig.pose.bones[out.target].constraints.new('COPY_TRANSFORMS')
            con.name = "Pose Driver " + setup.name
            con.target = target
            con.owner_space = 'LOCAL'
            con.target_space = 'WORLD'
    except Exception:
        unbind(rig, setup)
        raise


def source_names(rig):
    selected = [b.name for b in rig.pose.bones if b.select and not b.hide] if rig.mode == 'POSE' else []
    active = rig.data.bones.active
    return selected or ([active.name] if active else [])


def add_sources(rig, setup, names):
    evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
    existing = {s.bone for s in setup.sources}
    names = [n for n in dict.fromkeys(names) if n not in existing]
    inputs = [source_matrix(evaluated, n, setup.reference) for n in names]
    for n, mat in zip(names, inputs):
        src = named(setup.sources)
        src.bone = n
        for sample in setup.samples:
            value = sample.inputs.add()
            value.name = src.name
            store_value(value, mat)
            value.basis = [x for row in evaluated.pose.bones[n].matrix_basis for x in row]
        setup.source_index = len(setup.sources) - 1
    return len(names)


def add_output(rig, setup):
    kind = setup.output_kind
    name = setup.pick_key if kind == 'SHAPE' else setup.pick_bone
    mesh = setup.pick_mesh if kind == 'SHAPE' else None
    append_output(rig, setup, kind, mesh, name)


def append_output(rig, setup, kind, mesh, name, initial=None):
    if any((out.kind, out.mesh, out.target) == (kind, mesh, name) for out in setup.outputs):
        raise ValueError("This output is already in the list")
    out = named(setup.outputs)
    out.kind, out.mesh, out.target = kind, mesh, name
    try:
        value = read_output(rig, out)
    except ValueError:
        setup.outputs.remove(len(setup.outputs) - 1)
        raise
    base = base_pose(setup)
    if base and initial is None:
        if kind == 'SHAPE':
            saved = next((v for v in setup.base_shapes if v.keys == mesh.data.shape_keys and v.name == name), None)
            if saved:
                initial = saved.amount
                saved.excluded = False
            elif mesh.find_armature() == rig:
                initial = 0.
        elif bone := base.recall_bones.get(name):
            initial = stored_matrix(bone.basis)
    if initial is None:
        initial = value
    store_value(out.base, initial)
    for sample in setup.samples:
        item = sample.outputs.add()
        item.name = out.name
        store_value(item, initial)
    setup.output_index = len(setup.outputs) - 1


def recall(rig, setup, sample):
    # Resolve all destinations first so a missing bone/key cannot partially recall a pose.
    destinations = [(out, shape_target(out) if out.kind == 'SHAPE' else rig.pose.bones.get(out.target))
                    for out in setup.outputs]
    if any(target is None for _, target in destinations) or any(s.bone not in rig.pose.bones for s in setup.sources):
        raise ValueError("A recorded bone or shape key is missing")
    bones = {v.name: v.basis[:] for v in sample.recall_bones if v.name in rig.pose.bones}
    if not sample.is_base:
        bones.update((src.bone, sample.inputs[src.name].basis[:]) for src in setup.sources)
    for name, basis in bones.items():
        rig.pose.bones[name].matrix_basis = stored_matrix(basis)
    if sample.is_base:
        baselines = {(v.keys, v.name): v for v in setup.base_shapes}
        for _, key in rig_shape_keys(rig):
            saved = baselines.get((key.id_data, key.name))
            if saved and not saved.excluded and key.value != saved.amount:
                key.value = saved.amount
    for out, target in destinations:
        v = sample.outputs[out.name]
        if out.kind == 'SHAPE':
            target.value = v.amount
        else:
            target.matrix_basis = Matrix.LocRotScale(v.location, Quaternion(v.rotation), v.scale)


_ACTIONS = (
    ('NEW', "New Pose Driver"), ('DELETE', "Delete Pose Driver"),
    ('SOURCE', "Add Source"), ('REMOVE_SOURCE', "Remove Source"),
    ('OUTPUT', "Add Output"), ('REMOVE_OUTPUT', "Remove Output"),
    ('BASE', "Record Base Value"),
    ('RECORD', "Record Sample"), ('UPDATE', "Replace Sample"), ('REMOVE_SAMPLE', "Remove Sample"),
    ('RECALL', "Recall Sample"), ('APPLY', "Apply Pose Driver"), ('EDIT', "Edit Samples"),
    ('SOLO', "Solo Sample"), ('LIVE', "Follow Pose"),
)


class POSEDRIVER_OT_edit(bpy.types.Operator):
    bl_idname = "pose_driver.edit"
    bl_label = "Edit Pose Driver"
    bl_options = {'UNDO', 'INTERNAL'}
    action: EnumProperty(items=[(key, label, "") for key, label in _ACTIONS])

    @classmethod
    def poll(cls, context):
        rig = active_rig(context)
        return bool(rig and rig.is_editable and rig.mode != 'EDIT')

    def execute(self, context):
        rig = active_rig(context)
        cfg = rig.pose_driver_settings
        setup = active_setup(rig)
        action = self.action
        try:
            if action == 'NEW':
                setup = cfg.sets.add()
                setup.name = f"Pose Driver {len(cfg.sets)}"
                cfg.index = len(cfg.sets) - 1
                add_sources(rig, setup, source_names(rig))
                snapshot_base(rig, setup)
                sync_base_inputs(setup, setup.samples[0])
            elif setup is None:
                return {'CANCELLED'}
            elif action == 'DELETE':
                unbind(rig, setup)
                cfg.sets.remove(cfg.index)
                cfg.index = max(0, min(cfg.index, len(cfg.sets) - 1))
            elif action == 'EDIT':
                unbind(rig, setup)
            elif action in {'SOLO', 'LIVE'}:
                if not setup.helpers:
                    return {'CANCELLED'}
                graph = setup.helpers[0].obj
                graph["solo"] = setup.sample_index if action == 'SOLO' else -1
                graph.update_tag()
            elif setup.helpers:
                self.report({'WARNING'}, "Choose Edit Samples before changing the setup")
                return {'CANCELLED'}
            elif action == 'SOURCE':
                if not add_sources(rig, setup, [setup.pick_source] if setup.pick_source else source_names(rig)):
                    raise ValueError("Select a new source bone")
                setup.pick_source = ""
            elif action == 'OUTPUT':
                add_output(rig, setup)
            elif action == 'BASE':
                if base_pose(setup) or setup.output_index >= len(setup.outputs):
                    return {'CANCELLED'}
                out = setup.outputs[setup.output_index]
                store_value(out.base, read_output(rig, out))
            elif action in {'REMOVE_SOURCE', 'REMOVE_OUTPUT'}:
                source = action == 'REMOVE_SOURCE'
                items = setup.sources if source else setup.outputs
                index_prop = 'source_index' if source else 'output_index'
                i = getattr(setup, index_prop)
                if i >= len(items):
                    return {'CANCELLED'}
                if not source and base_pose(setup) and items[i].kind == 'SHAPE' and items[i].mesh:
                    out = items[i]
                    keys = out.mesh.data.shape_keys
                    saved = next((v for v in setup.base_shapes if v.keys == keys and v.name == out.target), None)
                    if not saved:
                        saved = setup.base_shapes.add()
                        saved.keys, saved.name, saved.amount = keys, out.target, out.base.amount
                    saved.excluded = True
                for sample in setup.samples:
                    data = sample.inputs if source else sample.outputs
                    k = data.find(items[i].name)
                    if k >= 0:
                        data.remove(k)
                items.remove(i)
                setattr(setup, index_prop, max(0, min(i, len(items) - 1)))
            elif action == 'RECORD':
                capture(rig, setup)
            elif action == 'APPLY':
                bind(rig, setup)
            else:
                if setup.sample_index >= len(setup.samples):
                    return {'CANCELLED'}
                sample = setup.samples[setup.sample_index]
                if sample.is_base and action in {'UPDATE', 'REMOVE_SAMPLE'}:
                    self.report({'WARNING'}, "Base Pose stores the starting pose")
                    return {'CANCELLED'}
                if action == 'UPDATE':
                    capture(rig, setup, sample)
                elif action == 'RECALL':
                    recall(rig, setup, sample)
                elif action == 'REMOVE_SAMPLE':
                    setup.samples.remove(setup.sample_index)
                    setup.sample_index = max(0, min(setup.sample_index, len(setup.samples) - 1))
        except (ValueError, RuntimeError, KeyError, np.linalg.LinAlgError) as exc:
            self.report({'WARNING'}, str(exc))
            return {'CANCELLED'}
        context.view_layer.update()
        if context.area:
            context.area.tag_redraw()
        return {'FINISHED'}


def button(layout, action, icon='NONE', text=None, *, depress=False):
    label = dict(_ACTIONS)[action] if text is None else text
    layout.operator("pose_driver.edit", text=label, icon=icon, depress=depress).action = action


class POSEDRIVER_HT_header(bpy.types.Header):
    bl_space_type = 'POSE_DRIVER'

    def draw(self, context):
        layout = self.layout
        layout.template_header()
        layout.label(text="Pose Driver", icon='DRIVER')
        layout.prop(context.scene, "pose_driver_rig", text="")


class POSEDRIVER_UL_items(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        if isinstance(item, PD_Source):
            if data.helpers:
                layout.label(text=item.bone, icon='BONE_DATA', translate=False)
            else:
                layout.prop_search(item, "bone", active_rig(context).data, "bones", text="")
        elif isinstance(item, PD_Output):
            label = f"{item.mesh.name} · {item.target}" if item.mesh else item.target
            layout.label(text=label, icon='SHAPEKEY_DATA' if item.kind == 'SHAPE' else 'BONE_DATA', translate=False)
        else:
            row = layout.row(align=True)
            if isinstance(item, PD_Sample) and item.is_base:
                row.label(text="Base Pose")
            else:
                row.prop(item, "name", text="", emboss=False)
            if isinstance(item, PD_Sample) and data.output_index < len(data.outputs):
                out = data.outputs[data.output_index]
                if out.kind == 'SHAPE' and (value := item.outputs.get(out.name)):
                    row.label(text=f"{out.target}  {value.amount:.3f}", translate=False)
            if isinstance(item, PD_Sample) and data.helpers:
                graph = data.helpers[0].obj.evaluated_get(context.evaluated_depsgraph_get())
                weight = float(graph.get(f"w{index}", 0.))
                row.progress(factor=max(0., min(1., weight)), type='BAR', text=f"{weight:.0%}")


class PosePanel:
    bl_space_type = 'POSE_DRIVER'
    bl_region_type = 'WINDOW'

    @classmethod
    def poll(cls, context):
        rig = active_rig(context)
        return bool(rig and active_setup(rig) is not None)


class POSEDRIVER_PT_sets(PosePanel, bpy.types.Panel):
    bl_label = "Pose Drivers"

    @classmethod
    def poll(cls, context):
        return True

    def draw(self, context):
        layout = self.layout
        rig = active_rig(context)
        if not rig:
            layout.label(text="Select an armature or choose one in the header")
            return
        cfg = rig.pose_driver_settings
        row = layout.row()
        row.template_list("POSEDRIVER_UL_items", "sets", cfg, "sets", cfg, "index", rows=2)
        column = row.column(align=True)
        button(column, 'NEW', 'ADD', "")
        button(column, 'DELETE', 'REMOVE', "")
        setup = active_setup(rig)
        if setup:
            button(layout, 'EDIT' if setup.helpers else 'APPLY', 'GREASEPENCIL' if setup.helpers else 'CHECKMARK')


class POSEDRIVER_PT_sources(PosePanel, bpy.types.Panel):
    bl_label = "Source Bones"
    bl_order = 2
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        rig = active_rig(context)
        setup = active_setup(rig)
        layout = self.layout
        layout.enabled = not setup.helpers
        layout.prop(setup, "mode", expand=True)
        layout.prop(setup, "angle_radius" if setup.mode == 'ROTATION' else "distance_radius")
        ref = layout.row()
        ref.enabled = not any(not s.is_base for s in setup.samples)
        ref.prop_search(setup, "reference", rig.data, "bones")
        layout.template_list("POSEDRIVER_UL_items", "sources", setup, "sources", setup, "source_index", rows=2)
        row = layout.row(align=True)
        row.prop_search(setup, "pick_source", rig.data, "bones", text="")
        button(row, 'SOURCE', 'ADD', "")
        button(row, 'REMOVE_SOURCE', 'REMOVE', "")


class POSEDRIVER_PT_outputs(PosePanel, bpy.types.Panel):
    bl_label = "Corrective Outputs"
    bl_order = 3

    def draw(self, context):
        rig = active_rig(context)
        setup = active_setup(rig)
        layout = self.layout
        if not setup.helpers and base_pose(setup):
            layout.label(text="Record Sample detects changed shape keys.")
        layout.template_list("POSEDRIVER_UL_items", "outputs", setup, "outputs", setup, "output_index", rows=2)
        if setup.helpers:
            return
        if setup.output_index < len(setup.outputs):
            out = setup.outputs[setup.output_index]
            if out.kind == 'SHAPE':
                if out.mesh and out.mesh.data.shape_keys:
                    layout.prop_search(out, "target", out.mesh.data.shape_keys, "key_blocks", text="Shape Key")
                try:
                    layout.prop(shape_target(out), "value", text=out.target, slider=True)
                except ValueError:
                    layout.label(text="Missing shape key", icon='ERROR')
            else:
                layout.prop_search(out, "target", rig.data, "bones", text="Corrective Bone")
                if (bone := rig.pose.bones.get(out.target)):
                    layout.prop(bone, "location")
                    rotation = {'QUATERNION': 'rotation_quaternion', 'AXIS_ANGLE': 'rotation_axis_angle'}
                    layout.prop(bone, rotation.get(bone.rotation_mode, 'rotation_euler'))
                    layout.prop(bone, "scale")
            if not base_pose(setup):
                button(layout, 'BASE', 'FILE_REFRESH')
        layout.prop(setup, "output_kind", expand=True)
        if setup.output_kind == 'BONE':
            layout.prop_search(setup, "pick_bone", rig.data, "bones")
        else:
            layout.prop(setup, "pick_mesh")
            if setup.pick_mesh and setup.pick_mesh.data.shape_keys:
                layout.prop_search(setup, "pick_key", setup.pick_mesh.data.shape_keys, "key_blocks")
        row = layout.row(align=True)
        button(row, 'OUTPUT', 'ADD')
        button(row, 'REMOVE_OUTPUT', 'REMOVE', "")


class POSEDRIVER_PT_samples(PosePanel, bpy.types.Panel):
    bl_label = "Pose Samples"
    bl_order = 1

    def draw(self, context):
        setup = active_setup(active_rig(context))
        layout = self.layout
        layout.template_list("POSEDRIVER_UL_items", "samples", setup, "samples", setup, "sample_index", rows=4)
        row = layout.row(align=True)
        if setup.helpers:
            solo = setup.helpers[0].obj.get("solo", -1)
            button(row, 'SOLO', 'SOLO_ON', depress=solo == setup.sample_index)
            button(row, 'LIVE', 'PLAY', depress=solo < 0)
        else:
            button(row, 'RECORD', 'ADD')
            if setup.samples:
                is_base = setup.samples[setup.sample_index].is_base
                if not is_base:
                    button(row, 'REMOVE_SAMPLE', 'REMOVE', "")
                row = layout.row(align=True)
                button(row, 'RECALL', 'LOOP_BACK')
                if not is_base:
                    button(row, 'UPDATE', 'FILE_REFRESH')


classes = (PD_Value, PD_Source, PD_Output, PD_Sample, PD_Helper, PD_BaseShape, PD_Set, PD_Settings,
           POSEDRIVER_OT_edit, POSEDRIVER_HT_header, POSEDRIVER_UL_items, POSEDRIVER_PT_sets,
           POSEDRIVER_PT_sources, POSEDRIVER_PT_outputs, POSEDRIVER_PT_samples)


def register():
    if not hasattr(bpy.types, "SpacePoseDriver"):
        return
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Object.pose_driver_settings = PointerProperty(type=PD_Settings)
    bpy.types.Scene.pose_driver_rig = PointerProperty(name="Armature", type=bpy.types.Object,
                                                      poll=lambda self, obj: obj.type == 'ARMATURE')


def unregister():
    if not hasattr(bpy.types.Object, "pose_driver_settings"):
        return
    del bpy.types.Scene.pose_driver_rig
    del bpy.types.Object.pose_driver_settings
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
