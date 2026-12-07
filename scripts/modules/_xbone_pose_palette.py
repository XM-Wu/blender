# SPDX-License-Identifier: GPL-2.0-or-later
"""Publish FK skin matrices directly when pose output has no other consumers in the mesh."""
import re

import numpy as np
from mathutils import Matrix, Quaternion

from _xbone_preview_skin import RealtimePoseReader


_POSE_PATH = re.compile(r'^(pose\.bones\["(?:\\.|[^"\\])*"\])')


def _object_bone_inputs(obj, rig, moving, paths, geometry=False):
    """Dependencies reaching this transform (or geometry target) through other objects."""
    result, seen = set(), set()
    pending = [(obj, geometry)]
    def follow(target, joint=None, geometry=False):
        if target == rig:
            if joint:
                result.add(joint)
        elif target is not None and hasattr(target, 'matrix_world'):
            pending.append((target, geometry))
    while pending:
        obj, geometry = pending.pop()
        key = obj, geometry
        if key in seen or obj == rig:
            continue
        seen.add(key)
        if obj.type == 'ARMATURE':
            # A second armature may depend on our pose through its own IK or drivers.
            return set(moving)
        follow(obj.parent, obj.parent_bone if obj.parent_type == 'BONE' else '')
        for con in obj.constraints:
            follow(getattr(con, 'target', None), getattr(con, 'subtarget', ''),
                   con.type in {'SHRINKWRAP', 'FOLLOW_PATH', 'CLAMP_TO'})
        for data in (obj, obj.data if geometry else None):
            anim = getattr(data, 'animation_data', None)
            if anim:
                for fc in anim.drivers:
                    for var in fc.driver.variables:
                        for t in var.targets:
                            path = _POSE_PATH.match(t.data_path)
                            follow(t.id, t.bone_target or (paths.get(path[1]) if path else None))
        if geometry:
            for mod in obj.modifiers:
                if mod.type == 'HOOK':
                    follow(mod.object, mod.subtarget)
                elif mod.type not in {'SUBSURF', 'SMOOTH'}:
                    return set(moving)
    return result


def _influenced_bones(rig, moving):
    """Conservative closure through parenting, constraints, and driver bone targets."""
    children = {}
    paths = {b.path_from_id(): b.name for b in rig.pose.bones}
    external = {}
    def dependency(source, dest):
        children.setdefault(source, set()).add(dest)
    for bone in rig.pose.bones:
        if bone.parent:
            dependency(bone.parent.name, bone.name)
        for con in bone.constraints:
            if con.type in {'IK', 'SPLINE_IK'}:
                return None
            for target in [con, *getattr(con, 'targets', ())]:
                if getattr(target, 'target', None) == rig and getattr(target, 'subtarget', ''):
                    dependency(target.subtarget, bone.name)
                elif (obj := getattr(target, 'target', None)) and obj != rig:
                    geometry = con.type in {'SHRINKWRAP', 'FOLLOW_PATH', 'CLAMP_TO'}
                    key = obj, geometry
                    if key not in external:
                        external[key] = _object_bone_inputs(obj, rig, moving, paths, geometry)
                    for name in external[key]:
                        dependency(name, bone.name)
    if rig.animation_data:
        for fc in rig.animation_data.drivers:
            match = _POSE_PATH.match(fc.data_path)
            dest = paths.get(match[1]) if match else None
            for var in fc.driver.variables:
                for t in var.targets:
                    if t.id != rig:
                        if t.id and hasattr(t.id, 'matrix_world'):
                            key = t.id, False
                            if key not in external:
                                external[key] = _object_bone_inputs(t.id, rig, moving, paths)
                            if external[key] and not dest:
                                return None
                            for name in external[key]:
                                dependency(name, dest)
                        continue
                    path = _POSE_PATH.match(t.data_path)
                    name = t.bone_target or (paths.get(path[1]) if path else None)
                    if name:
                        if not dest:
                            return None
                        dependency(name, dest)
    affected = set(moving)
    queue = list(affected)
    while queue:
        new = children.get(queue.pop(), set()) - affected
        affected.update(new)
        queue.extend(new)
    return affected, paths


class DirectPosePalette:
    def __init__(self, solver, reader):
        rig, preview = solver.inputs.source_rig, solver.preview
        names = [solver.inputs.names[index] for index in reader.bones]
        original = {v: k for k, v in solver.sources.items()}
        objects = [original[o] for o in reader.objects]
        self.reader = RealtimePoseReader(rig, solver.inputs.source_scene, names, ())
        self.reader.objects = objects
        self.reader.pose = np.empty_like(reader.pose)
        self.graph = solver.source_layer.depsgraph
        result = _influenced_bones(rig, preview.moving)
        if result is None:
            raise ValueError
        affected, paths = result
        if not max(preview.depths):
            for name in preview.moving:
                b = rig.pose.bones[name]
                if b.constraints or b.is_in_ik_chain or not b.bone.use_inherit_rotation or b.bone.inherit_scale != 'FULL':
                    raise ValueError
        # These mesh placements also have to be independent of the simulated joints.
        for obj in objects:
            if _object_bone_inputs(obj, rig, preview.moving, paths) & affected:
                raise ValueError
        self.names = []
        self.rows = []
        self.parents = []
        for i, name in enumerate(names):
            if name not in affected:
                continue
            bone = rig.pose.bones[name]
            # An unconstrained child can inherit its nearest simulated parent's
            # complete transform. Anything else is evaluated by Blender normally.
            while bone and bone.name not in preview.moving:
                if bone.constraints or bone.bone.inherit_scale != 'FULL' or not bone.bone.use_inherit_rotation:
                    raise ValueError
                bone = bone.parent
            if not bone:
                raise ValueError
            if bone.name not in self.names:
                self.names.append(bone.name)
            self.parents.append(self.names.index(bone.name))
            self.rows.append(1 + i)
        if not self.rows:
            raise ValueError
        self.indices = [(preview.chains[preview.moving[name]],
                         preview.chains[preview.moving[name]].names.index(name)) for name in self.names]
        self.bases = None
        self.previous = None
        self.pose = np.empty_like(reader.pose)

    def snapshot(self):
        """Read the actual editor pose. Bone constraints and controller drivers have already run."""
        baseline = self.reader.read(self.graph)
        changed = (self.previous is None or not np.array_equal(self.previous, self.reader.matrices) or
                   not np.array_equal(self.pose[0], baseline[0]))
        self.pose[:] = baseline
        if not changed:
            return False
        self.previous = self.reader.matrices.copy()
        self.inverse_world = np.linalg.inv(baseline[0])
        bones = self.reader.rig.evaluated_get(self.graph).pose.bones
        self.scales = [bones[n].matrix.to_scale() for n in self.names]
        bases = np.asarray([bones[n].matrix for n in self.names], dtype=np.float32)
        # Copy Rotation decomposes the incoming pose-space basis. Only a positive
        # similarity carries the same scale through every parent's solved rotation.
        axes = bases[:, :3, :3]
        gram = axes.transpose(0, 2, 1) @ axes
        unit = gram[:, 0, 0].reshape(-1, 1, 1)
        if np.any(np.linalg.det(axes) <= 0) or np.any(np.abs(gram - unit * np.eye(3)) > 2e-5 * unit):
            raise ValueError("The authored joint basis requires Blender constraint evaluation")
        self.bases = np.linalg.inv(bases)[self.parents] @ baseline[self.rows]
        return True

    def finish(self, preview):
        samples = preview.direct_samples
        heads = np.asarray([chain.positions[i] for chain, i in self.indices], dtype=np.float32)
        heads = heads @ self.inverse_world[:3, :3].T + self.inverse_world[:3, 3]
        transforms = [Matrix.LocRotScale(pos, Quaternion(tuple(samples[name])[1:]), scale)
                      for pos, name, scale in zip(heads, self.names, self.scales)]
        self.pose[self.rows] = np.asarray(transforms, dtype=np.float32)[self.parents] @ self.bases
        return self.pose
