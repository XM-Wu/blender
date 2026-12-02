# SPDX-License-Identifier: GPL-2.0-or-later
"""Two native position constraints, bound relative to the driven bone's parent."""

from bpy.app.translations import pgettext_data as data_


def is_position_follow(constraint, rig):
    return (constraint.type == 'TRANSFORM' and constraint.target
            and constraint.target.original == rig.original and constraint.subtarget
            and constraint.map_from == 'LOCATION' and constraint.map_to == 'LOCATION'
            and constraint.mix_mode == 'ADD' and constraint.target_space == 'CUSTOM'
            and constraint.owner_space == 'CUSTOM' and constraint.space_object
            and constraint.space_object.original == rig.original)


def depends_on(bone, owner, rig):
    pending = [bone]
    seen = set()
    while pending:
        bone = pending.pop()
        if bone == owner:
            return True
        if bone.name in seen:
            continue
        seen.add(bone.name)
        if bone.parent:
            pending.append(bone.parent)
        for constraint in bone.constraints:
            if (constraint.space_object == rig and constraint.space_subtarget
                    and 'CUSTOM' in {constraint.owner_space, constraint.target_space}):
                reference = rig.pose.bones.get(constraint.space_subtarget)
                if reference:
                    pending.append(reference)
            targets = constraint.targets if constraint.type == 'ARMATURE' else (constraint,)
            for target in targets:
                if getattr(target, "target", None) == rig and getattr(target, "subtarget", ""):
                    source = rig.pose.bones.get(target.subtarget)
                    if source:
                        pending.append(source)
    return False


def bind(rig, evaluated, owner_name, target_a, target_b):
    bones = rig.pose.bones
    owner = bones.get(owner_name)
    targets = [bones.get(name) for name in (target_a, target_b)]
    if not owner or not all(targets) or target_a == target_b:
        raise ValueError("Choose an anchor and two different target bones")
    if owner.parent and owner.bone.use_connect:
        raise ValueError("Choose an unconnected anchor bone so its head can move")
    if any(depends_on(source, owner, rig) for source in targets):
        raise ValueError("A position target depends on the anchor")
    existing = [c for c in owner.constraints if is_position_follow(c, rig)]
    if existing:
        if len(existing) == 2 and {c.subtarget for c in existing} == {target_a, target_b}:
            return
        raise ValueError("Remove the existing position follow before binding new targets")
    posed = evaluated.pose.bones
    reference = posed[owner.parent.name].matrix.inverted() if owner.parent else None
    offsets = [reference @ posed[source.name].head if reference else posed[source.name].head.copy()
               for source in targets]
    created = []
    try:
        for source, offset in zip(targets, offsets):
            constraint = owner.constraints.new('TRANSFORM')
            created.append(constraint)
            constraint.name = data_("Position Follow") + " · " + source.name
            constraint.target, constraint.subtarget = rig, source.name
            constraint.space_object = rig
            if owner.parent:
                constraint.space_subtarget = owner.parent.name
            constraint.owner_space = constraint.target_space = 'CUSTOM'
            constraint.map_from = constraint.map_to = 'LOCATION'
            constraint.mix_mode = 'ADD'
            constraint.use_motion_extrapolate = True
            constraint.influence = .5
            for axis, value in zip("xyz", offset):
                setattr(constraint, "from_min_" + axis, value)
                setattr(constraint, "from_max_" + axis, value + 1.)
                setattr(constraint, "to_min_" + axis, 0.)
                setattr(constraint, "to_max_" + axis, 1.)
    except Exception:
        for constraint in reversed(created):
            owner.constraints.remove(constraint)
        raise


def simulation_depths(chains, bones, moving, parents, depths):
    """Publish simulated targets before sampling a chain attached to their follower."""
    dependencies = [{p} if p is not None else set() for p in parents]
    follows_simulation = False
    for i, chain in enumerate(chains):
        root = bones[chain.names[0]]
        for name in (*chain.names, *(p.name for p in root.parent_recursive)):
            for constraint in bones[name].constraints:
                if not is_position_follow(constraint, root.id_data):
                    continue
                target = bones.get(constraint.subtarget)
                if target:
                    driver = next((moving[b.name] for b in (target, *target.parent_recursive)
                                   if b.name in moving), None)
                    if driver is not None:
                        dependencies[i].add(driver)
                        follows_simulation = True
    if not follows_simulation:
        return depths, False
    result = {}
    while len(result) < len(chains):
        ready = [i for i, deps in enumerate(dependencies) if i not in result and deps <= result.keys()]
        if not ready:
            raise ValueError("Position follow would create a cycle between simulated chains")
        for i in ready:
            result[i] = max((result[p] + 1 for p in dependencies[i]), default=0)
    return [result[i] for i in range(len(chains))], True
