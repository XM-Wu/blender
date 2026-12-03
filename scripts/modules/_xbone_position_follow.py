# SPDX-License-Identifier: GPL-2.0-or-later
"""Native weighted position-follow bindings and compatibility with legacy transform stacks."""

import math
import bpy
from bpy.app.handlers import persistent
from bpy.app.translations import pgettext_data as data_


FOLLOW = 'MULTI_BONE_POSITION_FOLLOW'


def _legacy_transform(constraint, rig):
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
            targets = constraint.targets if constraint.type in {'ARMATURE', FOLLOW} else (constraint,)
            for target in targets:
                if getattr(target, "target", None) == rig and getattr(target, "subtarget", ""):
                    source = rig.pose.bones.get(target.subtarget)
                    if source:
                        pending.append(source)
    return False


def _canonical_mapping(con, rig, owner):
    return (_legacy_transform(con, rig)
            and con.space_subtarget == (owner.parent.name if owner.parent else "")
            and con.use_motion_extrapolate
            and (con.map_to_x_from, con.map_to_y_from, con.map_to_z_from) == ('X', 'Y', 'Z')
            and all(getattr(con, "to_min_" + a) == 0 and getattr(con, "to_max_" + a) == 1
                    and math.isclose(getattr(con, "from_max_" + a) - getattr(con, "from_min_" + a),
                                     1., abs_tol=1e-4) for a in "xyz"))


def _legacy_constraints(rig, owner):
    # The first two-source implementation stored the translated constraint name in the file.
    prefixes = ("Position Follow · ", "位置跟随 · ", data_("Position Follow") + " · ")
    return [con for con in owner.constraints if con.type == 'TRANSFORM'
            and (con.is_xbone_position_follow
                 or (con.name.startswith(prefixes) and _canonical_mapping(con, rig, owner)))]


def _first_native(owner):
    return next((con for con in owner.constraints if con.type == FOLLOW), None)


def target_weights(rig, owner):
    con = _first_native(owner)
    if con:
        return [(t.subtarget, t.weight) for t in con.targets if t.subtarget]
    return [(c.subtarget, c.influence) for c in _legacy_constraints(rig, owner)]


def _action_constraint_paths():
    # Include stashed and currently unassigned actions that may still be used on this rig.
    return {fc.data_path for action in bpy.data.actions for layer in action.layers
            for strip in layer.strips for bag in getattr(strip, "channelbags", ())
            for fc in bag.fcurves if "].constraints[" in fc.data_path}


def _referenced_paths(rig, users):
    paths = set()
    if rig.animation_data:
        paths.update(fc.data_path for fc in rig.animation_data.drivers)
    for user in (rig, *users):
        anim = getattr(user, "animation_data", None)
        if anim:
            for fc in anim.drivers:
                for var in fc.driver.variables:
                    paths.update(t.data_path for t in var.targets if t.id == rig)
    for scene in bpy.data.scenes:
        for keying_set in scene.keying_sets:
            paths.update(p.data_path for p in keying_set.paths if p.id == rig)
    return paths


def _new_bound_row(card, name, weight, offset):
    row = card.targets.new()
    try:
        row.subtarget = name
        if row.subtarget != name:
            raise ValueError("Invalid position follow target")
        row.bind_position = offset
        row.is_bound = True
        row.weight = weight
    except Exception:
        card.targets.remove(row)
        raise
    return row


def _convert_legacy(rig, owner, old, paths):
    # Summed native transforms can be collapsed only when their order, reference frame
    # and influences can be represented by a single weighted constraint.
    first = owner.constraints.find(old[0].name)
    if ((owner.parent and owner.bone.use_connect) or
            list(owner.constraints)[first:first + len(old)] != old or
            len({c.subtarget for c in old}) != len(old) or
            any(c.mute or not _canonical_mapping(c, rig, owner)
                or not (target := rig.pose.bones.get(c.subtarget))
                or depends_on(target, owner, rig) for c in old)):
        return None
    total = math.fsum(c.influence for c in old)
    prefixes = tuple(c.path_from_id() for c in old)
    if total > 1.000001 or any(path.startswith(prefixes) for path in paths):
        return None
    card = owner.constraints.new(FOLLOW)
    try:
        card.mute = True
        for con in old:
            offset = tuple(getattr(con, "from_min_" + axis) for axis in "xyz")
            _new_bound_row(card, con.subtarget, con.influence, offset)
        card.influence = min(total, 1.) if total else 1.
        card.show_expanded = old[0].show_expanded
        owner.constraints.move(len(owner.constraints) - 1, first)
    except Exception:
        owner.constraints.remove(card)
        raise
    for con in old:
        owner.constraints.remove(con)
    card.mute = False
    return card


@persistent
def migrate_on_load(_unused):
    # Ordinary files do not need animation or ID-user scans.
    candidates = {}
    for rig in bpy.data.objects:
        if rig.type == 'ARMATURE' and rig.pose and rig.is_editable and not rig.library and not rig.override_library:
            rows = [(pb, old) for pb in rig.pose.bones if pb.constraints
                    and (old := _legacy_constraints(rig, pb))]
            if rows:
                candidates[rig] = rows
    if candidates:
        actions = _action_constraint_paths()
        users = bpy.data.user_map(subset=list(candidates))
        for rig, rows in candidates.items():
            paths = actions | _referenced_paths(rig, users.get(rig, ()))
            for owner, old in rows:
                _convert_legacy(rig, owner, old, paths)


def _bind_positions(evaluated, owner, names):
    posed = evaluated.pose.bones
    reference = posed[owner.parent.name].matrix.inverted() if owner.parent else None
    return {name: reference @ posed[name].head if reference else posed[name].head.copy() for name in names}


def rebind(rig, evaluated, owner, constraint):
    rows = [t for t in constraint.targets if t.subtarget]
    if not rows or any(t.target != rig or rig.pose.bones.get(t.subtarget) is None for t in rows):
        raise ValueError("Choose an existing bone for every target")
    positions = _bind_positions(evaluated, owner, [t.subtarget for t in rows])
    for row in rows:
        row.bind_position = positions[row.subtarget]
        row.is_bound = True


def bind_targets(rig, evaluated, owner_name, targets, *, constraint=None):
    owner = rig.pose.bones.get(owner_name)
    if owner is None:
        raise ValueError("Choose an anchor bone")
    if owner.parent and owner.bone.use_connect:
        raise ValueError("Choose an unconnected anchor bone so its head can move")
    weights = {}
    for name, weight in targets:
        source = rig.pose.bones.get(name)
        if source is None:
            raise ValueError("Choose an existing bone for every target")
        if name in weights:
            raise ValueError("Each target bone must be unique")
        if not math.isfinite(weight) or weight < 0:
            raise ValueError("Target weights must be finite and nonnegative")
        if depends_on(source, owner, rig):
            raise ValueError("A position target depends on the anchor")
        weights[name] = weight
    if not any(weights.values()):
        raise ValueError("Give at least one target a positive weight")
    card = constraint or _first_native(owner)
    if card and (card.type != FOLLOW or owner.constraints.get(card.name) != card):
        raise ValueError("Choose a position follow constraint on the anchor bone")
    if not card and (old := _legacy_constraints(rig, owner)):
        users = bpy.data.user_map(subset=[rig])
        card = _convert_legacy(rig, owner, old, _action_constraint_paths() | _referenced_paths(rig, users.get(rig, ())))
        if not card:
            raise ValueError("Existing animated or customized follow constraints require manual editing")

    existing = {row.subtarget: row for row in card.targets if row.subtarget} if card else {}
    missing = [name for name in weights if name not in existing or not existing[name].is_bound]
    offsets = _bind_positions(evaluated, owner, missing) if missing else {}
    new_card = card is None
    if new_card:
        card = owner.constraints.new(FOLLOW)
    added = []
    previous = []
    try:
        for name, weight in weights.items():
            row = existing.get(name)
            if row is None:
                added.append(_new_bound_row(card, name, weight, offsets[name]))
            else:
                previous.append((row, row.weight, row.bind_position[:], row.is_bound))
                row.weight = weight
                if not row.is_bound:
                    row.bind_position = offsets[name]
                    row.is_bound = True
    except Exception:
        if new_card:
            owner.constraints.remove(card)
        else:
            for row in reversed(added):
                card.targets.remove(row)
            for row, weight, offset, bound in previous:
                row.weight, row.bind_position, row.is_bound = weight, offset, bound
        raise
    for row in reversed(list(card.targets)):
        if row.subtarget not in weights:
            card.targets.remove(row)
    return card


def bind(rig, evaluated, owner_name, target_a, target_b):
    """Original two-target API. Repeat calls preserve artist-edited weights."""
    owner = rig.pose.bones.get(owner_name)
    if not owner or not target_a or not target_b or target_a == target_b:
        raise ValueError("Choose an anchor and two different target bones")
    existing = target_weights(rig, owner)
    if existing:
        if len(existing) == 2 and {n for n, _ in existing} == {target_a, target_b}:
            return
        raise ValueError("Remove the existing position follow before binding new targets")
    bind_targets(rig, evaluated, owner_name, ((target_a, 1.), (target_b, 1.)))


def simulation_depths(chains, bones, moving, parents, depths):
    """Publish simulated targets before sampling a chain attached to their follower."""
    dependencies = [{p} if p is not None else set() for p in parents]
    follows_simulation = False
    for i, chain in enumerate(chains):
        root = bones[chain.names[0]]
        for name in (*chain.names, *(p.name for p in root.parent_recursive)):
            for constraint in bones[name].constraints:
                if constraint.type == FOLLOW:
                    targets = [t.subtarget for t in constraint.targets if t.target
                               and t.target.original == root.id_data.original and t.is_bound]
                elif _legacy_transform(constraint, root.id_data):
                    targets = [constraint.subtarget]
                else:
                    continue
                for target_name in targets:
                    target = bones.get(target_name)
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
