# SPDX-License-Identifier: GPL-2.0-or-later
"""Portable XBone parameter snapshots for the clipboard and the user's preset library."""
import json
import math
import os
import tempfile
from pathlib import Path
import uuid

import bpy


def capture(owner):
    import xbone_dynamics as xb
    chain = isinstance(owner, xb.XBD_Chain)
    values = {}
    for key, _, _ in xb.CHAIN_FIELDS:
        src = xb.parameter_owner(owner, key) if chain else owner
        if key == 'depth_curves':
            curves = {}
            for param, _, _ in xb.PARAMETERS:
                node = src.depth_curves.nodes.get(param) if src.depth_curves else None
                if node and node.bl_idname == 'ShaderNodeFloatCurve':
                    m = node.mapping
                    curves[param] = dict(mute=node.mute, extend=m.extend, clip=m.use_clip,
                                         bounds=[m.clip_min_x, m.clip_min_y, m.clip_max_x, m.clip_max_y],
                                         points=[[p.location.x, p.location.y, p.handle_type] for p in m.curves[0].points])
            values[key] = curves
        else:
            values[key] = getattr(src, key)
        if key == 'gravity':
            values['use_custom_gravity'] = src.use_custom_gravity
        elif key == 'backward_distance':
            values['limit_backward_drift'] = src.limit_backward_drift
    data = dict(format="xbone-parameters", version=1, values=values)
    swing = xb.parameter_owner(owner, 'root_angle') if chain else owner
    if swing.root_swing_mode == 'DIRECTIONAL' or swing.is_property_set("root_swing_angles"):
        data['root_swing'] = dict(mode=swing.root_swing_mode, angles=list(swing.root_swing_angles))
    if not chain:
        data['group'] = dict(lateral_mode=owner.lateral_mode, lateral_stiffness=owner.lateral_stiffness)
    return data


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("Invalid numeric parameter")
    return value


def apply(owner, data):
    import xbone_dynamics as xb
    if not isinstance(data, dict) or data.get('format') != 'xbone-parameters' or data.get('version') != 1:
        raise ValueError("Expected XBone parameters copied from a chain or group")
    if not isinstance(data.get('values'), dict):
        raise ValueError("Invalid XBone parameter block")
    values = data['values'].copy()
    curves = values.pop('depth_curves')
    if set(values) != {k for k, _, _ in xb.CHAIN_FIELDS if k != 'depth_curves'} | {'use_custom_gravity', 'limit_backward_drift'}:
        raise ValueError("Incomplete XBone parameters")
    for key, value in values.items():
        prop = owner.bl_rna.properties[key]
        if prop.type == 'BOOLEAN':
            if type(value) is not bool:
                raise ValueError(f"Invalid switch: {key}")
        elif not prop.hard_min <= number(value) <= prop.hard_max:
            raise ValueError(f"Parameter out of range: {key}")
    swing = data.get('root_swing')
    if swing is not None and (not isinstance(swing, dict) or swing.get('mode') not in ('UNIFORM', 'DIRECTIONAL') or
                              not isinstance(swing.get('angles'), list) or len(swing['angles']) != 4 or
                              any(not 0 <= number(a) <= owner.bl_rna.properties['root_swing_angles'].hard_max
                                  for a in swing['angles'])):
        raise ValueError("Invalid directional root swing limits")
    extra = data.get('group', {})
    if not isinstance(extra, dict) or (extra and (
            set(extra) != {'lateral_mode', 'lateral_stiffness'} or
            extra['lateral_mode'] not in {'NONE', 'AUTO', 'OPEN', 'LOOP'} or
            not 0 <= number(extra['lateral_stiffness']) <= 1)):
        raise ValueError("Invalid horizontal link parameters")
    if not isinstance(curves, dict) or not set(curves) <= {k for k, _, _ in xb.PARAMETERS}:
        raise ValueError("Invalid depth curves")
    tree = None
    try:
        if curves:
            tree = bpy.data.node_groups.new(".XBone Depth Curves", 'ShaderNodeTree')
            tree[xb.PROFILE_TAG] = True
        for key, row in curves.items():
            node = tree.nodes.new('ShaderNodeFloatCurve')
            node.name, node.mute = key, row['mute']
            m = node.mapping
            m.clip_min_x, m.clip_min_y, m.clip_max_x, m.clip_max_y = map(number, row['bounds'])
            m.use_clip, m.extend = row['clip'], row['extend']
            m.initialize()
            points = m.curves[0].points
            entries = row['points']
            if not isinstance(entries, list) or len(entries) < 2:
                raise ValueError("A depth curve needs two endpoints")
            for i, (x, y, handle) in enumerate([entries[0], entries[-1], *entries[1:-1]]):
                x, y = number(x), number(y)
                p = points[i] if i < 2 else points.new(x, y)
                p.location, p.handle_type = (x, y), handle
            m.update()
        old = owner.depth_curves
        for key, value in values.items():
            setattr(owner, key, value)
        owner.root_swing_mode = swing['mode'] if swing else 'UNIFORM'
        if swing:
            owner.root_swing_angles = swing['angles']
        else:
            owner.property_unset("root_swing_angles")
        owner.depth_curves = tree
        if isinstance(owner, xb.XBD_Chain):
            if owner.group_id:
                owner.overrides = {k for k, _, _ in xb.CHAIN_FIELDS}
        else:
            for key, value in extra.items():
                setattr(owner, key, value)
        if old and not old.users and old.is_editable and old.get(xb.PROFILE_TAG):
            bpy.data.node_groups.remove(old)
    finally:
        if tree and not tree.users:
            bpy.data.node_groups.remove(tree)


def directory(create=False):
    path = bpy.utils.user_resource('SCRIPTS', path=os.path.join('presets', 'xbone_dynamics'), create=create)
    return Path(path) if path else None


def library():
    folder = directory()
    entries = []
    if folder and folder.is_dir():
        for path in folder.glob('*.json'):
            try:
                doc = json.loads(path.read_text(encoding='utf8'))
                if doc['format'] == 'xbone-parameters' and isinstance(doc['name'], str):
                    entries.append((doc['name'], path.stem))
            except (OSError, ValueError, KeyError, TypeError):
                continue
    return sorted(entries, key=lambda entry: entry[0].casefold())


def save(name, data):
    name = name.strip()
    if not name or any(label.casefold() == name.casefold() for label, _ in library()):
        raise ValueError("Choose a nonempty, unused preset name")
    folder = directory(create=True)
    if folder is None:
        raise OSError("Could not create the user preset folder")
    with tempfile.NamedTemporaryFile(dir=folder, suffix='.tmp', delete=False) as fp:
        tmp = Path(fp.name)
    try:
        tmp.write_text(json.dumps(dict(data, name=name), ensure_ascii=False, indent=2), encoding='utf8')
        tmp.replace(folder / (uuid.uuid4().hex + '.json'))
    finally:
        tmp.unlink(missing_ok=True)


def load(identifier):
    folder = directory()
    if folder is None or uuid.UUID(hex=identifier).hex != identifier:
        raise ValueError("Invalid preset identifier")
    return json.loads((folder / (identifier + '.json')).read_text(encoding='utf8'))
