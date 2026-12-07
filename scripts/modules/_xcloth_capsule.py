# SPDX-License-Identifier: GPL-2.0-or-later
"""Keep existing object-based cloth capsules editable when opening older files."""
from _xbone_collision import CLOTH_CAPSULE


def sync_shape(obj):
    mod = next((m for m in obj.modifiers if m.type == 'NODES' and m.node_group and
                m.node_group.get(CLOTH_CAPSULE)), None)
    if not mod:
        return
    col = obj.proxy_cloth_capsule
    values = {"Armature": obj.proxy_cloth.capsule_armature, "Bone": col.bone, "End Bone": col.end,
              "Bound": bool(col.bone), "Use End": bool(col.end),
              "Auto Height": bool(col.bone) and "cylinder_height" not in col}
    for socket in mod.node_group.interface.items_tree:
        if socket.name in values:
            prop = getattr(mod.properties.inputs, socket.identifier)
            if prop.value != values[socket.name]:
                prop.value = values[socket.name]
    obj.update_tag()
