# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Industry Compatible keymap for this fork.

D is left free so it can be held to edit the transform gizmo pivot.
Ctrl+Shift dragging a gizmo handle uses the same left-mouse gizmo drag.
On the Move tool, that drag vertex-slides in mesh edit mode.
Shift+V starts vertex/edge slide. The modal map uses that same key and
does not keep the previous slide shortcut.
Ctrl and middle mouse shrink/fattens along normals in mesh edit mode.
A opens Apply in the 3D View; Alt+F frames all objects.
"""

import os
import bpy


# ------------------------------------------------------------------------------
# Keymap

DIRNAME, FILENAME = os.path.split(__file__)
IDNAME = os.path.splitext(FILENAME)[0]


def update_fn(_self, _context):
    load()


class Prefs(bpy.types.KeyConfigPreferences):
    bl_idname = IDNAME

    # Add-ons such as X-Ray Selection Tools read the standard key-config
    # mouse preferences when any preferences object exists. XM has fixed
    # Industry Compatible mouse semantics, so expose read-only values rather
    # than configurable options which the generated key-map would ignore.
    select_mouse: bpy.props.EnumProperty(
        name="Select Mouse",
        items=(('LEFT', "Left", "Left mouse selection", 0),
               ('RIGHT', "Right", "Right mouse selection", 1)),
        get=lambda _self: 0,
        options={'HIDDEN'},
    )
    rmb_action: bpy.props.EnumProperty(
        name="Right Mouse Action",
        items=(('TWEAK', "Tweak", "Do not use right mouse for fallback selection", 0),
               ('FALLBACK_TOOL', "Fallback Tool", "Right mouse fallback selection", 1)),
        get=lambda _self: 0,
        options={'HIDDEN'},
    )

    remember_last_tool: bpy.props.BoolProperty(
        name="Remember Last Tool in Group",
        description="Group shortcuts restore the last selected sub-tool instead of cycling",
        default=True,
        update=update_fn,
    )

    def draw(self, layout):
        layout.prop(self, "remember_last_tool")


industry_compatible = bpy.utils.execfile(os.path.join(DIRNAME, "keymap_data", "industry_compatible_data.py"))


def _append_item(keyconfig_data, km_name, item):
    for name, _args, content in keyconfig_data:
        if name == km_name:
            content["items"].append(item)
            return
    raise RuntimeError("keymap not found: " + km_name)


def _keymap_items(keyconfig_data, km_name):
    for name, _args, content in keyconfig_data:
        if name == km_name:
            return content["items"]
    raise RuntimeError("keymap not found: " + km_name)


def _add_xm_items(keyconfig_data, *, remember_last_tool=True):
    for name in ("Weight Paint", "Paint Vertex Selection (Weight, Vertex)",
                 "Paint Face Mask (Weight, Vertex, Texture)"):
        _keymap_items(keyconfig_data, name).insert(0, (
            "paint.skin_pick_pose_influence",
            {"type": 'LEFTMOUSE', "value": 'PRESS', "shift": True, "alt": True},
            None,
        ))
    for operator, event, _options in _keymap_items(keyconfig_data, "Node Editor"):
        if operator == "node.join" and event == {"type": 'J', "value": 'PRESS', "ctrl": True}:
            event["type"] = 'C'
            del event["ctrl"]

    for mode in ("Weight Paint", "Sculpt", "Retopology"):
        _append_item(keyconfig_data, mode, ("wm.call_panel", {"type": 'SPACE', "value": 'PRESS'},
                     {"properties": [("name", "VIEW3D_PT_held_brush_settings"), ("close_on_release", True)]}))
    retopo = _keymap_items(keyconfig_data, "Retopology")
    for key, tool in (('S', "relax"), ('E', "strokes"), ('R', "patches")):
        retopo.append(("wm.tool_set_by_id", {"type": key, "value": 'PRESS'},
                       {"properties": [("name", "builtin.retopo_" + tool)]}))

    # Match Blender's hover selection in geometry editors; Object Mode uses
    # its native Select Linked menu. Ctrl-L remains available from a selection.
    linked = {
        'Mesh': 'mesh.select_linked_pick', 'UV Editor': 'uv.select_linked_pick',
        'Object Mode': 'object.select_linked', 'Armature': 'armature.select_linked_pick',
        'Pose': 'pose.select_linked_pick', 'Curve': 'curve.select_linked_pick',
    }
    for name in (*linked, '3D View', 'Image'):
        items = _keymap_items(keyconfig_data, name)
        items[:] = [item for item in items if not (
            item[1].get('type') == 'L' and item[1].get('key_modifier', 'NONE') == 'NONE'
            and not any(item[1].get(m, False) for m in ('ctrl', 'shift', 'alt', 'oskey', 'hyper', 'any'))
        )]
        if name in linked:
            items.append((linked[name], {'type': 'L', 'value': 'PRESS'}, None))

    outliner = _keymap_items(keyconfig_data, "Outliner")
    for index, (operator, event, options) in enumerate(outliner):
        if operator == "outliner.delete" and event == {"type": 'DEL', "value": 'PRESS'}:
            outliner[index] = (operator, event, {"properties": [("hierarchy", True)]})

    # Move Frame All off A before assigning Apply, removing any Alt+F conflict.
    view_items = _keymap_items(keyconfig_data, '3D View')
    view_items[:] = [item for item in view_items if not (
        item[1].get('type') == 'F' and item[1].get('alt', False)
        and not any(item[1].get(mod, False) for mod in ('ctrl', 'shift', 'oskey', 'hyper'))
    )]
    view_items[:] = [
        (operator, dict(event, type='F', alt=True), options)
        if event.get('type') == 'A'
        and not any(event.get(mod, False) for mod in ('ctrl', 'shift', 'alt', 'oskey', 'hyper'))
        else (operator, event, options)
        for operator, event, options in view_items
    ]
    view_items.append(
        ('wm.call_menu', {'type': 'A', 'value': 'PRESS'},
         {'properties': [('name', 'VIEW3D_MT_object_apply')]}),
    )

    # C marks seams and Shift-C clears them. Remove inherited conflicting bindings
    # from 3D View as it can intercept the mesh-mode shortcut.
    for name in ('UV Editor', 'Mesh', '3D View', 'Image'):
        items = _keymap_items(keyconfig_data, name)
        items[:] = [item for item in items if not (
            item[1].get('type') == 'C' and
            not any(item[1].get(mod, False) for mod in ('ctrl','alt','oskey','hyper')))]
    _append_item(keyconfig_data, 'UV Editor',
                 ('uv_tools.mark_seam', {'type':'C', 'value':'PRESS'}, {'properties':[('clear',False)]}))
    _append_item(keyconfig_data, 'Mesh',
                 ('mesh.mark_seam', {'type':'C', 'value':'PRESS'}, {'properties':[('clear',False)]}))
    _append_item(keyconfig_data, 'UV Editor',
                 ('uv_tools.mark_seam', {'type':'C', 'value':'PRESS', 'shift':True}, {'properties':[('clear',True)]}))
    _append_item(keyconfig_data, 'Mesh',
                 ('mesh.mark_seam', {'type':'C', 'value':'PRESS', 'shift':True}, {'properties':[('clear',True)]}))
    if remember_last_tool:
        for _name, _args, content in keyconfig_data:
            for operator, _event, options in content["items"]:
                if operator != "wm.tool_set_by_id" or not options:
                    continue
                properties = options.get("properties", [])
                if not dict(properties).get("cycle", False):
                    continue
                options["properties"] = [
                    (name, value) for name, value in properties if name not in {"cycle", "use_last"}
                ] + [("cycle", False), ("use_last", True)]

    # Gizmo drags ignore unspecified modifiers, so Ctrl+Shift would miss the handle.
    # The Move tool then turns that drag into vertex slide. See gizmo_move_vert_slide.
    for km_name in ("Generic Gizmo Maybe Drag", "Generic Gizmo Drag"):
        _append_item(
            keyconfig_data,
            km_name,
            ("gizmogroup.gizmo_tweak",
             {"type": 'LEFTMOUSE', "value": 'CLICK_DRAG', "ctrl": True, "shift": True},
             None),
        )
    # Quick shrink/fatten. Release confirms, same as the Shrink/Fatten tool.
    _append_item(
        keyconfig_data,
        "Mesh",
        ("transform.shrink_fatten",
         {"type": 'MIDDLEMOUSE', "value": 'PRESS', "ctrl": True},
         {"properties": [("release_confirm", True)]}),
    )

    # Armatures take precedence over the inherited object-to-face-selection shortcut.
    for name in ("Object Mode", "Armature", "Pose"):
        _keymap_items(keyconfig_data, name).insert(
            0, ("object.xm_enter_pose_mode", {"type": 'THREE', "value": 'PRESS'}, None))

    # Object Mode already enters Edit Mode on 2. Provide the same entry from Pose Mode.
    _keymap_items(keyconfig_data, "Pose").insert(
        0, ("object.mode_set", {"type": 'TWO', "value": 'PRESS'},
            {"properties": [("mode", 'EDIT')]}))

    curve_items = _keymap_items(keyconfig_data, "Curve")
    curve_items[:] = [
        ("curve.delete", event, {"properties": [("type", 'VERT')]})
        if event == {"type": 'DEL', "value": 'PRESS'} else (operator, event, options)
        for operator, event, options in curve_items
    ]

    # Pick the connected geometry under the pointer, as in the default keymap.
    for name, operator in (("Mesh", "mesh.select_linked_pick"), ("UV Editor", "uv.select_linked_pick")):
        items = _keymap_items(keyconfig_data, name)
        items[:] = [item for item in items if not (
            item[1].get("type") == 'L'
            and not any(item[1].get(mod) for mod in ("shift", "ctrl", "alt", "oskey", "hyper", "key_modifier"))
        )]
        items.append((operator, {"type": 'L', "value": 'PRESS'}, {"properties": [("deselect", False)]}))

    # Shift+V is the only keyboard shortcut for vertex/edge slide.
    mesh_items = _keymap_items(keyconfig_data, "Mesh")
    # Mesh-only overrides; global framing and transform modal keys stay intact.
    mesh_items[:] = [item for item in mesh_items if not (
        item[1].get("type") in {'Y', 'A', 'DEL'}
        and not any(item[1].get(mod, False) for mod in ("ctrl", "shift", "alt", "oskey", "hyper"))
    )]
    mesh_items[:] = [item for item in mesh_items
                     if not (item[0] == "wm.tool_set_by_id" and item[2] and
                             dict(item[2].get("properties", ())).get("name") == "builtin.loop_cut")
                     and item[1] != {"type": 'R', "value": 'PRESS', "ctrl": True}]
    mesh_items.extend([
        ("mesh.xm_smart_delete", {"type": 'DEL', "value": 'PRESS'}, None),
        ("wm.tool_set_by_id", {"type": 'Y', "value": 'PRESS'},
         {"properties": [("name", "builtin.target_weld")]}),
        ("mesh.apply_all_transforms", {"type": 'A', "value": 'PRESS'}, None),
        ("wm.tool_set_by_id", {"type": 'R', "value": 'PRESS', "ctrl": True},
         {"properties": [("name", "builtin.loop_cut")]}),
    ])
    slide_ops = {"transform.vert_slide", "transform.edge_slide", "mesh.vert_edge_slide"}
    mesh_items[:] = [item for item in mesh_items if item[0] not in slide_ops]
    mesh_items.append(
        ("mesh.vert_edge_slide", {"type": 'V', "value": 'PRESS', "shift": True}, None),
    )

    modal_items = _keymap_items(keyconfig_data, "Transform Modal Map")
    modal_items[:] = [item for item in modal_items if item[0] != "VERT_EDGE_SLIDE"]
    modal_items.append(
        ("VERT_EDGE_SLIDE", {"type": 'V', "value": 'PRESS', "shift": True}, None),
    )


def load():
    from sys import platform
    from bl_keymap_utils.io import keyconfig_init_from_data

    prefs = bpy.context.preferences

    kc = bpy.context.window_manager.keyconfigs.new(IDNAME)
    params = industry_compatible.Params(
        use_mouse_emulate_3_button=prefs.inputs.use_mouse_emulate_3_button,
        use_annotate_tool=False,
    )
    keyconfig_data = industry_compatible.generate_keymaps(params)
    _add_xm_items(keyconfig_data, remember_last_tool=kc.preferences.remember_last_tool)

    if platform == "darwin":
        from bl_keymap_utils.platform_helpers import keyconfig_data_oskey_from_ctrl_for_macos
        keyconfig_data = keyconfig_data_oskey_from_ctrl_for_macos(keyconfig_data)

    keyconfig_init_from_data(kc, keyconfig_data)


if __name__ == "__main__":
    bpy.utils.register_class(Prefs)
    load()
