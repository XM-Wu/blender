# SPDX-License-Identifier: GPL-2.0-or-later
"""XM linked-selection and seam shortcuts take priority over conflicting addon keys."""
import bpy
from pathlib import Path
from bl_operators.uv_tools import _sync_xm_seam_keymap, _restore_xm_addon_keys

preset=Path(__file__).resolve().parents[2]/'scripts/presets/keyconfig/XM_KeyMapping.py'
bpy.utils.keyconfig_set(str(preset))
configs=bpy.context.window_manager.keyconfigs
assert configs.active.name=='XM_KeyMapping'
pick_ops = [k.idname for k in configs.active.keymaps['Weight Paint'].keymap_items
            if k.active and k.type == 'LEFTMOUSE' and k.value == 'PRESS' and k.shift and k.alt
            and not (k.ctrl or k.oskey or k.hyper)]
assert pick_ops.index('paint.skin_pick_pose_influence') < pick_ops.index('view3d.select')
def tool_keys(map_name, tool):
    return [(k.type, k.ctrl, k.shift, k.alt) for k in configs.active.keymaps[map_name].keymap_items
            if k.active and k.idname == 'wm.tool_set_by_id' and k.properties.name == tool]

assert tool_keys("Mesh", "builtin.loop_cut") == [('R', True, False, False)]
assert tool_keys("3D View Tool: Retopology", "builtin.retopo_loops") == [('R', True, False, False)]
assert tool_keys("3D View Tool: Retopology", "builtin.retopo_knife") == [('K', False, False, False)]
assert tool_keys("3D View Tool: Retopology", "builtin.retopo_select") == [('Q', False, False, False)]
for toolmap in ("3D View Tool: Retopology", "3D View Tool: Retopology Patch"):
    assert tool_keys(toolmap, "builtin.retopo_tweak") == [('W', False, False, False)]
for mode in ("Object Mode", "Mesh"):
    assert ('W', False, False, False) in tool_keys(mode, "builtin.move")
from bl_ui.space_toolsystem_toolbar import _retopology_tools
select_group, tweak = _retopology_tools()[:2]
assert tuple(tool.idname for tool in select_group) == ("builtin.retopo_select", "builtin.retopo_select_box")
assert tweak.idname == "builtin.retopo_tweak"
assert tool_keys("Retopology", "builtin.retopo_select_box") == [('B', False, False, False)]
for mode in ("Retopology", "Weight Paint", "Sculpt"):
    space, = [k for k in configs.active.keymaps[mode].keymap_items if k.active and k.type == 'SPACE'
              and not (k.ctrl or k.shift or k.alt or k.oskey)]
    assert space.idname == "wm.call_panel" and space.properties.name == "VIEW3D_PT_held_brush_settings"
    assert space.properties.keep_open and space.properties.close_on_release and not space.repeat
for name in ("3D View Tool: Retopology", "3D View Tool: Retopology Patch", "Sculpt", "Weight Paint"):
    sizes = [k for k in configs.active.keymaps[name].keymap_items
             if k.active and k.type in {'LEFT_BRACKET','RIGHT_BRACKET'}
             and k.idname in {'retopology.strokes_radius','brush.scale_size','paint.weight_brush_scale_size'}]
    assert {k.type for k in sizes} == {'LEFT_BRACKET','RIGHT_BRACKET'} and all(k.repeat for k in sizes)
retopo = configs.active.keymaps["Retopology"].keymap_items
for key, tool in (('S', 'relax'), ('E', 'strokes'), ('R', 'patches')):
    matches = [k for k in retopo if k.active and k.type == key and k.value == 'PRESS'
               and k.key_modifier == 'NONE' and not any((k.ctrl, k.shift, k.alt, k.oskey, k.hyper, k.any))]
    assert len(matches) == 1 and matches[0].idname == 'wm.tool_set_by_id'
    assert matches[0].properties.name == 'builtin.retopo_' + tool
assert [(k.type,k.ctrl,k.shift,k.alt) for k in retopo if k.active and k.idname=="retopology.bevel"] == [
    ('B',True,False,False)]
assert tool_keys("Retopology", "builtin.retopo_select_paint") == [('C', False, False, False)]
assert {(k.type, k.shift, k.properties.deselect) for k in retopo if k.active and k.idname == 'retopology.select_linked_pick'} == {
    ('L', False, False), ('L', True, True)}
paint_keys = configs.active.keymaps["3D View Tool: Retopology"].keymap_items
assert {(k.type, k.ctrl) for k in paint_keys if k.active and k.idname == 'retopology.select_paint'} == {
    ('LEFTMOUSE', False), ('LEFTMOUSE', True)}
assert {(k.type, k.shift, k.properties.domain) for k in retopo
        if k.active and k.idname == 'retopology.select_mode' and not (k.ctrl or k.alt or k.oskey)} == {
    (key, extend, domain) for key, domain in (('ONE', 'VERT'), ('TWO', 'EDGE'), ('THREE', 'FACE'))
    for extend in (False, True)
}
assert [k.type for k in retopo if k.active and k.idname == 'retopology.select_path'
        and k.value == 'PRESS' and k.ctrl and k.shift and not (k.alt or k.oskey)] == ['LEFTMOUSE']
items = configs.active.keymaps["3D View Tool: Retopology"].keymap_items
assert {(k.type, k.shift, k.ctrl) for k in items if k.active and k.idname == 'retopology.contour_draw'} == {
    ('LEFTMOUSE', False, False), ('LEFTMOUSE', True, False), ('LEFTMOUSE', False, True)}
assert {(k.type, k.ctrl, k.properties.step) for k in items if k.active and k.idname == 'retopology.contour_count'} == {
    ('WHEELUPMOUSE', True, 1), ('WHEELDOWNMOUSE', True, -1)}
assert {(k.type, k.shift, k.properties.step) for k in items
        if k.idname == 'retopology.strokes_radius' and k.type in {'LEFT_BRACKET', 'RIGHT_BRACKET'}} == {
    (key, shift, step) for key, step in (('LEFT_BRACKET', -1), ('RIGHT_BRACKET', 1)) for shift in (False, True)
}
assert {k.type for k in items if k.idname == 'retopology.knife_finish'} == {'RIGHTMOUSE','RET','NUMPAD_ENTER'}
assert any(k.type == 'DEL' and k.idname == 'retopology.selection' and k.properties.action == 'DELETE' for k in items)
assert [k.type for k in items if k.active and k.idname == 'retopology.knife_cancel'] == ['ESC']
assert {(k.type, k.value, k.shift, k.ctrl) for k in items if k.active and k.idname == "retopology.select_loop"} == {
    ('LEFTMOUSE', 'DOUBLE_CLICK', False, False), ('LEFTMOUSE', 'DOUBLE_CLICK', True, False),
    ('LEFTMOUSE', 'DOUBLE_CLICK', False, True),
}


def deletes_hierarchy(config, key):
    items = config.keymaps["Outliner"].keymap_items
    item, = [i for i in items if i.idname == "outliner.delete" and i.type == key]
    return item.properties.hierarchy

assert deletes_hierarchy(configs.active, 'DEL')
assert not deletes_hierarchy(configs.active, 'BACK_SPACE')
def plain_l(km):
    return [k.idname for k in km.keymap_items if k.active and k.type == 'L' and k.value == 'PRESS'
            and k.key_modifier == 'NONE' and not any((k.ctrl, k.alt, k.shift, k.oskey, k.hyper, k.any))]

linked = {'Mesh': 'mesh.select_linked_pick', 'UV Editor': 'uv.select_linked_pick',
          'Object Mode': 'object.select_linked', 'Armature': 'armature.select_linked_pick',
          'Pose': 'pose.select_linked_pick', 'Curve': 'curve.select_linked_pick'}
for name, operator in linked.items():
    assert plain_l(configs.active.keymaps[name]) == [operator]
for filename in ("Industry_Compatible.py", "Blender.py"):
    bpy.utils.keyconfig_set(str(preset.with_name(filename)))
    assert not deletes_hierarchy(configs.active, 'DEL')
configs.active = configs.get("XM_KeyMapping")
keymap=configs.addon.keymaps.new(name='Mesh',space_type='EMPTY')
circle=keymap.keymap_items.new('mesh.select_circle_xray','C','PRESS')
shift=keymap.keymap_items.new('mesh.select_circle_xray','C','PRESS',shift=True)
box=keymap.keymap_items.new('mesh.select_box_xray','B','PRESS')
ctrl=keymap.keymap_items.new('mesh.select_circle_xray','C','PRESS',ctrl=True)
lasso = keymap.keymap_items.new('mesh.select_lasso_xray', 'L', 'PRESS')
lasso_shift = keymap.keymap_items.new('mesh.select_lasso_xray', 'L', 'PRESS', shift=True)
object_map = configs.addon.keymaps.new(name='Object Mode', space_type='EMPTY')
object_lasso = object_map.keymap_items.new('object.select_lasso_xray', 'L', 'PRESS')
zen = configs.addon.keymaps.new(name='Image Editor Tool: Uv, Zen UV Transform', space_type='IMAGE_EDITOR')
resize = zen.keymap_items.new('wm.context_set_enum', 'L', 'PRESS')
resize.properties.data_path = 'scene.zen_uv.ui.uv_tool.mode'
configs.update()
# Simulate a saved XM preference that moved Select Linked All from Ctrl-L to L.
legacy = next(k for k in configs.user.keymaps['Mesh'].keymap_items if k.idname == 'mesh.select_linked' and k.ctrl)
legacy.ctrl = False
configs.update()
_sync_xm_seam_keymap()
assert not circle.active and not shift.active and box.active and ctrl.active
assert not lasso.active and not object_lasso.active and not resize.active and lasso_shift.active
assert plain_l(configs.user.keymaps['Mesh']) == ['mesh.select_linked_pick']
assert any(k.idname == 'mesh.select_linked' and k.ctrl and k.type == 'L' for k in configs.user.keymaps['Mesh'].keymap_items)
configs.active=configs.default
_sync_xm_seam_keymap()
assert circle.active and shift.active and box.active and ctrl.active
assert lasso.active and object_lasso.active and resize.active
configs.active=configs.get('XM_KeyMapping')
_sync_xm_seam_keymap()
assert not circle.active
_restore_xm_addon_keys()
assert circle.active
print('PASS: XM linked selection, legacy Ctrl-L migration and scoped addon shortcut restoration')
