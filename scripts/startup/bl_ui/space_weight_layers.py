# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

from bpy.types import Header, Menu, Panel, UIList
from bl_operators.skin_layers_tools import can_paste_weights
from bl_operators.skin_layers import active_topology_error, current_layer, layer_key, rig_modifier, subtree, used_channels
from bl_operators.skin_layers_storage import deform_bone_names, weight_rigs


def draw_source(layout, obj):
    layered = "_skin_source" in obj or "_skin_deform_source" in obj
    other = "_paint_other_groups" in obj
    row = layout.row()
    row.operator_context = 'INVOKE_DEFAULT'
    modes = row.row(align=True)
    modes.enabled = not other
    modes.operator("paint.skin_source", text="Native", depress=not layered).layered = False
    modes.operator("paint.skin_source", text="Skin Tools", depress=layered).layered = True
    row.operator("paint.skin_toggle_other_groups", text="Non-Bone Groups", depress=other, icon='GROUP_VERTEX')


def draw_topology_recovery(layout):
    layout.operator_context = 'INVOKE_DEFAULT'
    layout.operator("paint.skin_rebuild_layers", text="Clear Layers and Rebuild from Native Weights", icon='FILE_REFRESH')
    props = layout.operator("paint.skin_import_layers", text="Import Layers from File…", icon='IMPORT')
    props.mode = 'closestPoint'
    props.replace_existing = True


class WEIGHT_LAYERS_MT_recover_topology(Menu):
    bl_label = "Mesh Topology Changed"

    def draw(self, _context):
        draw_topology_recovery(self.layout)


class WEIGHT_LAYERS_HT_header(Header):
    bl_space_type = 'WEIGHT_LAYERS'

    def draw(self, context):
        self.layout.template_header()
        self.layout.label(text="Weight Layers")


class WEIGHT_LAYERS_UL_bones(UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        obj = context.active_object
        group = obj.vertex_groups.get(item.name)
        used = used_channels(obj, current_layer(obj.skin_layers))
        icon = 'BONE_INFLUENCED' if group and group.skin_channel in used else 'BONE_DATA'
        row = layout.row(align=True)
        row.operator("paint.skin_influence", text=item.name, icon=icon, emboss=False).bone = item.name
        muted = group and str(group.skin_channel) in obj.get("_skin_muted", {})
        row.operator("paint.skin_toggle_influence", text="", icon='MUTE_IPO_ON' if muted else 'MUTE_IPO_OFF',
                     emboss=False).bone = item.name

    def filter_items(self, context, data, propname):
        obj = context.active_object
        state = obj.skin_layers
        search = state.search.casefold()
        used = used_channels(obj, current_layer(state)) if state.only_influenced else set()
        names = {g.name for g in obj.vertex_groups if g.skin_channel in used}
        return [self.bitflag_filter_item if bone.use_deform and search in bone.name.casefold()
                and (not state.only_influenced or bone.name in names) else 0
                for bone in data.bones], []


class VIEW3D_PT_weight_paint_rig(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Weight Paint"
    bl_label = "Rig"

    @classmethod
    def poll(cls, context):
        return context.mode == 'PAINT_WEIGHT'

    def draw(self, context):
        layout = self.layout
        mod = rig_modifier(context.active_object)
        if not mod:
            layout.label(text="Requires one Armature modifier", icon='INFO')
            return
        from xbone_rigging import draw_rig_visibility
        draw_rig_visibility(layout, mod.object)
        layout.operator("paint.skin_front", depress=mod.object.show_in_front, icon='BONE_DATA')
        layout.operator("paint.skin_rest_pose", icon='LOOP_BACK')


class WEIGHT_LAYERS_MT_move(Menu):
    bl_label = "Move Layer to Group"

    def draw(self, context):
        state = context.active_object.skin_layers
        layer = current_layer(state)
        picked = [item for item in state.layers if item.selected] if layer.selected else [layer]
        excluded = {node.key for item in picked for node in subtree(state, item)}
        parents = {item.parent_key for item in picked}
        if len(parents) == 1:
            excluded.update(parents)
        if parents != {""}:
            self.layout.operator("paint.skin_reparent", text="Root").parent_key = ""
        for item in state.layers:
            if item.key not in excluded:
                icon = 'FILE_FOLDER' if item.is_group else 'MOD_VERTEX_WEIGHT'
                self.layout.operator("paint.skin_reparent", text=item.name, icon=icon).parent_key = item.key


class WEIGHT_LAYERS_PT_layers(Panel):
    bl_space_type = 'WEIGHT_LAYERS'
    bl_region_type = 'WINDOW'
    bl_label = "Skin Layers"
    bl_options = {'HIDE_HEADER'}

    def draw(self, context):
        layout = self.layout
        title = layout.row(align=True)
        title.prop(context.area, "ui_type", text="", icon_only=True)
        obj = context.active_object
        if not obj or obj.type != 'MESH':
            title.label(text="Select a mesh to paint.", icon='MESH_DATA')
            return
        draw_source(title, obj)
        if error := active_topology_error(obj):
            warning = layout.row()
            warning.alert = True
            warning.label(text=error, icon='ERROR')
            if obj.mode == 'EDIT':
                layout.operator("object.mode_set", text="Finish Mesh Edit to Recover Layers").mode = 'OBJECT'
            draw_topology_recovery(layout.column(align=True))
            return
        if context.mode == 'OBJECT':
            layout.operator("object.mode_set", text="Enter Weight Paint", icon='WPAINT_HLT').mode = 'WEIGHT_PAINT'


class WeightLayersMeshPanel:
    bl_space_type = 'WEIGHT_LAYERS'
    bl_region_type = 'WINDOW'

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == 'MESH'

    def editing_layout(self, context):
        layout = self.layout.column()
        layout.enabled = not active_topology_error(context.active_object)
        return layout


class WEIGHT_LAYERS_UL_groups(UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        layout.prop(item, "name", text="", emboss=False, icon='GROUP_VERTEX')
        layout.prop(item, "lock_weight", text="", emboss=False,
                    icon='LOCKED' if item.lock_weight else 'UNLOCKED')

    def filter_items(self, context, data, propname):
        from bpy.types import UI_UL_list
        groups = data.vertex_groups
        bones = deform_bone_names(data)
        other = "_paint_other_groups" in data
        flags = UI_UL_list.filter_items_by_name(self.filter_name, self.bitflag_filter_item, groups,
                                                reverse=self.use_filter_invert)
        if not flags:
            flags = [self.bitflag_filter_item] * len(groups)
        for i, group in enumerate(groups):
            if (group.name not in bones) != other:
                flags[i] = 0
        order = UI_UL_list.sort_items_by_name(groups, "name") if self.use_filter_sort_alpha else []
        return flags, order


class WEIGHT_LAYERS_UL_native_bones(UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        row = layout.row(align=True)
        row.active = item.use_deform
        group = context.active_object.vertex_groups.get(item.name)
        row.label(text=item.name, icon='BONE_INFLUENCED' if group and item.use_deform else 'BONE_DATA')
        if not item.use_deform:
            row.label(text="Non-Deforming")


class WeightLayersGroupsPanel(WeightLayersMeshPanel):
    bl_order = 10

    def draw(self, context):
        obj = context.active_object
        other = "_paint_other_groups" in obj
        row = self.layout.row()
        row.template_list("WEIGHT_LAYERS_UL_groups", "other" if other else "bone",
                          obj, "vertex_groups", obj.skin_layers, "paint_group_index", rows=4)
        if other:
            row.column(align=True).operator("paint.add_other_weight_group", text="", icon='ADD')


class WEIGHT_LAYERS_PT_native_groups(WeightLayersGroupsPanel, Panel):
    bl_label = "Bone Vertex Groups"

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return super().poll(context) and "_skin_source" not in obj and "_paint_other_groups" not in obj


class WEIGHT_LAYERS_PT_other_groups(WeightLayersGroupsPanel, Panel):
    bl_label = "Non-Bone Vertex Groups"

    @classmethod
    def poll(cls, context):
        return super().poll(context) and "_paint_other_groups" in context.active_object


class WEIGHT_LAYERS_PT_native_bones(WeightLayersMeshPanel, Panel):
    bl_label = "Bones"
    bl_order = 20

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return super().poll(context) and "_skin_source" not in obj and "_paint_other_groups" not in obj

    def draw(self, context):
        rigs = weight_rigs(context.active_object)
        if not rigs:
            self.layout.label(text="No bound armature", icon='INFO')
        for rig in rigs:
            if len(rigs) > 1:
                self.layout.label(text=rig.name, icon='ARMATURE_DATA')
            self.layout.template_list("WEIGHT_LAYERS_UL_native_bones", str(rig.session_uid),
                                      rig.data, "bones", rig.skin_layers, "native_bone_index", rows=5)


class WEIGHT_LAYERS_PT_stack(WeightLayersMeshPanel, Panel):
    bl_label = "Skin Layers"
    bl_order = 10

    @classmethod
    def poll(cls, context):
        return super().poll(context) and "_skin_source" in context.active_object

    def draw(self, context):
        tools = self.editing_layout(context)
        obj = context.active_object
        if not rig_modifier(obj):
            tools.label(text="Requires one Armature modifier", icon='INFO')
            return
        files = tools.row(align=True)
        files.operator("paint.skin_import_layers", text="Import Layers", icon='IMPORT')
        files.operator("paint.skin_export_layers", text="Export Layers", icon='EXPORT')
        state = obj.skin_layers
        if not state.prefix:
            return
        layer = current_layer(state)
        row = tools.row()
        row.template_skin_layer_tree()
        ops = row.column(align=True)
        for action, icon in [('ADD', 'ADD'), ('DELETE', 'REMOVE'), ('DUPLICATE', 'DUPLICATE'),
                             ('UP', 'TRIA_UP'), ('DOWN', 'TRIA_DOWN')]:
            ops.operator("paint.skin_layer_edit", text="", icon=icon).action = action
        row = tools.row(align=True)
        row.operator("paint.skin_layer_edit", text="New Group", icon='FILE_FOLDER').action = 'GROUP'
        row.operator("paint.skin_layer_edit", text="Add Child").action = 'CHILD'
        row.operator("paint.skin_layer_edit", text="Merge Down").action = 'MERGE'
        if len(state.layers) > 1:
            row.menu("WEIGHT_LAYERS_MT_move", text="", icon='FILE_PARENT')
        if layer:
            tools.prop(layer, "opacity", slider=True)


class WeightLayersActiveLayerPanel(WeightLayersMeshPanel):
    @classmethod
    def poll(cls, context):
        if not super().poll(context):
            return False
        obj = context.active_object
        return ("_skin_source" in obj and rig_modifier(obj) is not None and
                bool(obj.skin_layers.prefix) and current_layer(obj.skin_layers) is not None)


class WEIGHT_LAYERS_PT_influences(WeightLayersActiveLayerPanel, Panel):
    bl_label = "Bone Influences"
    bl_order = 20

    def draw(self, context):
        tools = self.editing_layout(context)
        obj = context.active_object
        mod = rig_modifier(obj)
        state = obj.skin_layers
        layer = current_layer(state)
        if layer.is_group:
            tools.label(text="Group Mask", icon='MOD_MASK')
        else:
            tools.row(align=True).prop(state, "target", expand=True)
        row = tools.row(align=True)
        row.prop(state, "search", text="", icon='VIEWZOOM')
        row.prop(state, "only_influenced", text="Influenced Only", toggle=True)
        tools.template_list("WEIGHT_LAYERS_UL_bones", "", mod.object.data, "bones", state, "bone_index", rows=5)
        if not layer.is_group:
            row = tools.row(align=True)
            for action, label, icon in (('COPY', "Copy", 'COPYDOWN'), ('PASTE', "Paste", 'PASTEDOWN'),
                                        ('DELETE', "Delete Weights", 'TRASH')):
                button = row.row(align=True)
                button.enabled = (can_paste_weights(obj) if action == 'PASTE' else
                                  layer_key(state, layer) + "_" + str(state.influence) in obj.data.attributes)
                button.operator("paint.skin_bone_weights", text=label, icon=icon).action = action


class WEIGHT_LAYERS_PT_operations(WeightLayersActiveLayerPanel, Panel):
    bl_label = "Layer Operations"
    bl_options = {'DEFAULT_CLOSED'}
    bl_order = 50

    def draw(self, context):
        layer = current_layer(context.active_object.skin_layers)
        layout = self.editing_layout(context)
        if not layer.is_group:
            layout.label(text="Assign Weights to Nearest Bone")
            row = layout.row(align=True)
            row.operator("paint.skin_closest", text="All Deform Bones").scope = 'ALL'
            row.operator("paint.skin_closest", text="Selected Bones Only").scope = 'SELECTED'
            layout.separator()
        layout.operator("paint.skin_bake", icon='GROUP_VERTEX')


class WEIGHT_LAYERS_PT_display(WeightLayersMeshPanel, Panel):
    bl_label = "Weight Display"
    bl_options = {'DEFAULT_CLOSED'}
    bl_order = 40

    def draw(self, context):
        display = self.editing_layout(context)
        obj = context.active_object
        state = obj.skin_layers
        layered = "_skin_source" in obj and state.prefix and rig_modifier(obj) is not None
        if layered:
            display.prop(state, "display", text="Preview")
            display.prop(state, "use_active_weight_ramp")
            display.prop(state, "show_vertex_weights")
        view = context.preferences.view
        display.prop(view, "use_weight_color_range", text="Custom Gradient")
        ramp = display.column()
        ramp.active = view.use_weight_color_range
        ramp.template_color_ramp(view, "weight_color_range", expand=True)
        if layered and not state.use_active_weight_ramp:
            display.operator_menu_enum("paint.skin_preview_preset", "preset", text="Presets")
            display.prop(state, "preview_exponent", slider=True)
            display.prop(state, "preview_white", slider=True)


class WEIGHT_LAYERS_PT_shared_tools(WeightLayersMeshPanel, Panel):
    bl_label = "Shared Tools"
    bl_order = 30

    def draw(self, context):
        tools = self.editing_layout(context)
        state = context.active_object.skin_layers
        row = tools.row(align=True)
        row.operator("paint.skin_map_from_object", text="Map Weights from Object", icon='EYEDROPPER')
        row.operator("paint.skin_mirror", text="Mirror", icon='MOD_MIRROR')
        tools.separator()
        row = tools.row(align=True)
        row.operator("paint.skin_box_fill", icon='SELECT_SET')
        row.operator("paint.skin_flood", text="Flood Selection", icon='BRUSH_DATA')
        tools.prop(state, "box_depth")
        tools.separator()
        row = tools.row(align=True)
        for mode, label in (('BLUR', "Blur Edges"), ('GROW', "Grow Weights"), ('SHRINK', "Shrink Weights")):
            row.operator("paint.skin_weight_edge", text=label).mode = mode
        tools.separator()
        row = tools.row(align=True)
        row.operator("paint.skin_pick", text="Sample Weight", icon='EYEDROPPER').sample_weight = True
        other = "_paint_other_groups" in context.active_object
        row.operator("paint.skin_pick", text="Pick Group" if other else "Pick Bone",
                     icon='GROUP_VERTEX' if other else 'BONE_DATA').sample_weight = False


class WEIGHT_LAYERS_PT_conversion(WeightLayersMeshPanel, Panel):
    bl_label = "Conversion"
    bl_order = 60

    @classmethod
    def poll(cls, context):
        return (super().poll(context) and "_skin_source" not in context.active_object
                and "_paint_other_groups" not in context.active_object)

    def draw(self, _context):
        self.layout.operator("paint.skin_convert_native", icon='MOD_VERTEX_WEIGHT')


classes = (
    WEIGHT_LAYERS_HT_header,
    WEIGHT_LAYERS_UL_bones,
    WEIGHT_LAYERS_MT_move,
    WEIGHT_LAYERS_MT_recover_topology,
    VIEW3D_PT_weight_paint_rig,
    WEIGHT_LAYERS_PT_layers,
    WEIGHT_LAYERS_UL_groups,
    WEIGHT_LAYERS_UL_native_bones,
    WEIGHT_LAYERS_PT_native_groups,
    WEIGHT_LAYERS_PT_other_groups,
    WEIGHT_LAYERS_PT_native_bones,
    WEIGHT_LAYERS_PT_stack,
    WEIGHT_LAYERS_PT_influences,
    WEIGHT_LAYERS_PT_shared_tools,
    WEIGHT_LAYERS_PT_display,
    WEIGHT_LAYERS_PT_operations,
    WEIGHT_LAYERS_PT_conversion,
)
