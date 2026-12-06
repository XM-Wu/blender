# SPDX-License-Identifier: GPL-2.0-or-later

import json

from bpy.props import EnumProperty, FloatProperty, IntProperty
from bpy.types import Operator, Panel


def selected_curves(context):
    return [fc for fc in context.selected_editable_fcurves or ()
            if not fc.lock and len(fc.keyframe_points)]


def key_times(fc):
    return [k.co.x for k in fc.keyframe_points]


def frame_range(context, curves):
    scene = context.scene
    if scene.use_preview_range:
        return scene.frame_preview_start, scene.frame_preview_end
    times = [t for fc in curves for t in key_times(fc)]
    return min(times), max(times)


def replace_times(fc, times, start, end, remove):
    # Evaluate every new point before modifying any handle or deleting a source key.
    points = {t: fc.evaluate(t) for t in times}
    if remove:
        for i in reversed(range(len(fc.keyframe_points))):
            key = fc.keyframe_points[i]
            if start <= key.co.x <= end and key.co.x not in points:
                fc.keyframe_points.remove(key, fast=True)
    existing = set(key_times(fc))
    for t, value in points.items():
        if t not in existing:
            fc.keyframe_points.insert(t, value, options={'FAST'})
    fc.update()


class POSE_OT_toolkit_reference_times(Operator):
    bl_idname = "pose.toolkit_reference_times"
    bl_label = "Bake to Active Bone Times"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'POSE' and context.active_pose_bone is not None

    def execute(self, context):
        from bpy_extras.anim_utils import animdata_get_channelbag_for_assigned_slot

        adt = context.object.animation_data
        bag = animdata_get_channelbag_for_assigned_slot(adt)
        if not bag or adt.use_tweak_mode:
            self.report({'WARNING'}, "Use an assigned Action outside NLA tweak mode")
            return {'CANCELLED'}
        reference = context.active_pose_bone.path_from_id()
        selected = [b.path_from_id() for b in context.selected_pose_bones if b != context.active_pose_bone]
        sources = [fc for fc in bag.fcurves if fc.data_path.startswith(reference) and fc.keyframe_points]
        targets = [fc for fc in bag.fcurves if not fc.lock and not fc.modifiers and fc.keyframe_points
                   and any(fc.data_path.startswith(prefix) for prefix in selected)]
        if not sources or not targets:
            self.report({'WARNING'}, "Select animated destination bones and an active animated reference")
            return {'CANCELLED'}
        lo, hi = frame_range(context, sources + targets)
        times = sorted({t for fc in sources for t in key_times(fc) if lo <= t <= hi})
        if not times:
            self.report({'WARNING'}, "No reference keys in the preview range")
            return {'CANCELLED'}
        for fc in targets:
            replace_times(fc, times, lo, hi, True)
        return {'FINISHED'}


class GraphTool:
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.area and context.area.type == 'GRAPH_EDITOR' and context.space_data.mode == 'FCURVES'


class GRAPH_OT_toolkit_times(GraphTool, Operator):
    bl_idname = "graph.toolkit_times"
    bl_label = "Key Timing"
    mode: EnumProperty(items=[(v, v.title(), "") for v in
                              ('COPY', 'COPY_TYPE', 'TINT', 'MERGE', 'INSERT', 'REPLACE', 'REFERENCE',
                               'SHARE_REFERENCE', 'INTERVAL', 'SHARE')])
    interval: IntProperty(name="Frame Interval", default=2, min=1)
    key_type: EnumProperty(items=[(k, k.title(), "") for k in
                                  ('KEYFRAME', 'BREAKDOWN', 'EXTREME', 'JITTER', 'MOVING_HOLD',
                                   'GENERATED')], default='BREAKDOWN')

    def invoke(self, context, event):
        if self.mode in {'COPY_TYPE', 'INTERVAL'}:
            return context.window_manager.invoke_props_dialog(self)
        return self.execute(context)

    def draw(self, context):
        self.layout.prop(self, "interval" if self.mode == 'INTERVAL' else "key_type")

    def execute(self, context):
        wm = context.window_manager
        curves = selected_curves(context)
        if not curves:
            self.report({'WARNING'}, "Select editable curve channels")
            return {'CANCELLED'}
        lo, hi = frame_range(context, curves)
        if self.mode in {'COPY', 'COPY_TYPE'}:
            times = sorted({k.co.x for fc in curves for k in fc.keyframe_points
                            if (k.select_control_point if self.mode == 'COPY' else k.type == self.key_type)
                            and lo <= k.co.x <= hi})
            if not times:
                self.report({'WARNING'}, "Select one or more keys to copy their times")
                return {'CANCELLED'}
            wm["_xb_anim_times"] = times
            wm["_xb_anim_key_type"] = self.key_type
            return {'FINISHED'}
        if self.mode in {'REFERENCE', 'SHARE_REFERENCE'}:
            ref = context.active_editable_fcurve
            if not ref:
                return {'CANCELLED'}
            curves = [fc for fc in curves if fc != ref]
            times = [t for t in key_times(ref) if lo <= t <= hi]
        elif self.mode == 'INTERVAL':
            times = [lo + i * self.interval for i in range(int((hi - lo) / self.interval) + 1)]
            if times[-1] < hi:
                times.append(hi)
        elif self.mode == 'SHARE':
            times = sorted({t for fc in curves for t in key_times(fc) if lo <= t <= hi})
        else:
            times = list(wm.get("_xb_anim_times", []))
            if self.mode == 'INSERT' and times:
                offset = context.scene.frame_current + context.scene.frame_subframe - times[0]
                times = [t + offset for t in times]
            if context.scene.use_preview_range:
                times = [t for t in times if lo <= t <= hi]
            elif times:
                lo, hi = min(times), max(times)
        if not times or not curves:
            self.report({'WARNING'}, "No matching times or destination curves")
            return {'CANCELLED'}
        if self.mode != 'TINT' and any(fc.modifiers for fc in curves):
            self.report({'WARNING'}, "Curve sampling requires unmodified destination curves")
            return {'CANCELLED'}
        for fc in curves:
            if self.mode == 'TINT':
                for k in fc.keyframe_points:
                    if k.co.x in times:
                        k.type = wm.get("_xb_anim_key_type", 'BREAKDOWN')
            else:
                replace_times(fc, times, lo, hi, self.mode in {'REPLACE', 'REFERENCE', 'INTERVAL'})
        context.area.tag_redraw()
        return {'FINISHED'}


def segment_slope(a, b):
    return (b.y - a.y) / (b.x - a.x) if b.x != a.x else 0.0


def set_handle(key, side, dx, slope):
    setattr(key, "handle_" + side + "_type", 'FREE')
    setattr(key, "handle_" + side, (key.co.x + dx, key.co.y + dx * slope))


class GRAPH_OT_toolkit_tangent(GraphTool, Operator):
    bl_idname = "graph.toolkit_tangent"
    bl_label = "Shape Tangents"
    mode: EnumProperty(items=[(v, v.title(), "") for v in ('SMART', 'POLISHED', 'FLOW', 'BOUNCE', 'CYCLE')])

    def execute(self, context):
        changed = False
        for fc in selected_curves(context):
            keys = fc.keyframe_points
            if len(keys) < 2:
                continue
            if self.mode == 'CYCLE':
                a, b = keys[0], keys[-1]
                slope = segment_slope(a.co, a.handle_right) if a.interpolation == 'BEZIER' else (
                    segment_slope(a.co, keys[1].co) if a.interpolation == 'LINEAR' else 0)
                keys[-2].interpolation = 'BEZIER'
                set_handle(b, "left", (keys[-2].co.x - b.co.x) / 3, slope)
                changed = True
            else:
                for i, key in enumerate(keys):
                    if not key.select_control_point:
                        continue
                    prev, nxt = keys[max(0, i - 1)], keys[min(len(keys) - 1, i + 1)]
                    left = segment_slope(prev.co, key.co) if i else segment_slope(key.co, nxt.co)
                    right = segment_slope(key.co, nxt.co) if i + 1 < len(keys) else left
                    if self.mode == 'SMART':
                        kind = 'VECTOR' if left * right > 0 and abs(left - right) < 1e-6 else 'AUTO_CLAMPED'
                        key.handle_left_type = key.handle_right_type = kind
                    else:
                        if self.mode == 'POLISHED':
                            slope = 2 * left * right / (left + right) if left * right > 0 else 0.0
                            left = right = slope
                        elif self.mode == 'FLOW':
                            left = right = segment_slope(prev.co, nxt.co)
                        if i:
                            set_handle(key, "left", (prev.co.x - key.co.x) / 3, left)
                        if i + 1 < len(keys):
                            set_handle(key, "right", (nxt.co.x - key.co.x) / 3, right)
                    if i:
                        prev.interpolation = 'BEZIER'
                    key.interpolation = 'BEZIER'
                    changed = True
            fc.update()
        if not changed:
            self.report({'WARNING'}, "Select curves with at least two keys and select keys to shape")
            return {'CANCELLED'}
        return {'FINISHED'}


class GRAPH_OT_toolkit_blend_handles(GraphTool, Operator):
    bl_idname = "graph.toolkit_blend_handles"
    bl_label = "Blend Tangents"
    style: EnumProperty(items=[(v, v.title(), "") for v in (
        'SMART', 'POLISHED', 'FLOW', 'BOUNCE', 'AUTO', 'SPLINE', 'CLAMPED', 'LINEAR', 'FLAT', 'PLATEAU')])
    factor: FloatProperty(name="Strength", subtype='FACTOR', min=0, max=1, default=0.5)
    side: EnumProperty(items=[('BOTH', "Both", ""), ('LEFT', "In", ""), ('RIGHT', "Out", "")])

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        from bpy import ops
        curves = selected_curves(context)
        original = [(fc, i, k.handle_left.copy(), k.handle_right.copy())
                    for fc in curves for i, k in enumerate(fc.keyframe_points)
                    if k.select_control_point and len(fc.keyframe_points) > 1]
        if not original:
            self.report({'WARNING'}, "Select keys on an editable curve")
            return {'CANCELLED'}
        if self.factor == 0:
            return {'FINISHED'}
        if self.style in {'SMART', 'POLISHED', 'FLOW', 'BOUNCE', 'SPLINE'}:
            mode = 'FLOW' if self.style == 'SPLINE' else self.style
            ops.graph.toolkit_tangent(mode=mode)
        else:
            for fc, i, _, _ in original:
                k = fc.keyframe_points[i]
                kind = {'AUTO': 'AUTO', 'CLAMPED': 'AUTO_CLAMPED', 'LINEAR': 'VECTOR',
                        'FLAT': 'AUTO', 'PLATEAU': 'AUTO_CLAMPED'}[self.style]
                k.handle_left_type = k.handle_right_type = kind
                k.interpolation = 'BEZIER'
                if i:
                    fc.keyframe_points[i - 1].interpolation = 'BEZIER'
            for fc in curves:
                fc.update()
        targets = [(fc.keyframe_points[i].handle_left.copy(), fc.keyframe_points[i].handle_right.copy())
                   for fc, i, _, _ in original]
        for (fc, i, left, right), (target_l, target_r) in zip(original, targets):
            keys = fc.keyframe_points
            k = keys[i]
            flat = self.style == 'FLAT' or (self.style == 'PLATEAU' and 0 < i < len(keys) - 1 and
                                            (k.co.y - keys[i - 1].co.y) * (keys[i + 1].co.y - k.co.y) <= 0)
            if flat:
                target_l.y = target_r.y = k.co.y
            k.handle_left_type = k.handle_right_type = 'FREE'
            k.handle_left = left.lerp(target_l, self.factor) if self.side != 'RIGHT' else left
            k.handle_right = right.lerp(target_r, self.factor) if self.side != 'LEFT' else right
        for fc in curves:
            fc.update()
        return {'FINISHED'}


class GRAPH_OT_toolkit_segments(GraphTool, Operator):
    bl_idname = "graph.toolkit_segments"
    bl_label = "Shape Curve Segments"
    mode: EnumProperty(items=[(v, v.title(), "") for v in ('STAGGER', 'STITCH', 'CONNECT')])
    step: FloatProperty(name="Frame Step", default=1.0)

    def execute(self, context):
        curves = selected_curves(context)
        changed = False
        for rank, fc in enumerate(curves):
            keys = fc.keyframe_points
            indices = [i for i, k in enumerate(keys) if k.select_control_point]
            if not indices:
                continue
            if self.mode == 'STAGGER':
                if not rank:
                    continue
                values = [(i, fc.evaluate(keys[i].co.x - rank * self.step)) for i in indices]
            else:
                values = []
                for pos, i in enumerate(indices):
                    if pos and indices[pos - 1] + 1 == i:
                        continue
                    if i == 0:
                        continue
                    last = i
                    while last + 1 < len(keys) and keys[last + 1].select_control_point:
                        last += 1
                    delta = keys[i - 1].co.y - keys[i].co.y
                    length = keys[last].co.x - keys[i].co.x
                    for j in range(i, last + 1):
                        x = (keys[j].co.x - keys[i].co.x) / length if length else 0.0
                        weight = 1 - x * x * (3 - 2 * x) if self.mode == 'STITCH' else 1.0
                        values.append((j, keys[j].co.y + delta * weight))
            for i, y in values:
                keys[i].co_ui = (keys[i].co.x, y)
                changed = True
            fc.update()
        if not changed:
            self.report({'WARNING'}, "Select keys on multiple channels for stagger, or a segment with a left neighbor")
            return {'CANCELLED'}
        return {'FINISHED'}


class GRAPH_OT_toolkit_master(GraphTool, Operator):
    bl_idname = "graph.toolkit_master"
    bl_label = "Master Spline"
    mode: EnumProperty(items=[('NEW', "Create Guide", ""), ('CAPTURE', "Capture", ""), ('APPLY', "Apply", "")])

    def execute(self, context):
        ref = context.active_editable_fcurve
        curves = selected_curves(context)
        if not ref or not ref.keyframe_points:
            self.report({'WARNING'}, "Make the guide curve active")
            return {'CANCELLED'}
        action = ref.id_data
        # Slot-specific storage prevents another character using this Action from consuming the edit.
        bag = next((bag for layer in action.layers for strip in layer.strips
                    for bag in strip.channelbags if ref in list(bag.fcurves)), None)
        if not bag:
            return {'CANCELLED'}
        storage = "_xb_anim_master_" + str(bag.slot_handle)
        guide = [ref.data_path, ref.array_index]
        if self.mode == 'NEW':
            obj = context.object
            adt = obj.animation_data if obj else None
            if not adt or adt.action != action or not adt.action_slot or adt.action_slot.handle != bag.slot_handle:
                self.report({'WARNING'}, "Activate the object that owns the selected Action slot")
                return {'CANCELLED'}
            if storage in action:
                self.report({'WARNING'}, "Apply the current guide before creating another")
                return {'CANCELLED'}
            targets = [fc for fc in curves if fc in list(bag.fcurves)]
            if not targets:
                return {'CANCELLED'}
            name = "Master Spline"
            n = 1
            while name in obj:
                n += 1
                name = "Master Spline " + str(n)
            obj[name] = 0.0
            path = '["' + name + '"]'
            master = action.fcurve_ensure_for_datablock(obj, data_path=path, group_name="Animation Guides")
            lo, hi = frame_range(context, targets)
            for t in sorted({lo, hi}):
                master.keyframe_points.insert(t, 0)
            master.update()
            ref, guide = master, [path, 0]
        if self.mode in {'CAPTURE', 'NEW'}:
            records = []
            for fc in curves:
                if fc == ref or fc not in list(bag.fcurves):
                    continue
                samples = [[k.co.x, k.co.y, ref.evaluate(k.co.x)] for k in fc.keyframe_points]
                records.append([fc.data_path, fc.array_index, samples])
            if not records:
                self.report({'WARNING'}, "Select a guide and destination curves in the same Action slot")
                return {'CANCELLED'}
            action[storage] = json.dumps([guide, records])
            return {'FINISHED'}
        saved = action.get(storage)
        if not saved:
            self.report({'WARNING'}, "Capture a guide and its destinations first")
            return {'CANCELLED'}
        original, records = json.loads(saved)
        if original != guide:
            ref = bag.fcurves.find(original[0], index=original[1])
            if not ref:
                self.report({'WARNING'}, "The captured guide no longer exists")
                return {'CANCELLED'}
        changes = []
        for path, index, samples in records:
            fc = bag.fcurves.find(path, index=index)
            if not fc or fc.lock or [(k.co.x, k.co.y) for k in fc.keyframe_points] != [
                    (t, y) for t, y, _ in samples]:
                self.report({'WARNING'}, "Destination changed; capture a new baseline")
                return {'CANCELLED'}
            changes.append((fc, [y + ref.evaluate(t) - old for t, y, old in samples]))
        for fc, values in changes:
            for key, value in zip(fc.keyframe_points, values):
                key.co_ui = (key.co.x, value)
            fc.update()
        del action[storage]
        return {'FINISHED'}


class GRAPH_PT_toolkit_refine(Panel):
    bl_space_type = 'GRAPH_EDITOR'
    bl_region_type = 'UI'
    bl_category = "Refine"
    bl_label = "Curve Refinement"

    @classmethod
    def poll(cls, context):
        return context.space_data.mode == 'FCURVES'

    def draw(self, context):
        layout = self.layout
        layout.operator_context = 'EXEC_REGION_WIN'
        layout.label(text="Key Times")
        for entries in ((("Copy Times", 'COPY'), ("Merge", 'MERGE'), ("Insert", 'INSERT')),
                        (("Replace", 'REPLACE'), ("Share Times", 'SHARE'))):
            row = layout.row(align=True)
            for label, mode in entries:
                row.operator("graph.toolkit_times", text=label).mode = mode
        row = layout.row(align=True)
        row.operator_context = 'INVOKE_REGION_WIN'
        row.operator("graph.toolkit_times", text="Copy by Type").mode = 'COPY_TYPE'
        row.operator("graph.toolkit_times", text="Tag at Times").mode = 'TINT'
        layout.label(text="Sampling")
        layout.operator("graph.toolkit_times", text="Bake to Active Curve Times").mode = 'REFERENCE'
        row = layout.row(align=True)
        row.operator("graph.toolkit_times", text="Share Active Times").mode = 'SHARE_REFERENCE'
        row.operator_context = 'INVOKE_REGION_WIN'
        row.operator("graph.toolkit_times", text="Bake Interval...").mode = 'INTERVAL'
        row = layout.row(align=True)
        op = row.operator("graph.decimate", text="Reduce Keys")
        op.mode, op.remove_error_margin = 'ERROR', 0.01
        row.operator("graph.bake_keys", text="Bake Each Frame")
        layout.label(text="Tangents")
        for entries in ((('Smart', 'SMART'), ('Polished', 'POLISHED'), ('Flow', 'FLOW')),
                        (('Bounce', 'BOUNCE'), ('Match Cycle', 'CYCLE'))):
            row = layout.row(align=True)
            for label, mode in entries:
                row.operator("graph.toolkit_tangent", text=label).mode = mode
        row = layout.row()
        row.operator_context = 'INVOKE_REGION_WIN'
        row.operator("graph.toolkit_blend_handles", text="Blend Tangents...")
        layout.operator_menu_enum("graph.handle_type", "type", text="Native Handle Types")
        layout.label(text="Spacing and Seams")
        layout.operator("graph.toolkit_segments", text="Stagger Channels").mode = 'STAGGER'
        row = layout.row(align=True)
        row.operator("graph.toolkit_segments", text="Connect Left").mode = 'CONNECT'
        row.operator("graph.toolkit_segments", text="Stitch Gap").mode = 'STITCH'
        layout.label(text="Master Spline")
        layout.operator("graph.toolkit_master", text="Create Guide Curve").mode = 'NEW'
        row = layout.row(align=True)
        for label, mode in (("Capture Guide", 'CAPTURE'), ("Apply Delta", 'APPLY')):
            row.operator("graph.toolkit_master", text=label).mode = mode


classes = (POSE_OT_toolkit_reference_times, GRAPH_OT_toolkit_times, GRAPH_OT_toolkit_tangent, GRAPH_OT_toolkit_segments,
           GRAPH_OT_toolkit_blend_handles, GRAPH_OT_toolkit_master, GRAPH_PT_toolkit_refine)
