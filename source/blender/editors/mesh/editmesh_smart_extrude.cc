/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edmesh
 */

#include "MEM_guardedalloc.h"

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_set.hh"
#include "BLI_string_utf8.hh"

#include "BKE_context.hh"
#include "BKE_editmesh.hh"
#include "BKE_report.hh"
#include "BKE_unit.hh"

#include "BLT_translation.hh"
#include "ED_mesh.hh"
#include "ED_numinput.hh"
#include "ED_object.hh"
#include "ED_screen.hh"
#include "ED_view3d.hh"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface_types.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "mesh_intern.hh"
#include "tools/bmesh_boolean.hh"
#include "tools/bmesh_decimate.hh"
#include "tools/bmesh_intersect.hh"

namespace blender {

namespace {

struct SmartExtrudeData {
  BMBackup backup;
  float direction[3]; /* Object-space displacement per world-space unit. */
  float pixel_size;
  float distance;
  int last_mouse_x;
  int launch_event;
  NumInput num_input;
};

bool smart_extrude_direction(Object *ob, wmOperator *op, float r_direction[3])
{
#ifndef WITH_GMP
  BKE_report(op->reports, RPT_ERROR, "Smart Extrude requires the exact Boolean solver");
  return false;
#endif
  if (ed::object::shape_key_report_if_active_locked(ob, op->reports)) {
    return false;
  }
  BMesh *bm = BKE_editmesh_bmesh_get_for_write(ob);
  BM_mesh_normals_update(bm);
  BMIter iter;
  BMFace *face;
  zero_v3(r_direction);
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    if (BM_elem_flag_test(face, BM_ELEM_SELECT)) {
      madd_v3_v3fl(r_direction, face->no, BM_face_calc_area(face));
    }
  }
  float inverse[3][3];
  copy_m3_m4(inverse, ob->object_to_world().ptr());
  if (!invert_m3(inverse)) {
    BKE_report(op->reports, RPT_WARNING, "Object scale must be nonzero");
    return false;
  }
  mul_transposed_m3_v3(inverse, r_direction);
  if (normalize_v3(r_direction) == 0.0f) {
    BKE_report(op->reports, RPT_WARNING, "Select faces with a common extrusion direction");
    return false;
  }
  mul_m3_v3(inverse, r_direction);
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    if (BM_elem_flag_test(face, BM_ELEM_SELECT) && dot_v3v3(face->no, r_direction) <= 0) {
      BKE_report(op->reports, RPT_WARNING, "Selected faces must face the extrusion direction");
      return false;
    }
    /* Omitting hidden faces would open the Boolean operand. */
    if (BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
      BKE_report(op->reports, RPT_WARNING, "Reveal hidden faces before using Smart Extrude");
      return false;
    }
  }
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!BM_edge_is_wire(edge) && !BM_edge_is_contiguous(edge)) {
      BKE_report(op->reports,
                 RPT_WARNING,
                 "Smart Extrude requires closed, consistently oriented surfaces");
      return false;
    }
  }
  return true;
}

/* Sweep a detached copy of the selected surface. Sharing the base vertices with the
 * target would make the two solids non-manifold before the intersection is computed. */
void smart_extrude_apply(Object *ob, const float direction[3], const float distance)
{
  BMEditMesh *em = BKE_editmesh_from_object(ob);
  BMesh *bm = BKE_editmesh_bmesh_get_for_write(ob);
  Set<BMFace *> original_faces;
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    original_faces.add_new(face);
  }

  BMOperator duplicate, extrude;
  BMO_op_initf(bm, &duplicate, BMO_FLAG_DEFAULTS, "duplicate geom=%hf", BM_ELEM_SELECT);
  BMO_op_exec(bm, &duplicate);
  BMO_op_initf(
      bm, &extrude, BMO_FLAG_DEFAULTS, "extrude_face_region geom=%S", &duplicate, "geom.out");
  BMO_op_exec(bm, &extrude);
  BMOIter slot_iter;
  BMVert *vert;
  BMO_ITER (vert, &slot_iter, extrude.slots_out, "geom.out", BM_VERT) {
    madd_v3_v3fl(vert->co, direction, distance);
  }
  EDBM_flag_disable_all(bm, BM_ELEM_SELECT);
  BMO_slot_buffer_hflag_enable(bm, extrude.slots_out, "geom.out", BM_FACE, BM_ELEM_SELECT, true);
  BMO_op_finish(bm, &extrude);
  BMO_op_finish(bm, &duplicate);

  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    const bool swept = !original_faces.contains(face);
    BM_elem_flag_set(face, BM_ELEM_TAG, swept);
    if (swept && distance < 0) {
      BM_face_normal_flip(bm, face);
    }
  }
  BM_mesh_normals_update(bm);
  BKE_editmesh_looptris_calc(em, bm);
  auto operand = [](BMFace *f, void *) { return BM_elem_flag_test(f, BM_ELEM_TAG) ? 1 : 0; };
  BM_mesh_boolean(bm,
                  em->looptris,
                  operand,
                  nullptr,
                  2,
                  true,
                  true,
                  false,
                  distance > 0 ? BMESH_ISECT_BOOLEAN_UNION : BMESH_ISECT_BOOLEAN_DIFFERENCE);

  /* Join a coplanar wall back to the surface it extends. The solver copies the
   * face tag to split polygons, so existing coplanar subdivisions stay intact. */
  BM_mesh_normals_update(bm);
  Vector<BMEdge *> joins;
  Set<BMVert *> join_verts;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!BM_edge_is_contiguous(edge)) {
      continue;
    }
    BMFace *a = edge->l->f, *b = edge->l->radial_next->f;
    if (BM_elem_flag_test(a, BM_ELEM_TAG) != BM_elem_flag_test(b, BM_ELEM_TAG) &&
        !BM_elem_flag_test(a, BM_ELEM_SELECT) && !BM_elem_flag_test(b, BM_ELEM_SELECT) &&
        dot_v3v3(a->no, b->no) > 0.9999995f)
    {
      joins.append(edge);
      join_verts.add(edge->v1);
      join_verts.add(edge->v2);
    }
  }
  if (!joins.is_empty()) {
    Vector<BMVert *> verts(join_verts.begin(), join_verts.end());
    BM_mesh_decimate_dissolve_ex(bm,
                                 0.001f,
                                 false,
                                 BMO_DELIM_SEAM | BMO_DELIM_SHARP | BMO_DELIM_MATERIAL |
                                     BMO_DELIM_UV,
                                 verts.data(),
                                 verts.size(),
                                 joins.data(),
                                 joins.size(),
                                 0);
  }

  /* The solver copies cap selection to its surviving fragments. Rebuild vertex and
   * edge selection as well, including when a through-cut consumes the whole cap. */
  Vector<BMFace *> caps;
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    if (BM_elem_flag_test(face, BM_ELEM_SELECT)) {
      caps.append(face);
    }
  }
  EDBM_flag_disable_all(bm, BM_ELEM_SELECT);
  for (BMFace *cap : caps) {
    BM_face_select_set(bm, cap, true);
  }
  bm->act_face = caps.is_empty() ? nullptr : caps.first();

  EDBMUpdate_Params params{};
  params.calc_looptris = true;
  params.calc_normals = true;
  params.is_destructive = true;
  EDBM_update(id_cast<Mesh *>(ob->data), &params);
}

wmOperatorStatus smart_extrude_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_edit_object(C);
  float direction[3];
  const float distance = RNA_float_get(op->ptr, "distance");
  if (distance == 0 || !smart_extrude_direction(ob, op, direction)) {
    return OPERATOR_CANCELLED;
  }
  smart_extrude_apply(ob, direction, distance);
  return OPERATOR_FINISHED;
}

void smart_extrude_exit(bContext *C, wmOperator *op, bool cancel)
{
  SmartExtrudeData *data = static_cast<SmartExtrudeData *>(op->customdata);
  if (cancel) {
    Object *ob = CTX_data_edit_object(C);
    EDBM_redo_state_restore_and_free(
        &data->backup, BKE_editmesh_from_object(ob), BKE_editmesh_bmesh_get_for_write(ob), true);
    EDBMUpdate_Params params{};
    params.is_destructive = true;
    EDBM_update(id_cast<Mesh *>(ob->data), &params);
  }
  else {
    EDBM_redo_state_free(&data->backup);
  }
  ED_workspace_status_text(C, nullptr);
  MEM_delete(data);
  op->customdata = nullptr;
}

void smart_extrude_status(bContext *C, float distance)
{
  char status[UI_MAX_DRAW_STR];
  SNPRINTF_UTF8(status,
                IFACE_("Smart Extrude: %.4f  |  Drag right to add, left to cut  |  Enter: Confirm "
                       " Esc: Cancel"),
                distance);
  ED_workspace_status_text(C, status);
}

wmOperatorStatus smart_extrude_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  Object *ob = CTX_data_edit_object(C);
  float direction[3];
  if (!smart_extrude_direction(ob, op, direction)) {
    return OPERATOR_CANCELLED;
  }
  SmartExtrudeData *data = MEM_new<SmartExtrudeData>(__func__);
  op->customdata = data;
  copy_v3_v3(data->direction, direction);
  BMesh *bm = BKE_editmesh_bmesh_get_for_write(ob);
  data->backup = EDBM_redo_state_store(bm);
  data->launch_event = WM_userdef_event_type_from_keymap_type(event->type);
  data->last_mouse_x = event->xy[0];
  data->distance = 0;
  RNA_float_set(op->ptr, "distance", 0.0f);
  float center[3];
  BM_face_calc_center_median(BM_mesh_active_face_get(bm, true, true), center);
  mul_m4_v3(ob->object_to_world().ptr(), center);
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  data->pixel_size = rv3d ? ED_view3d_pixel_size(rv3d, center) : 0.01f;
  initNumInput(&data->num_input);
  data->num_input.unit_sys = CTX_data_scene(C)->unit.system;
  data->num_input.unit_type[0] = B_UNIT_LENGTH;
  smart_extrude_status(C, 0);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

wmOperatorStatus smart_extrude_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  SmartExtrudeData *data = static_cast<SmartExtrudeData *>(op->customdata);
  if (ELEM(event->type, EVT_ESCKEY, RIGHTMOUSE)) {
    smart_extrude_exit(C, op, true);
    return OPERATOR_CANCELLED;
  }
  if ((ELEM(event->type, LEFTMOUSE, EVT_RETKEY, EVT_PADENTER) && event->val == KM_PRESS) ||
      (event->type == data->launch_event && event->val == KM_RELEASE &&
       RNA_boolean_get(op->ptr, "release_confirm")))
  {
    const bool cancel = data->distance == 0;
    smart_extrude_exit(C, op, cancel);
    return cancel ? OPERATOR_CANCELLED : OPERATOR_FINISHED;
  }
  float distance = data->distance;
  if (event->val == KM_PRESS && handleNumInput(C, &data->num_input, event)) {
    applyNumInput(&data->num_input, &distance);
  }
  else if (event->type == MOUSEMOVE) {
    if (!hasNumInput(&data->num_input)) {
      const float precision = (event->modifier & KM_SHIFT) ? 0.1f : 1.0f;
      distance += (event->xy[0] - data->last_mouse_x) * data->pixel_size * precision;
    }
    data->last_mouse_x = event->xy[0];
  }
  if (distance != data->distance) {
    Object *ob = CTX_data_edit_object(C);
    EDBM_redo_state_restore(
        &data->backup, BKE_editmesh_from_object(ob), BKE_editmesh_bmesh_get_for_write(ob), true);
    if (distance != 0) {
      smart_extrude_apply(ob, data->direction, distance);
    }
    else {
      EDBMUpdate_Params params{};
      params.is_destructive = true;
      EDBM_update(id_cast<Mesh *>(ob->data), &params);
    }
    data->distance = distance;
    RNA_float_set(op->ptr, "distance", distance);
    smart_extrude_status(C, distance);
  }
  return OPERATOR_RUNNING_MODAL;
}

}  // namespace

void MESH_OT_smart_extrude(wmOperatorType *ot)
{
  ot->name = "Smart Extrude";
  ot->idname = "MESH_OT_smart_extrude";
  ot->description =
      "Sweep selected faces of a solid, merging outward intersections or cutting inward";
  ot->exec = smart_extrude_exec;
  ot->invoke = smart_extrude_invoke;
  ot->modal = smart_extrude_modal;
  ot->cancel = [](bContext *C, wmOperator *op) { smart_extrude_exit(C, op, true); };
  ot->poll = ED_operator_editmesh;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_BLOCKING | OPTYPE_GRAB_CURSOR_XY;
  RNA_def_float_distance(ot->srna,
                         "distance",
                         0,
                         -FLT_MAX,
                         FLT_MAX,
                         "Distance",
                         "Positive adds material, negative removes it",
                         -10,
                         10);
  PropertyRNA *prop = RNA_def_boolean(
      ot->srna, "release_confirm", false, "Confirm on Release", "");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
}

}  // namespace blender
