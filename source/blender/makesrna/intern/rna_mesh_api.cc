/* SPDX-FileCopyrightText: 2009 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup RNA
 */

#include <cstdlib>

#include "RNA_define.hh"

#include "DNA_customdata_types.h"

#include "BLI_math_base_c.hh"

#include "rna_internal.hh" /* own include */

#ifdef RNA_RUNTIME

#  include "DNA_mesh_types.h"

#  include "BLI_math_matrix.hh"

#  include "BKE_anim_data.hh"
#  include "BKE_attribute.hh"
#  include "BKE_customdata.hh"
#  include "BKE_geometry_compare.hh"
#  include "BKE_mesh.h"
#  include "BKE_mesh.hh"
#  include "BKE_mesh_mapping.hh"
#  include "BKE_mesh_runtime.hh"
#  include "BKE_mesh_tangent.hh"
#  include "BKE_report.hh"

#  include "ED_mesh.hh"
#  include "ED_mesh_select_loop.hh"
#  include "ED_uvedit.hh"

#  include "DEG_depsgraph.hh"

#  include "WM_api.hh"

namespace blender {

static bool rna_Mesh_retopology_select_loop(
    Mesh *mesh, int edge_index, int selectmode, bool extend, bool deselect)
{
  return ED_mesh_select_loop(*mesh, edge_index, selectmode, extend, deselect);
}

/* Project each point once; hit testing is also used by the live pen cursor. */
static void rna_Mesh_retopology_pick(Mesh *mesh,
                                     const float matrix[16],
                                     int width,
                                     int height,
                                     float x,
                                     float y,
                                     bool boundary,
                                     int exclude_vertex,
                                     bool exclude_selected,
                                     float vertex_radius,
                                     int *vertex,
                                     int *edge,
                                     float *factor)
{
  const float4x4 transform(matrix);
  const Span<float3> positions = mesh->vert_positions();
  Array<float3> screen(positions.size());
  const auto attributes = mesh->attributes();
  const auto hidden_verts = attributes.lookup<bool>(".hide_vert");
  const auto hidden_edges = attributes.lookup<bool>(".hide_edge");
  const auto selected = exclude_selected ? attributes.lookup<bool>(".select_vert") :
                                           bke::AttributeReader<bool>{};
  float best_vert = vertex_radius * vertex_radius, best_edge = 144.0f;
  float vertex_z = FLT_MAX, edge_z = FLT_MAX;
  *vertex = *edge = -1;
  *factor = 0;
  for (const int i : positions.index_range()) {
    const float4 clip = transform * float4(positions[i], 1.0f);
    if (clip.w <= 0 || i == exclude_vertex || (selected && selected.varray[i]) ||
        (hidden_verts && hidden_verts.varray[i]))
    {
      screen[i] = float3(0, 0, FLT_MAX);
      continue;
    }
    const float3 p((clip.x / clip.w + 1) * (0.5f * width) - x,
                   (clip.y / clip.w + 1) * (0.5f * height) - y,
                   clip.z / clip.w);
    screen[i] = p;
    const float d = p.x * p.x + p.y * p.y;
    if (d < best_vert || (d == best_vert && p.z < vertex_z)) {
      *vertex = i;
      best_vert = d;
      vertex_z = p.z;
    }
  }
  const Span<int2> edges = mesh->edges();
  for (const int i : edges.index_range()) {
    const float3 a = screen[edges[i][0]], b = screen[edges[i][1]];
    if (a.z == FLT_MAX || b.z == FLT_MAX || (a.x > 12 && b.x > 12) ||
        (a.x < -12 && b.x < -12) || (a.y > 12 && b.y > 12) || (a.y < -12 && b.y < -12))
    {
      continue;
    }
    const float2 direction = b.xy() - a.xy();
    const float len_sq = math::length_squared(direction);
    if (len_sq < 1e-8f) {
      continue;
    }
    const float t = std::clamp(-math::dot(a.xy(), direction) / len_sq, 0.0f, 1.0f);
    const float d = math::length_squared(a.xy() + t * direction);
    const float z = a.z + t * (b.z - a.z);
    if ((d < best_edge || (d == best_edge && z < edge_z)) &&
        !(hidden_edges && hidden_edges.varray[i]) &&
        (!boundary || mesh->edge_to_corner_map()[i].size() < 2))
    {
      *edge = i;
      /* Perspective-correct interpolation along the actual 3D edge. */
      const float wa = (transform * float4(positions[edges[i][0]], 1.0f)).w;
      const float wb = (transform * float4(positions[edges[i][1]], 1.0f)).w;
      *factor = (t * wa) / ((1.0f - t) * wb + t * wa);
      best_edge = d;
      edge_z = z;
    }
  }
}

static const char *rna_Mesh_unit_test_compare(Mesh *mesh, Mesh *mesh2, float threshold)
{
  using namespace bke::compare_geometry;
  const std::optional<GeoMismatch> mismatch = compare_meshes(*mesh, *mesh2, threshold);

  if (!mismatch) {
    return "Same";
  }

  return mismatch_to_string(mismatch.value());
}

static void rna_Mesh_sharp_from_angle_set(Mesh *mesh, const float angle)
{
  mesh->attributes_for_write().remove("sharp_edge");
  mesh->attributes_for_write().remove("sharp_face");
  bke::mesh_sharp_edges_set_from_angle(*mesh, angle);
  DEG_id_tag_update(&mesh->id, ID_RECALC_GEOMETRY);
}

static void rna_Mesh_calc_tangents(Mesh *mesh, ReportList *reports, const char *uvmap)
{
  float4 *r_looptangents;
  if (CustomData_has_layer(&mesh->corner_data, CD_MLOOPTANGENT)) {
    r_looptangents = static_cast<float4 *>(
        CustomData_get_layer_for_write(&mesh->corner_data, CD_MLOOPTANGENT, mesh->corners_num));
    memset(reinterpret_cast<void *>(r_looptangents), 0, sizeof(float4) * mesh->corners_num);
  }
  else {
    r_looptangents = static_cast<float4 *>(CustomData_add_layer(
        &mesh->corner_data, CD_MLOOPTANGENT, CD_SET_DEFAULT, mesh->corners_num));
    CustomData_set_layer_flag(&mesh->corner_data, CD_MLOOPTANGENT, CD_FLAG_TEMPORARY);
  }

  if (!uvmap) {
    uvmap = mesh->active_uv_map_name().c_str();
  }

  const bke::AttributeAccessor attributes = mesh->attributes();
  const VArraySpan uv_map = *attributes.lookup<float2>(uvmap, bke::AttrDomain::Corner);
  if (uv_map.is_empty()) {
    BKE_reportf(reports,
                RPT_ERROR,
                "Tangent space computation needs a UV Map, \"%s\" not found, aborting",
                uvmap);
    return;
  }

  bke::mesh::calc_uv_tangent_tris_quads(mesh->vert_positions(),
                                        mesh->faces(),
                                        mesh->corner_verts(),
                                        mesh->corner_normals(),
                                        uv_map,
                                        {r_looptangents, mesh->corners_num},
                                        reports);
}

static void rna_Mesh_free_tangents(Mesh *mesh)
{
  CustomData_free_layers(&mesh->corner_data, CD_MLOOPTANGENT);
}

static void rna_Mesh_calc_corner_tri(Mesh *mesh)
{
  mesh->corner_tris();
}

static void rna_Mesh_calc_smooth_groups(Mesh *mesh,
                                        bool use_bitflags,
                                        bool use_boundary_vertices_for_bitflags,
                                        int **r_poly_group,
                                        int *r_poly_group_num,
                                        int *r_group_total)
{
  *r_poly_group_num = mesh->faces_num;
  const bke::AttributeAccessor attributes = mesh->attributes();
  const VArraySpan sharp_edges = *attributes.lookup<bool>("sharp_edge", bke::AttrDomain::Edge);
  const VArraySpan sharp_faces = *attributes.lookup<bool>("sharp_face", bke::AttrDomain::Face);
  if (use_bitflags) {
    *r_poly_group = BKE_mesh_calc_smoothgroups_bitflags(mesh->edges_num,
                                                        mesh->verts_num,
                                                        mesh->faces(),
                                                        mesh->corner_edges(),
                                                        mesh->corner_verts(),
                                                        sharp_edges,
                                                        sharp_faces,
                                                        use_boundary_vertices_for_bitflags,
                                                        r_group_total);
  }
  else {
    *r_poly_group = BKE_mesh_calc_smoothgroups(mesh->edges_num,
                                               mesh->faces(),
                                               mesh->corner_edges(),
                                               sharp_edges,
                                               sharp_faces,
                                               r_group_total);
  }
}

static void rna_Mesh_normals_split_custom_set(Mesh *mesh,
                                              ReportList *reports,
                                              const float *normals,
                                              int normals_num)
{
  float3 *corner_normals = reinterpret_cast<float3 *>(const_cast<float *>(normals));
  const int numloops = mesh->corners_num;
  if (normals_num != numloops * 3) {
    BKE_reportf(reports,
                RPT_ERROR,
                "Number of custom normals is not number of loops (%f / %d)",
                float(normals_num) / 3.0f,
                numloops);
    return;
  }

  bke::mesh_set_custom_normals(*mesh, {corner_normals, numloops});

  DEG_id_tag_update(&mesh->id, 0);
}

static void rna_Mesh_normals_split_custom_set_from_vertices(Mesh *mesh,
                                                            ReportList *reports,
                                                            const float *normals,
                                                            int normals_num)
{
  float3 *vert_normals = reinterpret_cast<float3 *>(const_cast<float *>(normals));
  const int numverts = mesh->verts_num;
  if (normals_num != numverts * 3) {
    BKE_reportf(reports,
                RPT_ERROR,
                "Number of custom normals is not number of vertices (%f / %d)",
                float(normals_num) / 3.0f,
                numverts);
    return;
  }

  bke::mesh_set_custom_normals_from_verts(*mesh, {vert_normals, numverts});

  DEG_id_tag_update(&mesh->id, 0);
}

static void rna_Mesh_transform(Mesh *mesh, const float mat[16], bool shape_keys)
{
  bke::mesh_transform(*mesh, float4x4(mat), shape_keys);

  DEG_id_tag_update(&mesh->id, 0);
}

static void rna_Mesh_flip_normals(Mesh *mesh)
{
  bke::mesh_flip_faces(*mesh, IndexMask(mesh->faces_num));
  BKE_mesh_tessface_clear(mesh);
  BKE_mesh_runtime_clear_geometry(mesh);
  DEG_id_tag_update(&mesh->id, 0);
}

static void rna_Mesh_texel_pack_info(Mesh *mesh, bContext *C, float **r_info, int *r_info_num)
{
  const Vector<float> info = ED_uvedit_texel_pack_info(CTX_data_scene(C), mesh);
  *r_info_num = int(info.size());
  *r_info = MEM_new_array_uninitialized<float>(std::max<size_t>(info.size(), 1), __func__);
  std::copy(info.begin(), info.end(), *r_info);
}

static void rna_Mesh_update(Mesh *mesh,
                            bContext *C,
                            const bool calc_edges,
                            const bool calc_edges_loose)
{
  if (calc_edges || ((mesh->faces_num || mesh->totface_legacy) && mesh->edges_num == 0)) {
    bke::mesh_calc_edges(*mesh, calc_edges, true);
  }

  if (calc_edges_loose) {
    mesh->runtime->loose_edges_cache.tag_dirty();
  }

  /* Default state is not to have tessface's so make sure this is the case. */
  BKE_mesh_tessface_clear(mesh);

  mesh->runtime->vert_normals_cache.tag_dirty();
  mesh->runtime->face_normals_cache.tag_dirty();
  mesh->runtime->corner_normals_cache.tag_dirty();
  mesh->runtime->vert_normals_true_cache.tag_dirty();
  mesh->runtime->face_normals_true_cache.tag_dirty();

  DEG_id_tag_update(&mesh->id, 0);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, mesh);
}

static void rna_Mesh_update_gpu_tag(Mesh *mesh)
{
  BKE_mesh_batch_cache_dirty_tag(mesh, BKE_MESH_BATCH_DIRTY_ALL);
}

static void rna_Mesh_count_selected_items(Mesh *mesh, int r_count[3])
{
  BKE_mesh_count_selected_items(mesh, r_count);
}

static void rna_Mesh_clear_geometry(Mesh *mesh)
{
  BKE_mesh_clear_geometry_and_metadata(mesh);
  BKE_animdata_free(&mesh->id, false);

  bke::mesh_ensure_required_data_layers(*mesh);

  DEG_id_tag_update(&mesh->id, ID_RECALC_GEOMETRY_ALL_MODES);
  WM_main_add_notifier(NC_GEOM | ND_DATA, mesh);
}

static bool rna_Mesh_validate(Mesh *mesh, const bool verbose, const bool /*clean_customdata*/)
{
  return !bke::mesh_validate(*mesh, verbose);
}

static bool rna_Mesh_validate_material_indices(Mesh *mesh)
{
  return !bke::mesh_validate_material_indices(*mesh);
}

}  // namespace blender

#else

namespace blender {

void RNA_api_mesh(StructRNA *srna)
{
  FunctionRNA *func;
  PropertyRNA *parm;
  const int normals_array_dim[] = {1, 3};

  func = RNA_def_function(srna, "retopology_select_loop", "rna_Mesh_retopology_select_loop");
  RNA_def_function_ui_description(func, "Select a mesh loop using Edit Mode traversal rules");
  parm = RNA_def_int(func, "edge_index", 0, 0, INT_MAX, "", "Starting edge", 0, INT_MAX);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  parm = RNA_def_int(func, "selectmode", 2, 1, 7, "", "Vertex (1), edge (2), face (4) selection flags", 1, 7);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  RNA_def_boolean(func, "extend", false, "", "Extend the selection");
  RNA_def_boolean(func, "deselect", false, "", "Deselect the loop");
  RNA_def_function_return(func, RNA_def_boolean(func, "success", false, "", "Selection updated"));

  func = RNA_def_function(srna, "retopology_pick", "rna_Mesh_retopology_pick");
  RNA_def_function_ui_description(func, "Find the nearest projected vertex and edge in a 3D region");
  parm = RNA_def_float_matrix(func, "matrix", 4, 4, nullptr, 0, 0, "", "Local to clip space", 0, 0);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  RNA_def_int(func, "width", 1, 1, INT_MAX, "", "Region width", 1, INT_MAX);
  RNA_def_int(func, "height", 1, 1, INT_MAX, "", "Region height", 1, INT_MAX);
  RNA_def_float(func, "x", 0, -FLT_MAX, FLT_MAX, "", "Cursor X", -FLT_MAX, FLT_MAX);
  RNA_def_float(func, "y", 0, -FLT_MAX, FLT_MAX, "", "Cursor Y", -FLT_MAX, FLT_MAX);
  RNA_def_boolean(func, "boundary", false, "", "Only pick boundary or loose edges");
  RNA_def_int(func, "exclude_vertex", -1, -1, INT_MAX, "", "Ignore this vertex and its incident edges", -1, INT_MAX);
  RNA_def_boolean(func, "exclude_selected", false, "", "Ignore selected vertices and their incident edges");
  RNA_def_float(func, "vertex_radius", 10.0f, 1.0f, 100.0f, "", "Vertex hit radius in region pixels", 1.0f, 100.0f);
  parm = RNA_def_int(func, "vertex", -1, -1, INT_MAX, "", "Vertex index", -1, INT_MAX);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_OUTPUT);
  parm = RNA_def_int(func, "edge", -1, -1, INT_MAX, "", "Edge index", -1, INT_MAX);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_OUTPUT);
  parm = RNA_def_float(func, "factor", 0, 0, 1, "", "Fraction along the edge", 0, 1);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_OUTPUT);

  func = RNA_def_function(srna, "transform", "rna_Mesh_transform");
  RNA_def_function_ui_description(func,
                                  "Transform mesh vertices by a matrix "
                                  "(Warning: inverts normals if matrix is negative)");
  parm = RNA_def_float_matrix(func, "matrix", 4, 4, nullptr, 0.0f, 0.0f, "", "Matrix", 0.0f, 0.0f);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  RNA_def_boolean(func, "shape_keys", false, "", "Transform Shape Keys");

  func = RNA_def_function(srna, "flip_normals", "rna_Mesh_flip_normals");
  RNA_def_function_ui_description(func,
                                  "Invert winding of all polygons "
                                  "(clears tessellation, does not handle custom normals)");

  func = RNA_def_function(srna, "set_sharp_from_angle", "rna_Mesh_sharp_from_angle_set");
  RNA_def_function_ui_description(func,
                                  "Reset and fill the \"sharp_edge\" attribute based on the angle "
                                  "of faces neighboring manifold edges");
  RNA_def_float(func,
                "angle",
                M_PI,
                0.0f,
                M_PI,
                "Angle",
                "Angle between faces beyond which edges are marked sharp",
                0.0f,
                M_PI);

  func = RNA_def_function(srna, "split_faces", "ED_mesh_split_faces");
  RNA_def_function_ui_description(func, "Split faces based on the edge angle");

  func = RNA_def_function(srna, "calc_tangents", "rna_Mesh_calc_tangents");
  RNA_def_function_flag(func, FUNC_USE_REPORTS);
  RNA_def_function_ui_description(
      func,
      "Compute tangents and bitangent signs, to be used together with the custom normals "
      "to get a complete tangent space for normal mapping "
      "(custom normals are also computed if not yet present)");
  RNA_def_string(func,
                 "uvmap",
                 nullptr,
                 MAX_CUSTOMDATA_LAYER_NAME_NO_PREFIX,
                 "",
                 "Name of the UV map to use for tangent space computation");

  func = RNA_def_function(srna, "free_tangents", "rna_Mesh_free_tangents");
  RNA_def_function_ui_description(func, "Free tangents");

  func = RNA_def_function(srna, "calc_loop_triangles", "rna_Mesh_calc_corner_tri");
  RNA_def_function_ui_description(func,
                                  "Calculate loop triangle tessellation (supports editmode too)");

  func = RNA_def_function(srna, "calc_smooth_groups", "rna_Mesh_calc_smooth_groups");
  RNA_def_function_ui_description(func, "Calculate smooth groups from sharp edges");
  RNA_def_boolean(
      func, "use_bitflags", false, "", "Produce bitflags groups instead of simple numeric values");
  RNA_def_boolean(
      func,
      "use_boundary_vertices_for_bitflags",
      false,
      "",
      "Also consider different smoothgroups sharing only vertices (but without any common edge) "
      "as neighbors, preventing them from sharing the same bitflag value. Only effective when "
      "``use_bitflags`` is set. "
      "WARNING: Will overflow (run out of available bits) easily with some types of topology, "
      "e.g. large fans of sharp edges");
  /* return values */
  parm = RNA_def_int_array(func, "poly_groups", 1, nullptr, 0, 0, "", "Smooth Groups", 0, 0);
  RNA_def_parameter_flags(parm, PROP_DYNAMIC, PARM_OUTPUT);
  parm = RNA_def_int(
      func, "groups", 0, 0, INT_MAX, "groups", "Total number of groups", 0, INT_MAX);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_OUTPUT);

  func = RNA_def_function(srna, "normals_split_custom_set", "rna_Mesh_normals_split_custom_set");
  RNA_def_function_ui_description(func,
                                  "Define custom normals of this mesh "
                                  "(use zero-vectors to keep auto ones)");
  RNA_def_function_flag(func, FUNC_USE_REPORTS);
  /* TODO: see how array size of 0 works, this shouldn't be used. */
  parm = RNA_def_float_array(func, "normals", 1, nullptr, -1.0f, 1.0f, "", "Normals", 0.0f, 0.0f);
  RNA_def_property_multi_array(parm, 2, normals_array_dim);
  RNA_def_parameter_flags(parm, PROP_DYNAMIC, PARM_REQUIRED);

  func = RNA_def_function(srna,
                          "normals_split_custom_set_from_vertices",
                          "rna_Mesh_normals_split_custom_set_from_vertices");
  RNA_def_function_ui_description(func,
                                  "Define custom normals of this mesh, from vertices' normals "
                                  "(use zero-vectors to keep auto ones)");
  RNA_def_function_flag(func, FUNC_USE_REPORTS);
  /* TODO: see how array size of 0 works, this shouldn't be used. */
  parm = RNA_def_float_array(func, "normals", 1, nullptr, -1.0f, 1.0f, "", "Normals", 0.0f, 0.0f);
  RNA_def_property_multi_array(parm, 2, normals_array_dim);
  RNA_def_parameter_flags(parm, PROP_DYNAMIC, PARM_REQUIRED);

  func = RNA_def_function(srna, "texel_pack_info", "rna_Mesh_texel_pack_info");
  RNA_def_function_ui_description(
      func,
      "Texel Pack constraint state of the edit-mesh as flat records (see "
      "ED_uvedit_texel_pack_info). Doesn't create Python BMesh elements, so it's safe to call "
      "while drawing during a UV transform");
  RNA_def_function_flag(func, FUNC_USE_CONTEXT);
  parm = RNA_def_float_array(
      func, "info", 1, nullptr, -FLT_MAX, FLT_MAX, "", "Records", -FLT_MAX, FLT_MAX);
  RNA_def_parameter_flags(parm, PROP_DYNAMIC, PARM_OUTPUT);

  func = RNA_def_function(srna, "update", "rna_Mesh_update");
  RNA_def_boolean(func, "calc_edges", false, "Calculate Edges", "Force recalculation of edges");
  RNA_def_boolean(func,
                  "calc_edges_loose",
                  false,
                  "Calculate Loose Edges",
                  "Calculate the loose state of each edge");
  RNA_def_function_flag(func, FUNC_USE_CONTEXT);

  RNA_def_function(srna, "update_gpu_tag", "rna_Mesh_update_gpu_tag");

  func = RNA_def_function(srna, "unit_test_compare", "rna_Mesh_unit_test_compare");
  RNA_def_pointer(func, "mesh", "Mesh", "", "Mesh to compare to");
  RNA_def_float_factor(func,
                       "threshold",
                       FLT_EPSILON * 60,
                       0.0f,
                       FLT_MAX,
                       "Threshold",
                       "Comparison tolerance threshold",
                       0.0f,
                       FLT_MAX);
  /* return value */
  parm = RNA_def_string(
      func, "result", "nothing", 64, "Return value", "String description of result of comparison");
  RNA_def_function_return(func, parm);

  func = RNA_def_function(srna, "clear_geometry", "rna_Mesh_clear_geometry");
  RNA_def_function_ui_description(
      func,
      "Remove all geometry from the mesh. Note that this does not free shape keys or materials.");

  func = RNA_def_function(srna, "validate", "rna_Mesh_validate");
  RNA_def_function_ui_description(func,
                                  "Validate geometry, return True when the mesh has had "
                                  "invalid geometry corrected/removed");
  RNA_def_boolean(func, "verbose", false, "Verbose", "Output information about the errors found");
  RNA_def_boolean(
      func, "clean_customdata", true, "Clean Custom Data", "Deprecated, has no effect");
  parm = RNA_def_boolean(func, "result", false, "Result", "");
  RNA_def_function_return(func, parm);

  func = RNA_def_function(srna, "validate_material_indices", "rna_Mesh_validate_material_indices");
  RNA_def_function_ui_description(
      func,
      "Validate material indices of polygons, return True when the mesh has had "
      "invalid indices corrected (to default 0)");
  parm = RNA_def_boolean(func, "result", false, "Result", "");
  RNA_def_function_return(func, parm);

  func = RNA_def_function(srna, "count_selected_items", "rna_Mesh_count_selected_items ");
  RNA_def_function_ui_description(func, "Return the number of selected items (vert, edge, face)");
  parm = RNA_def_int_vector(func, "result", 3, nullptr, 0, INT_MAX, "Result", nullptr, 0, INT_MAX);
  RNA_def_function_output(func, parm);
}

}  // namespace blender

#endif
