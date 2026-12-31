/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 */

#include "editors/sculpt_paint/mesh/brushes/brushes.hh"

#include "DNA_brush_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BKE_mesh.hh"
#include "BKE_object_types.hh"
#include "BKE_paint.hh"
#include "BKE_paint_bvh.hh"
#include "BKE_subdiv_ccg.hh"

#include "BLI_array.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"
#include "BLI_task.hh"
#include "BLI_vector_set.hh"

#include "GEO_volume_smooth.hh"

#include "editors/sculpt_paint/mesh/mesh_brush_common.hh"
#include "editors/sculpt_paint/mesh/sculpt_intern.hh"

#include "bmesh.hh"

#include "preserving_smooth_grids.hh"

namespace blender::ed::sculpt_paint::brushes {

namespace preserving_smooth_cc {

/* Keep the smoothing solve local to the dab. PBVH nodes partition the writes, but they
 * must share a single input surface to prevent seams between nodes and multires grids. */
struct Dab {
  Array<int> verts;
  Array<float> factors;
  Array<float3> translations;

  explicit Dab(const int size) : verts(size), factors(size), translations(size, float3(0)) {}
};

template<typename PositionFn, typename FacesFn>
static void smooth_dab(const Sculpt &sd,
                       const Brush &brush,
                       StrokeCache &cache,
                       const PositionFn &position,
                       const FacesFn &foreach_face,
                       Dab &dab)
{
  const bool relax = brush.smooth_deform_type == BRUSH_SMOOTH_DEFORM_SHAPE_RELAX;
  VectorSet<int> verts;
  for (const int i : dab.verts.index_range()) {
    if (dab.factors[i] > 0.0f) {
      verts.add(dab.verts[i]);
    }
  }
  if (verts.is_empty()) {
    return;
  }

  Set<int> faces;
  Vector<int> offsets = {0};
  Vector<int> corner_verts, corner_edges;
  VectorSet<OrderedEdge> edge_set;
  auto add_face = [&](const int face, const Span<int> face_verts) {
    if (!faces.add(face)) {
      return;
    }
    const int start = corner_verts.size();
    for (const int vert : face_verts) {
      corner_verts.append(verts.index_of_or_add(vert));
    }
    const int end = corner_verts.size();
    for (int i = start; i < end; i++) {
      const int next = i + 1 == end ? start : i + 1;
      corner_edges.append(
          edge_set.index_of_or_add(OrderedEdge(corner_verts[i], corner_verts[next])));
    }
    offsets.append(end);
  };
  /* The second pass of the volume filter needs the neighbors' one-rings too. Halo
   * vertices participate in averages but never receive motion outside the brush. */
  int first = 0;
  for (int ring = 0; ring < (relax ? 1 : 2); ring++) {
    const int end = verts.size();
    for (int i = first; i < end; i++) {
      foreach_face(verts[i], add_face);
    }
    first = end;
  }
  if (faces.is_empty()) {
    return;
  }

  Array<int2> edges(edge_set.size());
  for (const int i : edges.index_range()) {
    edges[i] = int2(edge_set[i].v_low, edge_set[i].v_high);
  }
  Array<float> weights(verts.size(), 0.0f);
  for (const int i : dab.verts.index_range()) {
    if (dab.factors[i] > 0.0f) {
      const int local = verts.index_of(dab.verts[i]);
      weights[local] = std::max(weights[local], std::min(dab.factors[i], 1.0f));
    }
  }
  Array<float3> positions(verts.size());
  Array<float3> reference(relax ? verts.size() : 0);
  for (const int i : positions.index_range()) {
    positions[i] = position(verts[i]);
    if (relax) {
      reference[i] = cache.shape_relax_positions.lookup_or_add(verts[i], positions[i]);
    }
  }

  geometry::VolumeSmoothParams params;
  params.strength = std::clamp(cache.bstrength, 0.0f, 1.0f);
  params.preserve_volume = relax ? 0.0f : 1.0f;
  params.preserve_shape = relax ? 1.0f : 0.0f;
  params.reference_positions = reference;
  for (const int axis : IndexRange(3)) {
    params.use_axis[axis] = !(sd.flags & (SCULPT_LOCK_X << axis));
  }
  geometry::volume_smooth(
      edges, corner_verts, OffsetIndices<int>(offsets), corner_edges, weights, params, positions);

  for (const int i : dab.verts.index_range()) {
    if (dab.factors[i] > 0.0f) {
      const int vert = dab.verts[i];
      dab.translations[i] = positions[verts.index_of(vert)] - position(vert);
    }
  }
}

static void smooth_mesh(const Depsgraph &depsgraph,
                        const Sculpt &sd,
                        const Brush &brush,
                        Object &object,
                        const IndexMask &node_mask,
                        bke::pbvh::Tree &pbvh)
{
  SculptSession &ss = *object.runtime->sculpt_session;
  const Mesh &mesh = *id_cast<Mesh *>(object.data);
  const MeshAttributeData attributes(mesh);
  const PositionDeformData data(depsgraph, object);
  const Span<float3> normals = bke::pbvh::vert_normals_eval(depsgraph, object);
  const Span<bke::pbvh::MeshNode> nodes = pbvh.nodes<bke::pbvh::MeshNode>();
  Array<int> offset_data;
  const OffsetIndices offsets = create_node_vert_offsets(nodes, node_mask, offset_data);
  Dab dab(offsets.total_size());
  Array<float> distances(dab.verts.size());
  node_mask.foreach_index(
      [&](const int i, const int pos) {
        const IndexRange range = offsets[pos];
        dab.verts.as_mutable_span().slice(range).copy_from(nodes[i].verts());
        calc_factors_common_mesh_indexed(depsgraph,
                                         brush,
                                         object,
                                         attributes,
                                         data.eval,
                                         normals,
                                         nodes[i],
                                         dab.factors.as_mutable_span().slice(range),
                                         distances.as_mutable_span().slice(range));
      },
      exec_mode::grain_size(1));
  const GroupedSpan<int> vert_faces = mesh.vert_to_face_map();
  const OffsetIndices faces = mesh.faces();
  const Span<int> corners = mesh.corner_verts();
  smooth_dab(
      sd,
      brush,
      *ss.cache,
      [&](const int vert) { return data.eval[vert]; },
      [&](const int vert, const auto &add_face) {
        for (const int face : vert_faces[vert]) {
          if (attributes.hide_poly.is_empty() || !attributes.hide_poly[face]) {
            add_face(face, corners.slice(faces[face]));
          }
        }
      },
      dab);
  node_mask.foreach_index(
      [&](const int i, const int pos) {
        const Span<int> verts = nodes[i].verts();
        MutableSpan<float3> translations = dab.translations.as_mutable_span().slice(offsets[pos]);
        clip_and_lock_translations(sd, ss, data.eval, verts, translations);
        data.deform(translations, verts);
      },
      exec_mode::grain_size(1));
}

static void smooth_grids(const Depsgraph &depsgraph,
                         const Sculpt &sd,
                         const Brush &brush,
                         Object &object,
                         const IndexMask &node_mask,
                         bke::pbvh::Tree &pbvh)
{
  SculptSession &ss = *object.runtime->sculpt_session;
  SubdivCCG &ccg = *ss.subdiv_ccg;
  const GridTopology topology(ccg);
  const CCGKey key = BKE_subdiv_ccg_key_top_level(ccg);
  const Span<bke::pbvh::GridsNode> nodes = pbvh.nodes<bke::pbvh::GridsNode>();
  Array<int> offset_data;
  const OffsetIndices offsets = create_node_vert_offsets(key, nodes, node_mask, offset_data);
  Dab dab(offsets.total_size());
  Array<float3> current(dab.verts.size());
  node_mask.foreach_index(
      [&](const int i, const int pos) {
        const IndexRange range = offsets[pos];
        const Span<int> grids = nodes[i].grids();
        int index = range.start();
        for (const int grid : grids) {
          for (const int vert : bke::ccg::grid_range(key, grid)) {
            current[index] = ccg.positions[vert];
            dab.verts[index++] = topology.canonical(vert);
          }
        }
        Vector<float> factors, distances;
        calc_factors_common_grids(depsgraph,
                                  brush,
                                  object,
                                  current.as_span().slice(range),
                                  nodes[i],
                                  factors,
                                  distances);
        dab.factors.as_mutable_span().slice(range).copy_from(factors);
      },
      exec_mode::grain_size(1));
  smooth_dab(
      sd,
      brush,
      *ss.cache,
      [&](const int vert) { return ccg.positions[vert]; },
      [&](const int vert, const auto &add_face) { topology.foreach_face(vert, add_face); },
      dab);
  node_mask.foreach_index(
      [&](const int i, const int pos) {
        MutableSpan<float3> translations = dab.translations.as_mutable_span().slice(offsets[pos]);
        clip_and_lock_translations(sd, ss, current.as_span().slice(offsets[pos]), translations);
        apply_translations(translations, nodes[i].grids(), ccg);
      },
      exec_mode::grain_size(1));
}

static void smooth_bmesh(const Depsgraph &depsgraph,
                         const Sculpt &sd,
                         const Brush &brush,
                         Object &object,
                         const IndexMask &node_mask,
                         bke::pbvh::Tree &pbvh)
{
  SculptSession &ss = *object.runtime->sculpt_session;
  vert_random_access_ensure(object);
  BM_mesh_elem_index_ensure(ss.bm, BM_FACE);
  MutableSpan<bke::pbvh::BMeshNode> nodes = pbvh.nodes<bke::pbvh::BMeshNode>();
  Array<int> offset_data;
  const OffsetIndices offsets = create_node_vert_offsets_bmesh(nodes, node_mask, offset_data);
  Dab dab(offsets.total_size());
  Array<float3> current(dab.verts.size());
  node_mask.foreach_index(
      [&](const int i, const int pos) {
        const IndexRange range = offsets[pos];
        int index = range.start();
        for (BMVert *vert : BKE_pbvh_bmesh_node_unique_verts(&nodes[i])) {
          current[index] = vert->co;
          dab.verts[index++] = BM_elem_index_get(vert);
        }
        Vector<float> factors, distances;
        calc_factors_common_bmesh(depsgraph,
                                  brush,
                                  object,
                                  current.as_span().slice(range),
                                  nodes[i],
                                  factors,
                                  distances);
        dab.factors.as_mutable_span().slice(range).copy_from(factors);
      },
      exec_mode::grain_size(1));
  smooth_dab(
      sd,
      brush,
      *ss.cache,
      [&](const int vert) { return float3(BM_vert_at_index(ss.bm, vert)->co); },
      [&](const int vert, const auto &add_face) {
        BMIter iter;
        BMFace *face;
        BM_ITER_ELEM (face, &iter, BM_vert_at_index(ss.bm, vert), BM_FACES_OF_VERT) {
          if (BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
            continue;
          }
          Vector<int, 4> corners;
          BMLoop *loop = BM_FACE_FIRST_LOOP(face);
          for ([[maybe_unused]] const int j : IndexRange(face->len)) {
            corners.append(BM_elem_index_get(loop->v));
            loop = loop->next;
          }
          add_face(BM_elem_index_get(face), corners);
        }
      },
      dab);
  node_mask.foreach_index(
      [&](const int i, const int pos) {
        MutableSpan<float3> translations = dab.translations.as_mutable_span().slice(offsets[pos]);
        clip_and_lock_translations(sd, ss, current.as_span().slice(offsets[pos]), translations);
        apply_translations(translations, BKE_pbvh_bmesh_node_unique_verts(&nodes[i]));
      },
      exec_mode::grain_size(1));
}

}  // namespace preserving_smooth_cc

void do_preserving_smooth_brush(const Depsgraph &depsgraph,
                                const Sculpt &sd,
                                Object &object,
                                const IndexMask &node_mask)
{
  PRF_scope(ProfileCategory::Editor);
  const SculptSession &ss = *object.runtime->sculpt_session;
  if (node_mask.is_empty() || ss.cache->bstrength <= 0.0f) {
    return;
  }
  const Brush &brush = *BKE_paint_brush_for_read(&sd.paint);
  bke::pbvh::Tree &pbvh = *bke::object::pbvh_get(object);
  switch (pbvh.type()) {
    case bke::pbvh::Type::Mesh:
      preserving_smooth_cc::smooth_mesh(depsgraph, sd, brush, object, node_mask, pbvh);
      break;
    case bke::pbvh::Type::Grids:
      preserving_smooth_cc::smooth_grids(depsgraph, sd, brush, object, node_mask, pbvh);
      break;
    case bke::pbvh::Type::BMesh:
      preserving_smooth_cc::smooth_bmesh(depsgraph, sd, brush, object, node_mask, pbvh);
      break;
  }
  pbvh.tag_positions_changed(node_mask);
  pbvh.update_bounds(depsgraph, object);
}

}  // namespace blender::ed::sculpt_paint::brushes
