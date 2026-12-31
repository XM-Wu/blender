/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 */

#include <algorithm>
#include <cmath>

#include "BLI_array.hh"
#include "BLI_atomic_disjoint_set.hh"
#include "BLI_math_vector.hh"
#include "BLI_task.hh"

#include "BKE_mesh_mapping.hh"

#include "GEO_volume_smooth.hh"

namespace blender::geometry {

namespace {

struct SmoothIsland {
  double3 center = double3(0);
  int verts_num = 0;
  bool closed = true;
  double weight_sum = 0.0;
  float max_weight = 0.0f;
  float influence = 0.0f;
  double volume = 0.0;
  double target_volume = 0.0;
  double3 translation = double3(0);
  double3 normal_sum = double3(0);
  double flux = 0.0;
  double normal_squared = 0.0;
  float scale = 1.0f;
};

/* Six times signed volume, using the same triangle fan before and after smoothing. Use a
 * nearby reference point so even small islands far from the object origin remain accurate. */
static void measure_volumes(const OffsetIndices<int> faces,
                            const Span<int> corner_verts,
                            const Span<int> island_ids,
                            const Span<float3> positions,
                            MutableSpan<SmoothIsland> islands,
                            MutableSpan<float3> normals)
{
  normals.fill(float3(0));
  for (SmoothIsland &island : islands) {
    island.volume = 0.0;
  }
  for (const int face : faces.index_range()) {
    const Span<int> verts = corner_verts.slice(faces[face]);
    SmoothIsland &island = islands[island_ids[verts[0]]];
    if (!island.closed) {
      continue;
    }
    const double3 a(positions[verts.last()]);
    double3 b = double3(positions[verts[0]]) - a;
    double3 area(0);
    for (const int vert : verts.drop_front(1).drop_back(1)) {
      const double3 c = double3(positions[vert]) - a;
      area += math::cross(b, c);
      b = c;
    }
    island.volume += math::dot(a - island.center, area);
    if (!normals.is_empty()) {
      /* Distribute the face area equally, without bias toward the fan diagonal. */
      const float3 normal = float3(area / double(verts.size()));
      for (const int vert : verts) {
        normals[vert] += normal;
      }
    }
  }
}

/* Remove translation and the component of motion that changes volume to first order.
 * Compensating only by scaling magnifies drift and can flatten low-poly meshes. */
static void apply_constrained_step(const Span<int> island_ids,
                                   const Span<float3> normals,
                                   const Span<float3> motion,
                                   const Span<float> weights,
                                   const float preserve_volume,
                                   MutableSpan<SmoothIsland> islands,
                                   MutableSpan<float3> positions)
{
  for (SmoothIsland &island : islands) {
    island.translation = double3(0);
    island.normal_sum = double3(0);
    island.flux = 0.0;
    island.normal_squared = 0.0;
  }
  for (const int i : positions.index_range()) {
    SmoothIsland &island = islands[island_ids[i]];
    if (!island.closed) {
      continue;
    }
    const double weight = weights.is_empty() ? 1.0 : weights[i];
    const double3 normal(normals[i]);
    island.normal_sum += weight * normal;
    island.translation += double3(motion[i]);
    island.flux += math::dot(normal, double3(motion[i]));
    island.normal_squared += weight * math::length_squared(normal);
  }
  for (SmoothIsland &island : islands) {
    island.influence = 0.0f;
    if (island.normal_squared == 0.0) {
      continue;
    }
    /* Project onto centered normals so the pressure does not translate a masked region.
     * On a full shell the normals sum to zero. Fade the constraint on small, nearly planar
     * patches where enforcing constant volume would cancel the smoothing itself. */
    const double3 mean_normal = island.normal_sum / island.weight_sum;
    const double aligned = math::dot(island.normal_sum, mean_normal);
    const double variance = island.normal_squared - aligned;
    if (variance <= 1e-8 * island.normal_squared) {
      continue;
    }
    const double alignment = aligned / island.normal_squared;
    island.influence = preserve_volume * float(1.0 - alignment * alignment);
    island.translation /= island.weight_sum;
    island.flux = (island.flux - math::dot(island.normal_sum, island.translation)) / variance;
    island.translation -= island.flux * mean_normal;
  }
  threading::parallel_for(positions.index_range(), 2048, [&](const IndexRange range) {
    for (const int i : range) {
      const SmoothIsland &island = islands[island_ids[i]];
      const float weight = weights.is_empty() ? 1.0f : weights[i];
      const double3 correction = island.translation + island.flux * double3(normals[i]);
      positions[i] += motion[i] - float3((double(weight) * island.influence) * correction);
    }
  });
}

}  // namespace

void volume_smooth(const Span<int2> edges,
                   const Span<int> corner_verts,
                   const OffsetIndices<int> faces,
                   const Span<int> corner_edges,
                   const Span<float> weights,
                   const VolumeSmoothParams &params,
                   MutableSpan<float3> positions)
{
  const int verts_num = positions.size();
  BLI_assert(weights.is_empty() || weights.size() == verts_num);
  const float3 axis(params.use_axis[0], params.use_axis[1], params.use_axis[2]);
  if (edges.is_empty() || params.strength == 0.0f || math::is_zero(axis)) {
    return;
  }
  if (!weights.is_empty() &&
      std::none_of(weights.begin(), weights.end(), [](float weight) { return weight > 0.0f; }))
  {
    return;
  }

  Array<bool> pinned(verts_num, false);
  Array<int> island_ids;
  Array<SmoothIsland> islands;
  const bool correct_volume = params.preserve_volume > 0.0f && axis == float3(1) &&
                              !faces.is_empty();
  if (correct_volume) {
    AtomicDisjointSet components(verts_num);
    threading::parallel_for(edges.index_range(), 2048, [&](const IndexRange range) {
      for (const int2 edge : edges.slice(range)) {
        components.join(edge[0], edge[1]);
      }
    });
    island_ids.reinitialize(verts_num);
    islands.reinitialize(components.calc_reduced_ids(island_ids));
    for (const int i : positions.index_range()) {
      SmoothIsland &island = islands[island_ids[i]];
      island.verts_num++;
      const float weight = weights.is_empty() ? 1.0f : weights[i];
      island.center += double(weight) * double3(positions[i]);
      island.weight_sum += weight;
      island.max_weight = std::max(island.max_weight, weight);
    }
    for (SmoothIsland &island : islands) {
      island.closed = island.verts_num >= 4 && island.max_weight > 0.0f;
      if (island.closed) {
        island.center /= island.weight_sum;
      }
    }
  }

  if (params.pin_boundary || correct_volume) {
    /* Count uses in each direction. Only consistently wound closed islands have a
     * meaningful signed volume. A selection border is not a mesh boundary. */
    Array<int2> uses(edges.size(), int2(0));
    for (const int corner : corner_edges.index_range()) {
      const int edge = corner_edges[corner];
      uses[edge][edges[edge][0] == corner_verts[corner] ? 0 : 1]++;
    }
    for (const int i : edges.index_range()) {
      const int2 edge = edges[i];
      if (params.pin_boundary && uses[i][0] + uses[i][1] == 1) {
        pinned[edge[0]] = pinned[edge[1]] = true;
      }
      if (correct_volume && uses[i] != int2(1)) {
        islands[island_ids[edge[0]]].closed = false;
      }
    }
  }

  const bool has_volume = std::any_of(
      islands.begin(), islands.end(), [](const SmoothIsland &island) { return island.closed; });

  /* Replace incident edge indices with the opposite vertex once for both passes. */
  Array<int> offsets, indices;
  const GroupedSpan<int> neighbors = bke::mesh::build_vert_to_edge_map(
      edges, verts_num, offsets, indices);
  threading::parallel_for(positions.index_range(), 2048, [&](const IndexRange range) {
    for (const int i : range) {
      for (int &index : indices.as_mutable_span().slice(neighbors.offsets[i])) {
        const int2 edge = edges[index];
        index = edge[0] == i ? edge[1] : edge[0];
      }
    }
  });

  /* With full compensation the two passes implement -L^2 for the normalized graph
   * Laplacian L. This suppresses high frequencies without first-order shrinkage.
   * Its eigenvalues are in [-4, 0], so keep the step well below 0.5. */
  const float3 step = axis * (0.32f * params.strength);
  Array<float3> delta(verts_num);
  Array<float3> normals(has_volume ? verts_num : 0);
  Array<float3> motion(has_volume ? verts_num : 0, float3(0));
  for (int iteration = 0; iteration < params.iterations; iteration++) {
    if (has_volume) {
      measure_volumes(faces, corner_verts, island_ids, positions, islands, normals);
      if (iteration == 0) {
        for (SmoothIsland &island : islands) {
          island.target_volume = island.volume;
        }
      }
    }
    threading::parallel_for(positions.index_range(), 1024, [&](const IndexRange range) {
      for (const int i : range) {
        const Span<int> adjacent = neighbors[i];
        if (pinned[i] || adjacent.is_empty()) {
          delta[i] = float3(0);
          continue;
        }
        float3 sum(0);
        for (const int j : adjacent) {
          sum += positions[j] - positions[i];
        }
        delta[i] = sum / float(adjacent.size());
      }
    });
    threading::parallel_for(positions.index_range(), 1024, [&](const IndexRange range) {
      for (const int i : range) {
        const Span<int> adjacent = neighbors[i];
        const float weight = weights.is_empty() ? 1.0f : weights[i];
        if (weight == 0.0f || pinned[i] || adjacent.is_empty()) {
          continue;
        }
        /* Mask only the write, so even a single selected vertex can be smoothed. */
        float3 sum(0);
        for (const int j : adjacent) {
          sum += delta[j];
        }
        const float3 change = step * weight *
                              (delta[i] - sum * (params.preserve_volume / float(adjacent.size())));
        if (has_volume) {
          motion[i] = change;
        }
        else {
          positions[i] += change;
        }
      }
    });

    if (has_volume) {
      apply_constrained_step(
          island_ids, normals, motion, weights, params.preserve_volume, islands, positions);
    }
  }

  if (has_volume) {
    /* Correct the small remaining volume error once, independently on each closed island. */
    measure_volumes(faces, corner_verts, island_ids, positions, islands, {});
    for (SmoothIsland &island : islands) {
      if (island.volume * island.target_volume > 0.0) {
        /* Limit amplification for nearly degenerate or self-intersecting geometry. */
        const double scale = std::cbrt(island.target_volume / island.volume);
        island.scale += island.influence * float(std::clamp(scale, 0.5, 2.0) - 1.0);
      }
    }
    threading::parallel_for(positions.index_range(), 2048, [&](const IndexRange range) {
      for (const int i : range) {
        const SmoothIsland &island = islands[island_ids[i]];
        if (island.scale != 1.0f) {
          const float weight = weights.is_empty() ? 1.0f : weights[i] / island.max_weight;
          positions[i] += (positions[i] - float3(island.center)) *
                          ((island.scale - 1.0f) * weight);
        }
      }
    });
  }
}

}  // namespace blender::geometry
