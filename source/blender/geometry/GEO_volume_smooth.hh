/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 */

#pragma once

#include <array>

#include "BLI_math_vector_types.hh"
#include "BLI_offset_indices.hh"
#include "BLI_span.hh"

namespace blender::geometry {

struct VolumeSmoothParams {
  float strength = 0.8f;
  float preserve_volume = 1.0f;
  float preserve_shape = 0.0f;
  int iterations = 4;
  bool pin_boundary = true;
  std::array<bool, 3> use_axis = {true, true, true};
  /** Optional stroke-start surface, in the same vertex order as the positions being smoothed. */
  Span<float3> reference_positions;
};

/**
 * Smooth vertex positions with local shrinkage compensation. A zero weight fixes the vertex
 * but still lets it contribute to the shape of its neighborhood. Empty weights mean full
 * influence.
 */
void volume_smooth(Span<int2> edges,
                   Span<int> corner_verts,
                   OffsetIndices<int> faces,
                   Span<int> corner_edges,
                   Span<float> weights,
                   const VolumeSmoothParams &params,
                   MutableSpan<float3> positions);

}  // namespace blender::geometry
