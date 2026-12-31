/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 */

#pragma once

#include <algorithm>

#include "BLI_span.hh"

#include "BKE_paint.hh"
#include "BKE_subdiv_ccg.hh"

namespace blender::ed::sculpt_paint::brushes::preserving_smooth_cc {

/** Treat duplicate grid samples as one vertex without building topology for the whole mesh. */
class GridTopology {
 private:
  const SubdivCCG &subdiv_ccg_;
  const CCGKey key_;

  template<typename Fn> void foreach_copy(const int index, const Fn &fn) const
  {
    const SubdivCCGCoord coord = SubdivCCGCoord::from_index(key_, index);
    fn(coord);
    const int last = key_.grid_size - 1;
    if (coord.x != 0 && coord.y != 0 && coord.x != last && coord.y != last) {
      return;
    }
    SubdivCCGNeighbors neighbors{};
    BKE_subdiv_ccg_neighbor_coords_get(subdiv_ccg_, coord, true, neighbors);
    for (const SubdivCCGCoord duplicate : neighbors.duplicates()) {
      fn(duplicate);
    }
  }

 public:
  explicit GridTopology(const SubdivCCG &subdiv_ccg)
      : subdiv_ccg_(subdiv_ccg), key_(BKE_subdiv_ccg_key_top_level(subdiv_ccg))
  {
  }

  int canonical(const int index) const
  {
    int result = index;
    this->foreach_copy(index, [&](const SubdivCCGCoord coord) {
      result = std::min(result, coord.to_index(key_));
    });
    return result;
  }

  template<typename Fn> void foreach_face(const int index, const Fn &fn) const
  {
    const int size = key_.grid_size;
    this->foreach_copy(index, [&](const SubdivCCGCoord coord) {
      for (int y = std::max(0, coord.y - 1); y <= coord.y && y < size - 1; y++) {
        for (int x = std::max(0, coord.x - 1); x <= coord.x && x < size - 1; x++) {
          if (!subdiv_ccg_.grid_hidden.is_empty() &&
              BKE_paint_is_grid_face_hidden(subdiv_ccg_.grid_hidden[coord.grid_index], size, x, y))
          {
            continue;
          }
          /* A quad belongs to exactly one grid. Use its unmerged lower-left index as the key
           * and the same winding as the CCG face normal calculation. */
          const int face = bke::ccg::grid_xy_to_vert(key_, coord.grid_index, x, y);
          const int verts[4] = {this->canonical(face + size),
                                this->canonical(face + size + 1),
                                this->canonical(face + 1),
                                this->canonical(face)};
          fn(face, Span<int>(verts, 4));
        }
      }
    });
  }
};

}  // namespace blender::ed::sculpt_paint::brushes::preserving_smooth_cc
