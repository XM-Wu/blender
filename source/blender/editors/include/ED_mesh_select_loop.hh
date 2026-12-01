/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

namespace blender {
struct Mesh;
/** Apply the Edit Mode loop walker to object-mode Mesh selection attributes. */
bool ED_mesh_select_loop(Mesh &mesh, int seed, int selectmode, bool extend, bool deselect);
}  // namespace blender
