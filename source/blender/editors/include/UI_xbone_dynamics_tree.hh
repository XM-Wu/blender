/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

namespace blender {
struct bContext;
struct PointerRNA;
namespace ui {
struct Layout;
void template_xbone_dynamics_tree(Layout *layout, bContext *C, PointerRNA *settings);
}  // namespace ui
}  // namespace blender
