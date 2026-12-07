/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

namespace blender {
struct bContext;
struct PointerRNA;
namespace ui {
class AbstractView;
struct Layout;
void template_xbone_dynamics_tree(Layout *layout, bContext *C, PointerRNA *settings);
bool focus_xbone_chain_from_bone(bContext *C, AbstractView *view);
}  // namespace ui
}  // namespace blender
