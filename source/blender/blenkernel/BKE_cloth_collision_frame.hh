/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include <memory>

namespace blender {
struct ClothModifierData;
struct Depsgraph;
struct Object;
struct DepsNodeHandle;

struct IDProperty;
const IDProperty *cloth_proxy_settings(Object *object, const ClothModifierData *clmd);
void cloth_capsule_dependencies(DepsNodeHandle *node, Object *proxy, const ClothModifierData *clmd);

/** Reuse conservative collider bounds across the substeps of a single mesh cloth frame. */
class ClothCollisionFrame {
 public:
  struct Impl;
  std::unique_ptr<Impl> impl;
  ClothCollisionFrame();
  ~ClothCollisionFrame();
  bool solve(Depsgraph *depsgraph, Object *ob, ClothModifierData *clmd, float step, float dt);
};
}  // namespace blender
