/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include <memory>

namespace blender {
struct BMesh;
struct Object;
namespace bke {
struct RetopologyPreview;
/** Viewport evaluation uses this snapshot only while the modal operator holds its reference. */
std::shared_ptr<const RetopologyPreview> retopology_preview_create(const Object &object, BMesh &bm);
}  // namespace bke
}  // namespace blender
