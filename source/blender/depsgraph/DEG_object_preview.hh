/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

namespace blender {
struct Object;
/** Reevaluate viewport geometry for a transient object preview, without tagging its source ID. */
void DEG_object_geometry_preview_tag_update(Object &object);
}  // namespace blender
