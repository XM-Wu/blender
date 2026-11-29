/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup overlay
 */

#pragma once

#include "BKE_attribute.hh"
#include "BKE_idprop.hh"
#include "BKE_image.hh"
#include "BKE_image_gpu.hh"
#include "BKE_mesh.hh"
#include "BKE_paint.hh"
#include "BKE_scene.hh"

#include "DEG_depsgraph_query.hh"
#include "ED_view3d.hh"
#include "BLI_string_utf8.hh"
#include "UI_interface_c.hh"

#include "draw_cache.hh"
#include "draw_cache_impl.hh"
#include "draw_manager_text.hh"

#include "overlay_base.hh"

namespace blender::draw::overlay {

/**
 * Display paint modes overlays.
 * Covers weight paint, vertex paint and texture paint.
 */
class Paints : Overlay {

 private:
  static const IDProperty *skin_settings(const Object &object)
  {
    return object.id.system_properties ?
               IDP_GetPropertyTypeFromGroup(object.id.system_properties, "skin_layers", IDP_GROUP) :
               nullptr;
  }

  static void add_vertex_weights(const Object &object, const State &state)
  {
    const IDProperty *skin = skin_settings(object);
    if (!skin || !IDP_group_lookup_int(*skin, "show_vertex_weights").value_or(0) ||
        !object.id.properties)
    {
      return;
    }
    const auto preview = IDP_group_lookup_string(*object.id.properties, "_skin_preview");
    const auto prefix = IDP_group_lookup_string(*skin, "prefix");
    if (!preview || !prefix) {
      return;
    }
    const Mesh &mesh = DRW_object_get_data_for_drawing<Mesh>(object);
    const auto attrs = mesh.attributes();
    const auto ids = attrs.lookup<int>(*prefix, bke::AttrDomain::Point);
    if (!ids) {
      return;
    }
    const auto weights = attrs.lookup_or_default<float>(*preview, bke::AttrDomain::Point, 0.0f);
    const auto hidden = attrs.lookup_or_default<bool>(".hide_vert", bke::AttrDomain::Point, false);
    const auto positions = mesh.vert_positions();
    const Mesh &original = DRW_object_get_data_for_drawing<Mesh>(*DEG_get_original(&object));
    /* Limit dense views to one readable label per cell, preferring its nearest vertex. */
    const int w = std::max(1, int(42 * UI_SCALE_FAC));
    const int h = std::max(1, int(16 * UI_SCALE_FAC));
    const int columns = state.region->winx / w + 1;
    struct Label {
      int vertex = -1;
      float depth = 0.0f;
    };
    Array<Label> labels(columns * (state.region->winy / h + 1));
    const float4x4 view = float4x4(state.rv3d->viewmat) * object.object_to_world();
    for (const int i : IndexRange(std::min(original.verts_num, mesh.verts_num))) {
      if (ids.varray[i] != i + 1 || hidden.varray[i]) {
        continue;
      }
      const float3 world = math::transform_point(object.object_to_world(), positions[i]);
      float2 screen;
      if (ED_view3d_project_float_global(state.region, world, screen, V3D_PROJ_TEST_CLIP_DEFAULT) !=
          V3D_PROJ_RET_OK)
      {
        continue;
      }
      Label &label = labels[(int(screen.y) / h) * columns + int(screen.x) / w];
      const float depth = math::transform_point(view, positions[i]).z;
      if (label.vertex < 0 || depth > label.depth) {
        label = {i, depth};
      }
    }
    constexpr uchar4 color(255, 255, 255, 255);
    for (const Label &label : labels) {
      if (label.vertex >= 0) {
        const float3 world = math::transform_point(object.object_to_world(), positions[label.vertex]);
        char text[16];
        const int len = SNPRINTF_UTF8_RLEN(text, "%.3f", weights.varray[label.vertex]);
        DRW_text_cache_add(state.dt, world, text, len, 2, 2, DRW_TEXT_CACHE_GLOBALSPACE, color, true);
      }
    }
  }

  /* Draw selection state on top of the mesh to communicate which areas can be painted on. */
  PassSimple paint_region_ps_ = {"paint_region_ps_"};
  PassSimple::Sub *paint_region_edge_ps_ = nullptr;
  PassSimple::Sub *paint_region_face_ps_ = nullptr;
  PassSimple::Sub *paint_region_vert_ps_ = nullptr;

  PassSimple weight_ps_ = {"weight_ps_"};
  /* Used when there's not a valid pre-pass (depth <=). */
  PassSimple::Sub *weight_opaque_ps_ = nullptr;
  /* Used when there's a valid pre-pass (depth ==). */
  PassSimple::Sub *weight_masked_transparency_ps_ = nullptr;
  /* Black and white mask overlaid on top of mesh to preview painting influence. */
  PassSimple paint_mask_ps_ = {"paint_mask_ps_"};

  bool show_weight_ = false;
  bool show_wires_ = false;
  bool show_paint_mask_ = false;
  bool masked_transparency_support_ = false;

 public:
  void begin_sync(Resources &res, const State &state) final
  {
    enabled_ =
        state.is_space_v3d() && !res.is_selection() &&
        ELEM(state.ctx_mode, CTX_MODE_PAINT_WEIGHT, CTX_MODE_PAINT_VERTEX, CTX_MODE_PAINT_TEXTURE);

    /* Init in any case to release the data. */
    paint_region_ps_.init();
    weight_ps_.init();
    paint_mask_ps_.init();

    if (!enabled_) {
      return;
    }

    show_weight_ = state.ctx_mode == CTX_MODE_PAINT_WEIGHT;
    show_wires_ = state.overlay.paint_flag & V3D_OVERLAY_PAINT_WIRE;

    {
      auto &pass = paint_region_ps_;
      pass.bind_ubo(OVERLAY_GLOBALS_SLOT, &res.globals_buf);
      pass.bind_ubo(DRW_CLIPPING_UBO_SLOT, &res.clip_planes_buf);
      {
        auto &sub = pass.sub("Face");
        sub.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_WRITE_DEPTH | DRW_STATE_DEPTH_LESS_EQUAL |
                          DRW_STATE_BLEND_ALPHA,
                      state.clipping_plane_count);
        sub.shader_set(res.shaders->paint_region_face.get());
        sub.push_constant("ucolor", float4(1.0, 1.0, 1.0, 0.2));
        paint_region_face_ps_ = &sub;
      }
      {
        auto &sub = pass.sub("Edge");
        sub.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_WRITE_DEPTH | DRW_STATE_DEPTH_LESS_EQUAL |
                          DRW_STATE_BLEND_ALPHA,
                      state.clipping_plane_count);
        sub.shader_set(res.shaders->paint_region_edge.get());
        paint_region_edge_ps_ = &sub;
      }
      {
        auto &sub = pass.sub("Vert");
        sub.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_WRITE_DEPTH | DRW_STATE_DEPTH_LESS_EQUAL,
                      state.clipping_plane_count);
        sub.shader_set(res.shaders->paint_region_vert.get());
        paint_region_vert_ps_ = &sub;
      }
    }

    if (state.ctx_mode == CTX_MODE_PAINT_WEIGHT) {
      /* Support masked transparency in Workbench.
       * EEVEE can't be supported since depth won't match. */
      const eDrawType shading_type = eDrawType(state.v3d->shading.type);
      masked_transparency_support_ = ((shading_type == OB_SOLID) ||
                                      (shading_type >= OB_SOLID &&
                                       BKE_scene_uses_blender_workbench(state.scene))) &&
                                     !state.xray_enabled;
      const bool shadeless = shading_type == OB_WIRE;
      const bool draw_contours = state.overlay.wpaint_flag & V3D_OVERLAY_WPAINT_CONTOURS;

      auto &pass = weight_ps_;
      pass.bind_ubo(OVERLAY_GLOBALS_SLOT, &res.globals_buf);
      pass.bind_ubo(DRW_CLIPPING_UBO_SLOT, &res.clip_planes_buf);
      auto weight_subpass = [&](const char *name, DRWState drw_state) {
        auto &sub = pass.sub(name);
        sub.state_set(drw_state, state.clipping_plane_count);
        sub.shader_set(shadeless ? res.shaders->paint_weight.get() :
                                   res.shaders->paint_weight_fake_shading.get());
        sub.bind_texture("colorramp", &res.weight_ramp_tx);
        sub.push_constant("draw_contours", draw_contours);
        const IDProperty *settings = state.object_active ? state.object_active->id.properties :
                                                           nullptr;
        const auto preview = settings ? IDP_group_lookup_string(*settings, "_skin_preview") :
                                        std::nullopt;
        const IDProperty *skin = preview ? skin_settings(*state.object_active) : nullptr;
        const bool active_ramp = skin &&
                                 IDP_group_lookup_int(*skin, "use_active_weight_ramp").value_or(0);
        sub.push_constant("skin_colors", preview && (!active_ramp || preview->endswith("_mask")));
        float2 mapping(1.0f);
        if (preview && !preview->endswith("_mask")) {
          mapping.x = 0.5f;
          if (skin) {
            mapping.x = IDP_group_lookup_float(*skin, "preview_exponent").value_or(0.5f);
            mapping.y = IDP_group_lookup_float(*skin, "preview_white").value_or(1.0f);
          }
        }
        sub.push_constant("skin_mapping", mapping);
        sub.push_constant("opacity", state.overlay.weight_paint_mode_opacity);
        if (!shadeless) {
          /* Arbitrary light to give a hint of the geometry behind the weights. */
          sub.push_constant("light_dir", math::normalize(float3(0.0f, 0.5f, 0.86602f)));
        }
        return &sub;
      };
      weight_opaque_ps_ = weight_subpass(
          "Opaque", DRW_STATE_WRITE_COLOR | DRW_STATE_DEPTH_LESS_EQUAL | DRW_STATE_WRITE_DEPTH);
      weight_masked_transparency_ps_ = weight_subpass(
          "Masked Transparency",
          DRW_STATE_WRITE_COLOR | DRW_STATE_DEPTH_EQUAL | DRW_STATE_BLEND_ALPHA);
    }

    if (state.ctx_mode == CTX_MODE_PAINT_TEXTURE) {
      const ImagePaintSettings &paint_settings = state.scene->toolsettings->imapaint;
      show_paint_mask_ = paint_settings.stencil &&
                         (paint_settings.flag & IMAGEPAINT_PROJECT_LAYER_STENCIL);

      if (show_paint_mask_) {
        const bool mask_premult = (paint_settings.stencil->alpha_mode == IMA_ALPHA_PREMUL);
        const bool mask_inverted = (paint_settings.flag & IMAGEPAINT_PROJECT_LAYER_STENCIL_INV);
        gpu::Texture *mask_texture = BKE_image_acquire_gpu_texture(paint_settings.stencil,
                                                                   nullptr);
        DRW_manager_get()->hold_texture(mask_texture);

        auto &pass = paint_mask_ps_;
        pass.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_DEPTH_EQUAL | DRW_STATE_BLEND_ALPHA,
                       state.clipping_plane_count);
        pass.shader_set(res.shaders->paint_texture.get());
        pass.bind_ubo(OVERLAY_GLOBALS_SLOT, &res.globals_buf);
        pass.bind_ubo(DRW_CLIPPING_UBO_SLOT, &res.clip_planes_buf);
        pass.bind_texture("mask_image", mask_texture);
        pass.push_constant("maskPremult", mask_premult);
        pass.push_constant("mask_invert_stencil", mask_inverted);
        pass.push_constant("mask_color", float3(paint_settings.stencil_col));
        pass.push_constant("opacity", state.overlay.texture_paint_mode_opacity);
      }
    }
  }

  void object_sync(Manager &manager,
                   const ObjectRef &ob_ref,
                   Resources & /*res*/,
                   const State &state) final
  {
    if (!enabled_) {
      return;
    }

    if (ob_ref.object->type != OB_MESH) {
      /* Only meshes are supported for now. */
      return;
    }

    switch (state.ctx_mode) {
      case CTX_MODE_PAINT_WEIGHT:
        if (ob_ref.object->mode != OB_MODE_WEIGHT_PAINT) {
          /* Not matching context mode. */
          return;
        }
        if (state.show_text && state.rv3d && ob_ref.object == state.object_active) {
          add_vertex_weights(*ob_ref.object, state);
        }
        break;
      case CTX_MODE_PAINT_VERTEX:
        if (ob_ref.object->mode != OB_MODE_VERTEX_PAINT) {
          /* Not matching context mode. */
          return;
        }
        break;
      case CTX_MODE_PAINT_TEXTURE:
        if (ob_ref.object->mode != OB_MODE_TEXTURE_PAINT) {
          /* Not matching context mode. */
          return;
        }
        break;
      default:
        /* Not in paint mode. */
        return;
    }

    switch (state.ctx_mode) {
      case CTX_MODE_PAINT_WEIGHT: {
        gpu::Batch *geom = DRW_cache_mesh_surface_weights_get(ob_ref.object);
        if (masked_transparency_support_ && ob_ref.object->dt >= OB_SOLID) {
          weight_masked_transparency_ps_->draw(geom, manager.unique_handle(ob_ref));
        }
        else {
          weight_opaque_ps_->draw(geom, manager.unique_handle(ob_ref));
        }
        break;
      }
      case CTX_MODE_PAINT_VERTEX: {
        /* Drawing of vertex paint color is done by the render engine (i.e. workbench). */
        break;
      }
      case CTX_MODE_PAINT_TEXTURE: {
        if (show_paint_mask_) {
          gpu::Batch *geom = DRW_cache_mesh_surface_texpaint_single_get(ob_ref.object);
          paint_mask_ps_.draw(geom, manager.unique_handle(ob_ref));
        }
        break;
      }
      default:
        BLI_assert_unreachable();
        return;
    }

    /* Selection Display. */
    {
      /* NOTE(fclem): Why do we need original mesh here, only to get the flag? */
      const Mesh &mesh_orig = DRW_object_get_data_for_drawing<Mesh>(
          *DEG_get_original(ob_ref.object));
      const bool use_face_selection = (mesh_orig.editflag & ME_EDIT_PAINT_FACE_SEL);
      const bool use_vert_selection = (mesh_orig.editflag & ME_EDIT_PAINT_VERT_SEL);
      /* Texture paint mode only draws the face selection without wires or vertices as we don't
       * draw on the geometry data directly. */
      const bool in_texture_paint_mode = state.ctx_mode == CTX_MODE_PAINT_TEXTURE;

      if ((use_face_selection || show_wires_) && !in_texture_paint_mode) {
        gpu::Batch *geom = DRW_cache_mesh_paint_overlay_edges_get(ob_ref.object);
        paint_region_edge_ps_->push_constant("use_select", use_face_selection);
        paint_region_edge_ps_->draw(geom, manager.unique_handle(ob_ref));
      }
      if (use_face_selection) {
        gpu::Batch *geom = DRW_cache_mesh_paint_overlay_surface_get(ob_ref.object);
        paint_region_face_ps_->draw(geom, manager.unique_handle(ob_ref));
      }
      if (use_vert_selection && !in_texture_paint_mode) {
        gpu::Batch *geom = DRW_cache_mesh_paint_overlay_verts_get(ob_ref.object);
        paint_region_vert_ps_->draw(geom, manager.unique_handle(ob_ref));
      }
    }
  }

  void draw(Framebuffer &framebuffer, Manager &manager, View &view) final
  {
    if (!enabled_) {
      return;
    }
    GPU_framebuffer_bind(framebuffer);
    manager.submit(weight_ps_, view);
    manager.submit(paint_mask_ps_, view);
    /* TODO(fclem): Draw this onto the line frame-buffer to get wide-line and anti-aliasing.
     * Just need to make sure the shaders output line data. */
    manager.submit(paint_region_ps_, view);
  }
};

}  // namespace blender::draw::overlay
