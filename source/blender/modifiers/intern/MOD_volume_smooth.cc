/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include "BLI_array.hh"
#include "BLI_utildefines.hh"

#include "BLT_translation.hh"

#include "DNA_mesh_types.h"
#include "DNA_screen_types.h"

#include "BKE_deform.hh"
#include "BKE_modifier.hh"

#include "GEO_volume_smooth.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "RNA_prototypes.hh"
#include "RNA_types.hh"

#include "MOD_modifiertypes.hh"
#include "MOD_ui_common.hh"
#include "MOD_util.hh"

namespace blender {

static void init_data(ModifierData *md)
{
  auto *smd = reinterpret_cast<VolumeSmoothModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(smd, modifier);
}

static bool is_disabled(const Scene * /*scene*/, ModifierData *md, bool /*use_render_params*/)
{
  const auto *smd = reinterpret_cast<const VolumeSmoothModifierData *>(md);
  return smd->strength == 0.0f ||
         !(smd->flag & (MOD_VOLUME_SMOOTH_X | MOD_VOLUME_SMOOTH_Y | MOD_VOLUME_SMOOTH_Z));
}

static void required_data_mask(ModifierData *md, CustomData_MeshMasks *r_cddata_masks)
{
  const auto *smd = reinterpret_cast<const VolumeSmoothModifierData *>(md);
  if (smd->defgrp_name[0] != '\0') {
    r_cddata_masks->vmask |= CD_MASK_MDEFORMVERT;
  }
}

static void deform_verts(ModifierData *md,
                         const ModifierEvalContext *ctx,
                         Mesh *mesh,
                         MutableSpan<float3> positions)
{
  if (!mesh || positions.is_empty()) {
    return;
  }

  const auto *smd = reinterpret_cast<const VolumeSmoothModifierData *>(md);
  Array<float> weights;
  if (smd->defgrp_name[0] != '\0') {
    const MDeformVert *dvert;
    int group;
    MOD_get_vgroup(ctx->object, mesh, smd->defgrp_name, &dvert, &group);
    if (group == -1) {
      /* A missing inverted group must not unexpectedly affect the whole mesh. */
      BKE_modifier_set_error(
          ctx->object, md, "Vertex Group \"%s\" does not exist", smd->defgrp_name);
      return;
    }
    const bool invert = (smd->flag & MOD_VOLUME_SMOOTH_INVERT_VGROUP) != 0;
    weights.reinitialize(mesh->verts_num);
    BKE_defvert_extract_vgroup_to_vertweights(
        dvert, group, mesh->verts_num, invert, weights.data());
  }

  geometry::VolumeSmoothParams params;
  params.strength = smd->strength;
  params.iterations = smd->iterations;
  params.preserve_volume = smd->preserve_volume;
  params.preserve_shape = smd->preserve_shape;
  params.pin_boundary = (smd->flag & MOD_VOLUME_SMOOTH_PIN_BOUNDARY) != 0;
  params.use_axis = {(smd->flag & MOD_VOLUME_SMOOTH_X) != 0,
                     (smd->flag & MOD_VOLUME_SMOOTH_Y) != 0,
                     (smd->flag & MOD_VOLUME_SMOOTH_Z) != 0};
  geometry::volume_smooth(mesh->edges(),
                          mesh->corner_verts(),
                          mesh->faces(),
                          mesh->corner_edges(),
                          weights,
                          params,
                          positions);
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout &layout = *panel->layout;
  PointerRNA ob_ptr;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, &ob_ptr);
  layout.use_property_split_set(true);

  ui::Layout &col = layout.column(false);
  col.prop(ptr, "strength", ui::ITEM_R_SLIDER, std::nullopt, ICON_NONE);
  col.prop(ptr, "iterations", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  col.prop(ptr, "preserve_volume", ui::ITEM_R_SLIDER, std::nullopt, ICON_NONE);
  col.prop(ptr, "preserve_shape", ui::ITEM_R_SLIDER, std::nullopt, ICON_NONE);
  col.prop(ptr, "pin_boundary", UI_ITEM_NONE, std::nullopt, ICON_NONE);

  const ui::eUI_Item_Flag toggles_flag = ui::ITEM_R_TOGGLE | ui::ITEM_R_FORCE_BLANK_DECORATE;
  ui::Layout &row = layout.row(true, IFACE_("Axis"));
  row.prop(ptr, "use_x", toggles_flag, std::nullopt, ICON_NONE);
  row.prop(ptr, "use_y", toggles_flag, std::nullopt, ICON_NONE);
  row.prop(ptr, "use_z", toggles_flag, std::nullopt, ICON_NONE);

  modifier_vgroup_ui(layout, ptr, &ob_ptr, "vertex_group", "invert_vertex_group", std::nullopt);
  modifier_error_message_draw(layout, ptr);
}

static void panel_register(ARegionType *region_type)
{
  modifier_panel_register(region_type, eModifierType_VolumeSmooth, panel_draw);
}

ModifierTypeInfo modifierType_VolumeSmooth = {
    /*idname*/ "VolumeSmooth",
    /*name*/ N_("Volume Smooth"),
    /*struct_name*/ "VolumeSmoothModifierData",
    /*struct_size*/ sizeof(VolumeSmoothModifierData),
    /*srna*/ &RNA_VolumeSmoothModifier,
    /*type*/ ModifierTypeType::OnlyDeform,
    /*flags*/ eModifierTypeFlag_AcceptsMesh | eModifierTypeFlag_SupportsEditmode,
    /*icon*/ ICON_MOD_SMOOTH,

    /*copy_data*/ BKE_modifier_copydata_generic,

    /*deform_verts*/ deform_verts,
    /*deform_matrices*/ nullptr,
    /*deform_verts_EM*/ nullptr,
    /*deform_matrices_EM*/ nullptr,
    /*modify_mesh*/ nullptr,
    /*modify_geometry_set*/ nullptr,

    /*init_data*/ init_data,
    /*required_data_mask*/ required_data_mask,
    /*free_data*/ nullptr,
    /*is_disabled*/ is_disabled,
    /*update_depsgraph*/ nullptr,
    /*depends_on_time*/ nullptr,
    /*depends_on_normals*/ nullptr,
    /*foreach_ID_link*/ nullptr,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ nullptr,
    /*panel_register*/ panel_register,
    /*blend_write*/ nullptr,
    /*blend_read*/ nullptr,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
