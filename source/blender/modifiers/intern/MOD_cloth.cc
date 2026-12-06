/* SPDX-FileCopyrightText: 2005 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <cstring>

#include "BLI_utildefines.hh"

#include "BLI_listbase.hh"

#include "BLT_translation.hh"

#include "DNA_cloth_types.h"
#include "DNA_key_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_force_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"

#include "MEM_guardedalloc.h"

#include "BKE_cloth.hh"
#include "BKE_attribute.hh"
#include "BKE_idprop.hh"
#include "BKE_cloth_collision_frame.hh"
#include "BKE_customdata.hh"
#include "BKE_effect.h"
#include "BKE_global.hh"
#include "BKE_key.hh"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_mesh.h"
#include "BKE_modifier.hh"
#include "BKE_pointcache.h"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "RNA_prototypes.hh"

#include "DEG_depsgraph_physics.hh"
#include "DEG_depsgraph_query.hh"

#include "MOD_ui_common.hh"

namespace blender {

static void init_data(ModifierData *md)
{
  ClothModifierData *clmd = reinterpret_cast<ClothModifierData *>(md);

  INIT_DEFAULT_STRUCT_AFTER(clmd, modifier);
  clmd->sim_parms = MEM_new<ClothSimSettings>(__func__);
  clmd->coll_parms = MEM_new<ClothCollSettings>(__func__);

  clmd->point_cache = BKE_ptcache_add(&clmd->ptcaches);

  /* check for alloc failing */
  if (!clmd->sim_parms || !clmd->coll_parms || !clmd->point_cache) {
    return;
  }

  if (!clmd->sim_parms->effector_weights) {
    clmd->sim_parms->effector_weights = BKE_effector_add_weights(nullptr);
  }

  if (clmd->point_cache) {
    clmd->point_cache->step = 1;
  }
}

static const Mesh *proxy_mesh(const IDProperty *settings, const char *key)
{
  const IDProperty *p = IDP_GetPropertyFromGroup_null(settings, key);
  return p && p->type == IDP_ID && IDP_ID_get(p) && GS(IDP_ID_get(p)->name) == ID_ME ?
             reinterpret_cast<const Mesh *>(IDP_ID_get(p)) : nullptr;
}

static void deform_proxy(const ModifierEvalContext *ctx, ClothModifierData *clmd,
                         const IDProperty *cfg, Mesh *input, MutableSpan<float3> positions)
{
  const Mesh *rest = proxy_mesh(cfg, "cage"), *map = proxy_mesh(cfg, "binding");
  if (!rest || !map || map->verts_num != positions.size()) {
    return;
  }
  const auto source = rest->attributes().lookup<int>(".proxy_cloth_source", bke::AttrDomain::Point);
  const auto partner = rest->attributes().lookup<int>(".proxy_cloth_partner", bke::AttrDomain::Point);
  auto attr = map->attributes();
  const auto bary = attr.lookup<float3>(".proxy_cloth_weights", bke::AttrDomain::Point);
  const auto gap = attr.lookup<float>(".proxy_cloth_thickness", bke::AttrDomain::Point);
  const auto a = attr.lookup<int>(".proxy_cloth_index_0", bke::AttrDomain::Point);
  const auto b = attr.lookup<int>(".proxy_cloth_index_1", bke::AttrDomain::Point);
  const auto c = attr.lookup<int>(".proxy_cloth_index_2", bke::AttrDomain::Point);
  if (!source || !bary || !a || !b || !c) {
    return;
  }
  /* If skinning is downstream of subdivision or shell generation, sample just the
   * deformation stack on the base topology. The binding nodes carry the resulting
   * displacement through the constructive stack and apply it after skinning. */
  Array<float3> animated;
  Span<float3> source_positions = positions;
  const IDProperty *late = IDP_GetPropertyFromGroup_null(cfg, "late_deforms");
  if (input && late && late->type == IDP_ARRAY && late->subtype == IDP_INT) {
    const Span<int> uids(IDP_array_int_get(late), late->len);
    Mesh *sample = BKE_mesh_copy_for_eval(*input);
    animated = Array<float3>(positions.as_span());
    for (ModifierData *m = clmd->modifier.next; m; m = m->next) {
      const int mode = ctx->flag & MOD_APPLY_RENDER ? eModifierMode_Render : eModifierMode_Realtime;
      if (uids.contains(m->persistent_uid) &&
          BKE_modifier_is_enabled(DEG_get_evaluated_scene(ctx->depsgraph), m, mode)) {
        ModifierData *copy = BKE_modifier_copy_ex(m, LIB_ID_CREATE_NO_USER_REFCOUNT);
        sample->vert_positions_for_write().copy_from(animated);
        sample->tag_positions_changed();
        BKE_modifier_deform_verts(copy, ctx, sample, animated);
        BKE_modifier_free_ex(copy, LIB_ID_CREATE_NO_USER_REFCOUNT);
      }
    }
    BKE_id_free(nullptr, sample);
    source_positions = animated;
  }
  Array<float3> base(rest->verts_num);
  for (const int i : base.index_range()) {
    const int s = source.varray[i], p = partner ? partner.varray[i] : s;
    if (!positions.index_range().contains(s) || !positions.index_range().contains(p)) {
      return;
    }
    base[i] = (source_positions[s] + source_positions[p]) * .5f;
  }
  Mesh *mesh = BKE_mesh_copy_for_eval(*rest);
  mesh->vert_positions_for_write().copy_from(base);
  mesh->tag_positions_changed();
  Array<float3> normal_delta;
  if (gap) {
    normal_delta = Array<float3>(mesh->vert_normals());
  }
  Array<float3> solved(base);
  const short old_group = clmd->sim_parms->vgroup_mass;
  clmd->sim_parms->vgroup_mass = 1;  /* The internal cage uses its own pin attribute. */
  clothModifier_do(clmd, ctx->depsgraph, DEG_get_evaluated_scene(ctx->depsgraph), ctx->object,
                   mesh, reinterpret_cast<float (*)[3]>(solved.data()));
  clmd->sim_parms->vgroup_mass = old_group;
  if (gap) {
    mesh->vert_positions_for_write().copy_from(solved);
    mesh->tag_positions_changed();
    const Span<float3> normals = mesh->vert_normals();
    for (const int i : base.index_range()) {
      normal_delta[i] = normals[i] - normal_delta[i];
    }
  }
  for (const int i : base.index_range()) {
    solved[i] -= base[i];
  }
  for (const int i : positions.index_range()) {
    const int3 ids(a.varray[i], b.varray[i], c.varray[i]);
    const float3 w = bary.varray[i];
    for (int k = 0; k < 3; k++) {
      if (solved.index_range().contains(ids[k])) {
        positions[i] += w[k] * (solved[ids[k]] + (gap ? gap.varray[i] * normal_delta[ids[k]] : float3(0)));
      }
    }
  }
  BKE_id_free(nullptr, mesh);
}

static void deform_verts(ModifierData *md,
                         const ModifierEvalContext *ctx,
                         Mesh *mesh,
                         MutableSpan<float3> positions)
{
  ClothModifierData *clmd = reinterpret_cast<ClothModifierData *>(md);
  Scene *scene = DEG_get_evaluated_scene(ctx->depsgraph);

  /* check for alloc failing */
  if (!clmd->sim_parms || !clmd->coll_parms) {
    init_data(md);

    if (!clmd->sim_parms || !clmd->coll_parms) {
      return;
    }
  }

  if (const IDProperty *cfg = cloth_proxy_settings(ctx->object, clmd)) {
    deform_proxy(ctx, clmd, cfg, mesh, positions);
    return;
  }

  /* TODO(sergey): For now it actually duplicates logic from mesh_data_update.cc
   * and needs some more generic solution. But starting experimenting with
   * this so close to the release is not that nice..
   *
   * Also hopefully new cloth system will arrive soon..
   */
  if (mesh == nullptr && clmd->sim_parms->shapekey_rest) {
    KeyBlock *kb = BKE_keyblock_find_by_index(BKE_key_from_object(ctx->object),
                                              clmd->sim_parms->shapekey_rest);
    if (kb && kb->data != nullptr) {
      float (*layerorco)[3] = static_cast<float (*)[3]>(
          CustomData_get_layer_for_write(&mesh->vert_data, CD_CLOTH_ORCO, mesh->verts_num));
      if (!layerorco) {
        layerorco = static_cast<float (*)[3]>(CustomData_add_layer(
            &mesh->vert_data, CD_CLOTH_ORCO, CD_SET_DEFAULT, mesh->verts_num));
      }

      memcpy(layerorco, kb->data, sizeof(float[3]) * positions.size());
    }
  }

  mesh->vert_positions_for_write().copy_from(positions);
  mesh->tag_positions_changed();

  clothModifier_do(clmd,
                   ctx->depsgraph,
                   scene,
                   ctx->object,
                   mesh,
                   reinterpret_cast<float (*)[3]>(positions.data()));
}

static void update_depsgraph(ModifierData *md, const ModifierUpdateDepsgraphContext *ctx)
{
  ClothModifierData *clmd = reinterpret_cast<ClothModifierData *>(md);
  if (clmd != nullptr) {
    if (clmd->coll_parms->flags & CLOTH_COLLSETTINGS_FLAG_ENABLED) {
      cloth_capsule_dependencies(ctx->node, ctx->object, clmd);
      DEG_add_collision_relations(ctx->node,
                                  ctx->object,
                                  clmd->coll_parms->group,
                                  eModifierType_Collision,
                                  nullptr,
                                  "Cloth Collision");
    }
    DEG_add_forcefield_relations(
        ctx->node, ctx->object, clmd->sim_parms->effector_weights, true, 0, "Cloth Field");
  }
  DEG_add_depends_on_transform_relation(ctx->node, "Cloth Modifier");
}

static void required_data_mask(ModifierData *md, CustomData_MeshMasks *r_cddata_masks)
{
  ClothModifierData *clmd = reinterpret_cast<ClothModifierData *>(md);

  if (cloth_uses_vgroup(clmd)) {
    r_cddata_masks->vmask |= CD_MASK_MDEFORMVERT;
  }

  if (clmd->sim_parms->shapekey_rest != 0) {
    r_cddata_masks->vmask |= CD_MASK_CLOTH_ORCO;
  }
}

static void copy_data(const ModifierData *md, ModifierData *target, const int flag)
{
  const ClothModifierData *clmd = reinterpret_cast<const ClothModifierData *>(md);
  ClothModifierData *tclmd = reinterpret_cast<ClothModifierData *>(target);

  if (tclmd->sim_parms) {
    if (tclmd->sim_parms->effector_weights) {
      MEM_delete(tclmd->sim_parms->effector_weights);
    }
    MEM_delete(tclmd->sim_parms);
  }

  if (tclmd->coll_parms) {
    MEM_delete(tclmd->coll_parms);
  }

  BKE_ptcache_free_list(&tclmd->ptcaches);
  if (flag & LIB_ID_COPY_SET_COPIED_ON_WRITE) {
    /* Share the cache with the original object's modifier. */
    tclmd->modifier.flag |= eModifierFlag_SharedCaches;
    tclmd->ptcaches = clmd->ptcaches;
    tclmd->point_cache = clmd->point_cache;
  }
  else {
    const int clmd_point_cache_index = BLI_findindex(&clmd->ptcaches, clmd->point_cache);
    BKE_ptcache_copy_list(&tclmd->ptcaches, &clmd->ptcaches, flag);
    tclmd->point_cache = static_cast<PointCache *>(
        BLI_findlink(&tclmd->ptcaches, clmd_point_cache_index));
  }

  tclmd->sim_parms = MEM_dupalloc(clmd->sim_parms);
  if (clmd->sim_parms->effector_weights) {
    tclmd->sim_parms->effector_weights = static_cast<EffectorWeights *>(
        MEM_dupalloc(clmd->sim_parms->effector_weights));
  }
  tclmd->coll_parms = MEM_dupalloc(clmd->coll_parms);
  tclmd->clothObject = nullptr;
  tclmd->hairdata = nullptr;
  tclmd->solver_result = nullptr;
}

static bool depends_on_time(Scene * /*scene*/, ModifierData * /*md*/)
{
  return true;
}

static void free_data(ModifierData *md)
{
  ClothModifierData *clmd = reinterpret_cast<ClothModifierData *>(md);

  if (clmd) {
    cloth_preview_free(md->runtime);
    md->runtime = nullptr;
    if (G.debug & G_DEBUG_SIMDATA) {
      printf("clothModifier_freeData\n");
    }

    cloth_free_modifier_extern(clmd);

    if (clmd->sim_parms) {
      if (clmd->sim_parms->effector_weights) {
        MEM_delete(clmd->sim_parms->effector_weights);
      }
      MEM_delete(clmd->sim_parms);
    }
    if (clmd->coll_parms) {
      MEM_delete(clmd->coll_parms);
    }

    if (md->flag & eModifierFlag_SharedCaches) {
      clmd->ptcaches.clear_no_delete();
    }
    else {
      BKE_ptcache_free_list(&clmd->ptcaches);
    }
    clmd->point_cache = nullptr;

    if (clmd->hairdata) {
      MEM_delete(clmd->hairdata);
    }

    if (clmd->solver_result) {
      MEM_delete(clmd->solver_result);
    }
  }
}

static void foreach_ID_link(ModifierData *md, Object *ob, IDWalkFunc walk, void *user_data)
{
  ClothModifierData *clmd = reinterpret_cast<ClothModifierData *>(md);

  if (clmd->coll_parms) {
    walk(user_data, ob, reinterpret_cast<ID **>(&clmd->coll_parms->group), IDWALK_CB_NOP);
  }

  if (clmd->sim_parms && clmd->sim_parms->effector_weights) {
    walk(user_data,
         ob,
         reinterpret_cast<ID **>(&clmd->sim_parms->effector_weights->group),
         IDWALK_CB_USER);
  }
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout &layout = *panel->layout;

  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, nullptr);

  layout.label(RPT_("Settings are inside the Physics tab"), ICON_NONE);

  modifier_error_message_draw(layout, ptr);
}

static void panel_register(ARegionType *region_type)
{
  modifier_panel_register(region_type, eModifierType_Cloth, panel_draw);
}

ModifierTypeInfo modifierType_Cloth = {
    /*idname*/ "Cloth",
    /*name*/ N_("Cloth"),
    /*struct_name*/ "ClothModifierData",
    /*struct_size*/ sizeof(ClothModifierData),
    /*srna*/ &RNA_ClothModifier,
    /*type*/ ModifierTypeType::OnlyDeform,
    /*flags*/ eModifierTypeFlag_AcceptsMesh | eModifierTypeFlag_UsesPointCache |
        eModifierTypeFlag_Single,
    /*icon*/ ICON_MOD_CLOTH,

    /*copy_data*/ copy_data,

    /*deform_verts*/ deform_verts,
    /*deform_matrices*/ nullptr,
    /*deform_verts_EM*/ nullptr,
    /*deform_matrices_EM*/ nullptr,
    /*modify_mesh*/ nullptr,
    /*modify_geometry_set*/ nullptr,

    /*init_data*/ init_data,
    /*required_data_mask*/ required_data_mask,
    /*free_data*/ free_data,
    /*is_disabled*/ nullptr,
    /*update_depsgraph*/ update_depsgraph,
    /*depends_on_time*/ depends_on_time,
    /*depends_on_normals*/ nullptr,
    /*foreach_ID_link*/ foreach_ID_link,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ cloth_preview_free,
    /*panel_register*/ panel_register,
    /*blend_write*/ nullptr,
    /*blend_read*/ nullptr,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
