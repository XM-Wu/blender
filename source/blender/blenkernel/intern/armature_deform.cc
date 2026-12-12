/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Deform coordinates by a armature object (used by modifier).
 */

#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "BLI_listbase.hh"
#include "BLI_listbase_wrapper.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_quaternion.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_set.hh"
#include "BLI_task.hh"
#include "BLI_task_c.hh"

#include "DNA_action_types.h"
#include "DNA_armature_types.h"
#include "DNA_lattice_types.h"
#include "DNA_listBase.h"
#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"

#include "BKE_action.hh"
#include "BKE_armature.hh"
#include "BKE_attribute.hh"
#include "BKE_customdata.hh"
#include "BKE_deform.hh"
#include "BKE_editmesh.hh"
#include "BKE_idprop.hh"
#include "BKE_lattice.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_pose.hh"

#include "MEM_guardedalloc.h"

#include "CLG_log.h"

namespace blender {

static CLG_LogRef LOG = {"geom.armature_deform"};

/* -------------------------------------------------------------------- */
/** \name Armature Deform Internal Utilities
 * \{ */

static float bone_envelope_falloff(const float distance_squared,
                                   const float closest_radius,
                                   const float falloff_distance)
{
  if (distance_squared < closest_radius * closest_radius) {
    return 1.0f;
  }

  /* Zero influence beyond falloff distance. */
  if (falloff_distance == 0.0f ||
      distance_squared >= math::square(closest_radius + falloff_distance))
  {
    return 0.0f;
  }

  /* Compute influence from envelope over the falloff distance. */
  const float dist_envelope = sqrtf(distance_squared) - closest_radius;
  return 1.0f - (dist_envelope * dist_envelope) / (falloff_distance * falloff_distance);
}

float distfactor_to_bone(const float3 &position,
                         const float3 &head,
                         const float3 &tail,
                         const float radius_head,
                         const float radius_tail,
                         const float falloff_distance)
{
  float bone_length;
  const float3 bone_axis = math::normalize_and_get_length(tail - head, bone_length);
  /* Distance along the bone axis from head. */
  const float height = math::dot(position - head, bone_axis);

  if (height < 0.0f) {
    /* Below the start of the bone use the head radius. */
    const float distance_squared = math::distance_squared(position, head);
    return bone_envelope_falloff(distance_squared, radius_head, falloff_distance);
  }
  if (height > bone_length) {
    /* After the end of the bone use the tail radius. */
    const float distance_squared = math::distance_squared(tail, position);
    return bone_envelope_falloff(distance_squared, radius_tail, falloff_distance);
  }
  /* Interpolate radius. */
  const float distance_squared = math::distance_squared(position, head) - height * height;
  const float closest_radius = bone_length != 0.0f ? math::interpolate(radius_head,
                                                                       radius_tail,
                                                                       height / bone_length) :
                                                     radius_head;
  return bone_envelope_falloff(distance_squared, closest_radius, falloff_distance);
}

namespace bke {

/**
 * Utility class for accumulating linear bone deformation.
 * If full_deform is true the deformation matrix is also computed.
 */
template<bool full_deform> struct BoneDeformLinearMixer {

  float3 position_delta = float3(0.0f);
  float3x3 deform = float3x3::zero();

  void accumulate(const bPoseChannel &pchan, const float3 &co, const float weight)
  {
    const float4x4 &pose_mat = float4x4(pchan.chan_mat);

    position_delta += weight * (math::transform_point(pose_mat, co) - co);
    if constexpr (full_deform) {
      deform += weight * pose_mat.view<3, 3>();
    }
  }

  void accumulate_bbone(const bPoseChannel &pchan,
                        const float3 &co,
                        const float weight,
                        const int index)
  {
    const Span<float4x4> pose_mats = Span<Mat4>(pchan.runtime.bbone_deform_mats,
                                                pchan.runtime.bbone_segments + 2)
                                         .cast<float4x4>();
    const float4x4 &pose_mat = pose_mats[index + 1];

    position_delta += weight * (math::transform_point(pose_mat, co) - co);
    if constexpr (full_deform) {
      deform += weight * pose_mat.view<3, 3>();
    }
  }

  void finalize(const float3 & /*co*/,
                float total,
                float armature_weight,
                float3 &r_delta_co,
                float3x3 &r_deform_mat)
  {
    const float scale_factor = armature_weight / total;
    r_delta_co = position_delta * scale_factor;
    r_deform_mat = deform * scale_factor;
  };
};

/**
 * Utility class for accumulating dual quaternion bone deformation.
 * If full_deform is true the deformation matrix is also computed.
 */
template<bool full_deform> struct BoneDeformDualQuaternionMixer {
  DualQuat dq = {};

  void accumulate(const bPoseChannel &pchan, const float3 &co, const float weight)
  {
    const DualQuat &deform_quat = pchan.runtime.deform_dual_quat;

    add_weighted_dq_dq_pivot(&dq, &deform_quat, co, weight, full_deform);
  }

  void accumulate_bbone(const bPoseChannel &pchan,
                        const float3 &co,
                        const float weight,
                        const int index)
  {
    const Span<DualQuat> quats = {pchan.runtime.bbone_dual_quats,
                                  pchan.runtime.bbone_segments + 1};
    const DualQuat &deform_quat = quats[index];

    add_weighted_dq_dq_pivot(&dq, &deform_quat, co, weight, full_deform);
  }

  void finalize(const float3 &co,
                float total,
                float armature_weight,
                float3 &r_delta_co,
                float3x3 &r_deform_mat)
  {
    normalize_dq(&dq, total);
    float3 dco = co;
    float3x3 dmat;
    mul_v3m3_dq(dco, dmat.ptr(), &dq);
    r_delta_co = (dco - co) * armature_weight;
    /* Quaternion already is scale corrected. */
    r_deform_mat = dmat;
  }
};

/* Add interpolated deformation along a b-bone segment of the pose channel. */
template<typename MixerT>
static void b_bone_deform(const bke::PChanBoneConst pchanbone,
                          const float3 &co,
                          const float weight,
                          MixerT &mixer)
{
  /* Calculate the indices of the 2 affecting b_bone segments. */
  int index;
  float blend;
  BKE_pchan_bbone_deform_segment_index(pchanbone, co, &index, &blend);

  mixer.accumulate_bbone(*pchanbone.pchan, co, weight * (1.0f - blend), index);
  mixer.accumulate_bbone(*pchanbone.pchan, co, weight * blend, index + 1);
}

/* Add bone deformation based on envelope distance. */
template<typename MixerT>
static float dist_bone_deform(const bke::PChanBoneConst pchanbone, const float3 &co, MixerT &mixer)
{
  const Bone *bone = pchanbone.bone;
  const bPoseChannel &pchan = *pchanbone.pchan;

  if (bone == nullptr || bone->weight == 0.0f) {
    return 0.0f;
  }

  const float fac = distfactor_to_bone(co,
                                       float3(bone->arm_head),
                                       float3(bone->arm_tail),
                                       bone->rad_head,
                                       bone->rad_tail,
                                       bone->dist);
  if (fac == 0.0f) {
    return 0.0f;
  }

  const float weight = fac * bone->weight;
  if (bone->segments > 1 && pchan.runtime.bbone_segments == bone->segments) {
    b_bone_deform(pchanbone, co, weight, mixer);
  }
  else {
    mixer.accumulate(pchan, co, weight);
  }

  return weight;
}

/* Add bone deformation based on vertex group weight. */
template<typename MixerT>
static float pchan_bone_deform(const PChanBone pchanbone,
                               const float weight,
                               const float3 &co,
                               MixerT &mixer)
{
  const Bone *bone = pchanbone.bone;

  if (!weight) {
    return 0.0f;
  }

  if (bone->segments > 1 && pchanbone.pchan->runtime.bbone_segments == bone->segments) {
    b_bone_deform(pchanbone, co, weight, mixer);
  }
  else {
    mixer.accumulate(*pchanbone.pchan, co, weight);
  }

  return weight;
}

}  // namespace bke

/** \} */

/* -------------------------------------------------------------------- */
/** \name Armature Deform #BKE_armature_deform_coords API
 *
 * #BKE_armature_deform_coords and related functions.
 * \{ */

namespace bke {

struct ArmatureDeformParams {
  bArmature *armature;
  MutableSpan<float3> vert_coords;
  std::optional<MutableSpan<float3x3>> vert_deform_mats;
  std::optional<Span<float3>> vert_coords_prev;

  bool use_envelope;
  bool invert_vgroup;
  bool use_dverts;

  int armature_def_nr;

  struct LayerChannel {
    PChanBone joint;
    VArray<float> weights;
  };
  Vector<LayerChannel> layer_channels;
  Vector<const bPoseChannel *> muted_envelopes;
  bool use_layer_channels = false;

  /* List of all pose channels on the target object. */
  ConstListBaseWrapper<bPoseChannel> pose_channels = {{nullptr, nullptr}};
  /* Maps vertex group index (def_nr) to pose channels, if vertex groups are used.
   * Vertex groups used for deform can be different from the target object vertex groups list,
   * the def_nr needs to be mapped to the correct pose channel first. */
  Array<bke::PChanBone> pose_channel_by_vertex_group;

  float4x4 target_to_armature;
  float4x4 armature_to_target;
};

static ArmatureDeformParams get_armature_deform_params(
    const Object &ob_arm,
    const Object &ob_target,
    const ListBaseT<bDeformGroup> *defbase,
    MutableSpan<float3> vert_coords,
    std::optional<Span<float3>> vert_coords_prev,
    std::optional<MutableSpan<float3x3>> vert_deform_mats,
    const int deformflag,
    StringRefNull defgrp_name,
    const bool try_use_dverts)
{
  const bool dverts_supported = BKE_object_supports_vertex_groups(&ob_target);

  /* TODO(Sybren): call the still-to-be-written function to assert that the pose is up to date. The
   * armature deform code doesn't use pchan->bone_get(object) but rather takes the armature (for
   * speed), and so cannot assert this itself. */

  bArmature *armature = id_cast<bArmature *>(ob_arm.data);
  ArmatureDeformParams deform_params;
  deform_params.armature = armature;
  deform_params.vert_coords = vert_coords;
  deform_params.vert_deform_mats = vert_deform_mats;
  deform_params.vert_coords_prev = vert_coords_prev;
  deform_params.use_envelope = bool(deformflag & ARM_DEF_ENVELOPE);
  deform_params.invert_vgroup = bool(deformflag & ARM_DEF_INVERT_VGROUP);

  deform_params.pose_channels = {ob_arm.pose->chanbase};
  deform_params.use_dverts = try_use_dverts && dverts_supported && (deformflag & ARM_DEF_VGROUP);
  if (deform_params.use_dverts) {
    const int defbase_len = defbase->count();
    deform_params.pose_channel_by_vertex_group.reinitialize(defbase_len);
    /* TODO(sergey): Some considerations here:
     *
     * - Check whether keeping this consistent across frames gives speedup.
     */

    BKE_pose_ensure_bone_indices(ob_arm);
    for (const auto [i, dg] : (defbase)->enumerate()) {
      bPoseChannel *pchan = BKE_pose_channel_find_name(ob_arm.pose, dg.name);
      /* Exclude non-deforming bones. */
      Bone *bone = pchan ? pchan->bone_get(*armature) : nullptr;
      if (pchan && !(bone->flag & BONE_NO_DEFORM)) {
        deform_params.pose_channel_by_vertex_group[i] = {pchan, bone};
      }
    }
  }

  /* Index of singular vertex group, if used. */
  deform_params.armature_def_nr = dverts_supported ?
                                      BKE_defgroup_name_index(defbase, defgrp_name) :
                                      -1;

/* TODO using the existing matrices directly is better, but fails tests because old code was
 * doing a double-inverse of the object matrix, leading to small differences on the order of 10^-5.
 * Test data needs to be updated if the transforms change. */
#if 0
  deform_params.target_to_armature = ob_arm.world_to_object() * ob_target.object_to_world();
  deform_params.armature_to_target = ob_target.world_to_object() * ob_arm.object_to_world();
#else
  deform_params.armature_to_target = ob_target.world_to_object() * ob_arm.object_to_world();
  deform_params.target_to_armature = math::invert(deform_params.armature_to_target);
#endif

  return deform_params;
}

/* Accumulate bone deformations using the mixer implementation. */
template<typename MixerT>
static void armature_vert_task_with_mixer(const ArmatureDeformParams &params,
                                          const int i,
                                          const MDeformVert *dvert,
                                          MixerT &mixer)
{
  const bool full_deform = params.vert_deform_mats.has_value();

  /* Overall influence, can change by masking with a vertex group. */
  float armature_weight = 1.0f;
  float prevco_weight = 0.0f; /* weight for optional cached vertexcos */
  if (params.armature_def_nr != -1 && dvert) {
    const float mask_weight = BKE_defvert_find_weight(dvert, params.armature_def_nr);
    /* On multi-modifier the mask is used to blend with previous coordinates. */
    if (params.vert_coords_prev) {
      prevco_weight = params.invert_vgroup ? mask_weight : 1.0f - mask_weight;
      if (prevco_weight == 1.0f) {
        return;
      }
    }
    else {
      armature_weight = params.invert_vgroup ? 1.0f - mask_weight : mask_weight;
      if (armature_weight == 0.0f) {
        return;
      }
    }
  }

  /* Input coordinates to start from. */
  float3 co = params.vert_coords_prev ? (*params.vert_coords_prev)[i] : params.vert_coords[i];
  /* Transform to armature space. */
  co = math::transform_point(params.target_to_armature, co);

  float contrib = 0.0f;
  bool deformed = false;
  /* Apply vertex group deformation if enabled. */
  auto accumulate = [&](const PChanBone pchanbone, float weight) {
    /* Bone option to mix with envelope weight. */
    const Bone *bone = pchanbone.bone;
    if (bone && bone->flag & BONE_MULT_VG_ENV) {
      weight *= distfactor_to_bone(co,
                                   float3(bone->arm_head),
                                   float3(bone->arm_tail),
                                   bone->rad_head,
                                   bone->rad_tail,
                                   bone->dist);
    }

    contrib += pchan_bone_deform(pchanbone, weight, co, mixer);
    deformed = true;
  };
  if (params.use_layer_channels) {
    for (const auto &channel : params.layer_channels) {
      const float weight = channel.weights[i];
      if (weight > 0.0f) {
        accumulate(channel.joint, weight);
      }
    }
  }
  else if (params.use_dverts && dvert) {
    for (const MDeformWeight &dw : Span(dvert->dw, dvert->totweight)) {
      if (params.pose_channel_by_vertex_group.index_range().contains(dw.def_nr)) {
        const PChanBone joint = params.pose_channel_by_vertex_group[dw.def_nr];
        if (joint.pchan) {
          accumulate(joint, dw.weight);
        }
      }
    }
  }
  /* Use envelope if enabled and no bone deformed the vertex yet. */
  if (!deformed && params.use_envelope) {
    for (const bPoseChannel *pchan : params.pose_channels) {
      const Bone *bone = pchan->bone_get(*params.armature);
      if (!(bone->flag & BONE_NO_DEFORM) && !params.muted_envelopes.contains(pchan)) {
        contrib += dist_bone_deform({pchan, bone}, co, mixer);
      }
    }
  }

  /* TODO Actually should be EPSILON? Weight values and contrib can be like 10e-39 small. */
  const bool layered = params.use_layer_channels && deformed;
  const float contrib_threshold = layered ? FLT_MIN : 0.0001f;
  if (contrib > contrib_threshold) {
    float3 delta_co;
    float3x3 local_deform_mat;
    mixer.finalize(co, contrib, armature_weight, delta_co, local_deform_mat);

    /* A partially covered layered stack leaves the remaining fraction in the incoming pose.
     * Native vertex groups retain their usual normalization. */
    if (layered && contrib < 1.0f) {
      delta_co *= contrib;
      if (full_deform) {
        const float3x3 identity = float3x3::identity();
        local_deform_mat = identity + (local_deform_mat - identity) * contrib;
      }
    }
    co += delta_co;
    if (full_deform) {
      float3x3 &deform_mat = (*params.vert_deform_mats)[i];
      const float3x3 armature_to_target = params.armature_to_target.view<3, 3>();
      const float3x3 target_to_armature = params.target_to_armature.view<3, 3>();
      deform_mat = armature_to_target * local_deform_mat * target_to_armature * deform_mat;
    }
  }

  /* Transform back to target object space. */
  co = math::transform_point(params.armature_to_target, co);

  /* Multi-modifier: Interpolate with previous modifier position using the vertex group mask. */
  if (params.vert_coords_prev) {
    copy_v3_v3(params.vert_coords[i], math::interpolate(co, params.vert_coords[i], prevco_weight));
  }
  else {
    copy_v3_v3(params.vert_coords[i], co);
  }
}

/* Accumulate bone deformations for a vertex. */
static void armature_vert_task_with_dvert(const ArmatureDeformParams &deform_params,
                                          const int i,
                                          const MDeformVert *dvert,
                                          const bool use_quaternion)
{
  const bool full_deform = deform_params.vert_deform_mats.has_value();
  if (use_quaternion) {
    if (full_deform) {
      bke::BoneDeformDualQuaternionMixer<true> mixer;
      armature_vert_task_with_mixer(deform_params, i, dvert, mixer);
    }
    else {
      bke::BoneDeformDualQuaternionMixer<false> mixer;
      armature_vert_task_with_mixer(deform_params, i, dvert, mixer);
    }
  }
  else {
    if (full_deform) {
      bke::BoneDeformLinearMixer<true> mixer;
      armature_vert_task_with_mixer(deform_params, i, dvert, mixer);
    }
    else {
      bke::BoneDeformLinearMixer<false> mixer;
      armature_vert_task_with_mixer(deform_params, i, dvert, mixer);
    }
  }
}

/* Mesh attribute spans and edit-mesh custom data use the same channel identifiers.
 * The caller ensures the edit-mesh vertex table before starting parallel deformation. */
template<typename T>
static VArray<T> layer_values(const Mesh *mesh,
                              BMesh *bm,
                              StringRefNull name,
                              eCustomDataType type)
{
  if (mesh) {
    return mesh->attributes().lookup<T>(name, AttrDomain::Point).varray;
  }
  const int offset = CustomData_get_offset_named(&bm->vdata, type, name.c_str());
  if (offset < 0) {
    return {};
  }
  return VArray<T>::from_func(bm->totvert, [bm, offset](const int64_t i) {
    const BMVert *vert = BM_vert_at_index(bm, int(i));
    return *static_cast<const T *>(BM_ELEM_CD_GET_VOID_P(vert, offset));
  });
}

/* Point attributes carry both the authored and the composited weights through a delete,
 * reorder or separation. The marker IDs need only identify distinct original vertices. */
static bool valid_skin_vertex_ids(const VArray<int> &ids, const int original_count)
{
  if (!ids || ids.size() > original_count) {
    return false;
  }
  int previous = 0;
  bool increasing = true;
  for (const int i : ids.index_range()) {
    const int id = ids[i];
    if (id <= 0 || id > original_count) {
      return false;
    }
    increasing &= id > previous;
    previous = id;
  }
  if (!increasing) {
    Set<int> seen;
    for (const int i : ids.index_range()) {
      if (!seen.add(ids[i])) {
        return false;
      }
    }
  }
  return true;
}

static void init_layer_channels(const Object &ob,
                                const ListBaseT<bDeformGroup> &groups,
                                StringRefNull prefix,
                                const Mesh *mesh,
                                BMesh *bm,
                                ArmatureDeformParams &params)
{
  if (!params.use_dverts || !ob.id.properties) {
    return;
  }
  /* Validate provenance on the authored mesh. Upstream modifiers may legitimately duplicate
   * vertices and propagate their composite channels onto the evaluated mesh. */
  const Mesh *authored = mesh && !(ob.mode & OB_MODE_EDIT) ? BKE_object_get_original_mesh(&ob) :
                                                            mesh;
  if ((mesh && !mesh->attributes().contains(prefix)) ||
      (authored && authored->attributes().lookup_meta_data(prefix) !=
                       bke::AttributeMetaData{AttrDomain::Point, AttrType::Int32}))
  {
    return;
  }
  const int original_count = IDP_group_lookup_int(*ob.id.properties, "_skin_vertex_count")
                                 .value_or(-1);
  if (!valid_skin_vertex_ids(layer_values<int>(authored, bm, prefix, CD_PROP_INT32), original_count)) {
    return;
  }
  params.use_layer_channels = true;
  const IDProperty *muted = IDP_GetPropertyTypeFromGroup(ob.id.properties, "_skin_muted", IDP_GROUP);
  for (const auto [index, group] : groups.enumerate()) {
    const PChanBone joint = params.pose_channel_by_vertex_group[index];
    if (joint.pchan && group.skin_channel > 0) {
      const std::string channel = std::to_string(group.skin_channel);
      if (muted && IDP_GetPropertyFromGroup_null(muted, channel.c_str())) {
        if (params.use_envelope) {
          params.muted_envelopes.append(joint.pchan);
        }
        continue;
      }
      const std::string name = std::string(prefix) + "_r" + channel;
      auto values = layer_values<float>(mesh, bm, name, CD_PROP_FLOAT);
      if (values) {
        params.layer_channels.append({joint, std::move(values)});
      }
    }
  }
}

static void armature_deform_coords(const Object &ob_arm,
                                   const Object &ob_target,
                                   const ListBaseT<bDeformGroup> *defbase,
                                   const MutableSpan<float3> vert_coords,
                                   const std::optional<MutableSpan<float3x3>> vert_deform_mats,
                                   const int deformflag,
                                   const std::optional<Span<float3>> vert_coords_prev,
                                   StringRefNull defgrp_name,
                                   const std::optional<Span<MDeformVert>> dverts,
                                   const Mesh *me_target,
                                   StringRefNull layer_prefix = "")
{
  ArmatureDeformParams deform_params = get_armature_deform_params(ob_arm,
                                                                  ob_target,
                                                                  defbase,
                                                                  vert_coords,
                                                                  vert_coords_prev,
                                                                  vert_deform_mats,
                                                                  deformflag,
                                                                  defgrp_name,
                                                                  dverts.has_value() ||
                                                                      !layer_prefix.is_empty());

  if (me_target && defbase && !layer_prefix.is_empty()) {
    init_layer_channels(ob_target, *defbase, layer_prefix, me_target, nullptr, deform_params);
  }

  const bool use_quaternion = bool(deformflag & ARM_DEF_QUATERNION);
  constexpr int grain_size = 32;
  threading::parallel_for(vert_coords.index_range(), grain_size, [&](const IndexRange range) {
    for (const int i : range) {
      const MDeformVert *dvert = nullptr;
      if (deform_params.use_dverts || deform_params.armature_def_nr >= 0) {
        if (me_target) {
          BLI_assert(i < me_target->verts_num);
          if (dverts) {
            dvert = &(*dverts)[i];
          }
        }
        else if (dverts && i < dverts->size()) {
          dvert = &(*dverts)[i];
        }
      }

      armature_vert_task_with_dvert(deform_params, i, dvert, use_quaternion);
    }
  });
}

struct ArmatureEditMeshUserdata {
  bool use_quaternion = false;
  int cd_dvert_offset = -1;

  ArmatureDeformParams deform_params;
};

template<bool use_dvert>
static void armature_vert_task_editmesh(void *__restrict userdata,
                                        MempoolIterData *iter,
                                        const TaskParallelTLS *__restrict /*tls*/)
{
  const ArmatureEditMeshUserdata &data = *static_cast<const ArmatureEditMeshUserdata *>(userdata);
  BMVert *v = reinterpret_cast<BMVert *>(iter);
  const MDeformVert *dvert = use_dvert ? static_cast<const MDeformVert *>(
                                             BM_ELEM_CD_GET_VOID_P(v, data.cd_dvert_offset)) :
                                         nullptr;
  armature_vert_task_with_dvert(
      data.deform_params, BM_elem_index_get(v), dvert, data.use_quaternion);
}

static void armature_deform_editmesh(const Object &ob_arm,
                                     const Object &ob_target,
                                     const ListBaseT<bDeformGroup> *defbase,
                                     const MutableSpan<float3> vert_coords,
                                     const std::optional<MutableSpan<float3x3>> vert_deform_mats,
                                     const int deformflag,
                                     const std::optional<Span<float3>> vert_coords_prev,
                                     StringRefNull defgrp_name,
                                     const BMesh &bm_target,
                                     const int cd_dvert_offset,
                                     StringRefNull layer_prefix)
{
  ArmatureDeformParams deform_params = get_armature_deform_params(ob_arm,
                                                                  ob_target,
                                                                  defbase,
                                                                  vert_coords,
                                                                  vert_coords_prev,
                                                                  vert_deform_mats,
                                                                  deformflag,
                                                                  defgrp_name,
                                                                  cd_dvert_offset >= 0 ||
                                                                      !layer_prefix.is_empty());

  ArmatureEditMeshUserdata data{};
  data.use_quaternion = bool(deformflag & ARM_DEF_QUATERNION);
  data.cd_dvert_offset = cd_dvert_offset;
  data.deform_params = std::move(deform_params);

  BMesh *bm = const_cast<BMesh *>(&bm_target);

  /* While this could cause an extra loop over mesh data, in most cases this will
   * have already been properly set. */
  BM_mesh_elem_index_ensure(bm, BM_VERT);

  TaskParallelSettings settings;
  BLI_parallel_mempool_settings_defaults(&settings);

  if (defbase && !layer_prefix.is_empty()) {
    BM_mesh_elem_table_ensure(bm, BM_VERT);
    init_layer_channels(ob_target, *defbase, layer_prefix, nullptr, bm, data.deform_params);
  }

  if (data.deform_params.use_dverts && cd_dvert_offset >= 0) {
    BLI_task_parallel_mempool(bm->vpool, &data, armature_vert_task_editmesh<true>, &settings);
  }
  else {
    BLI_task_parallel_mempool(bm->vpool, &data, armature_vert_task_editmesh<false>, &settings);
  }
}

static bool verify_armature_deform_valid(const Object &ob_arm)
{
  /* Not supported in armature edit mode or without pose data. */
  const bArmature *arm = id_cast<const bArmature *>(ob_arm.data);
  if (arm->edbo || (ob_arm.pose == nullptr)) {
    return false;
  }
  if ((ob_arm.pose->flag & POSE_RECALC) != 0) {
    CLOG_ERROR(&LOG,
               "Trying to evaluate influence of armature '%s' which needs Pose recalc!",
               ob_arm.id.name);
    BLI_assert_unreachable();
  }
  return true;
}

}  // namespace bke

void BKE_armature_deform_coords_with_curves(const Object &ob_arm,
                                            const Object &ob_target,
                                            const ListBaseT<bDeformGroup> *defbase,
                                            MutableSpan<float3> vert_coords,
                                            std::optional<Span<float3>> vert_coords_prev,
                                            std::optional<MutableSpan<float3x3>> vert_deform_mats,
                                            Span<MDeformVert> dverts,
                                            int deformflag,
                                            StringRefNull defgrp_name)
{
  if (!bke::verify_armature_deform_valid(ob_arm)) {
    return;
  }

  /* Vertex groups must be provided explicitly, cannot rely on object vertex groups since this is
   * used for Grease Pencil layers as well. */
  BLI_assert(dverts.size() == vert_coords.size());

  bke::armature_deform_coords(ob_arm,
                              ob_target,
                              defbase,
                              vert_coords,
                              vert_deform_mats,
                              deformflag,
                              vert_coords_prev,
                              defgrp_name,
                              dverts,
                              nullptr);
}

void BKE_armature_deform_coords_with_mesh(const Object &ob_arm,
                                          const Object &ob_target,
                                          MutableSpan<float3> vert_coords,
                                          std::optional<Span<float3>> vert_coords_prev,
                                          std::optional<MutableSpan<float3x3>> vert_deform_mats,
                                          int deformflag,
                                          StringRefNull defgrp_name,
                                          const Mesh *me_target,
                                          StringRefNull layer_prefix)
{
  if (!bke::verify_armature_deform_valid(ob_arm)) {
    return;
  }

  /* Note armature modifier on legacy curves calls this, so vertex groups are not guaranteed to
   * exist. */
  const ID *id_target = static_cast<const ID *>(ob_target.data);
  const ListBaseT<bDeformGroup> *defbase = nullptr;
  if (me_target) {
    /* Use the vertex groups from the evaluated mesh that is being deformed. */
    defbase = BKE_id_defgroup_list_get(&me_target->id);
  }
  else if (BKE_id_supports_vertex_groups(id_target)) {
    /* Take the vertex groups from the original object data. */
    defbase = BKE_id_defgroup_list_get(id_target);
  }

  Span<MDeformVert> dverts;
  if (ob_target.type == OB_MESH) {
    if (me_target == nullptr) {
      me_target = id_cast<const Mesh *>(ob_target.data);
    }
    dverts = me_target->deform_verts();
  }
  else if (ob_target.type == OB_LATTICE) {
    const Lattice *lt = id_cast<const Lattice *>(ob_target.data);
    if (lt->dvert != nullptr) {
      dverts = Span<MDeformVert>(lt->dvert, lt->pntsu * lt->pntsv * lt->pntsw);
    }
  }

  std::optional<Span<MDeformVert>> dverts_opt;
  if ((me_target && !me_target->deform_verts().is_empty()) || dverts.size() == vert_coords.size())
  {
    dverts_opt = dverts;
  }

  bke::armature_deform_coords(ob_arm,
                              ob_target,
                              defbase,
                              vert_coords,
                              vert_deform_mats,
                              deformflag,
                              vert_coords_prev,
                              defgrp_name,
                              dverts_opt,
                              me_target,
                              layer_prefix);
}

void BKE_armature_deform_coords_with_editmesh(
    const Object &ob_arm,
    const Object &ob_target,
    MutableSpan<float3> vert_coords,
    std::optional<Span<float3>> vert_coords_prev,
    std::optional<MutableSpan<float3x3>> vert_deform_mats,
    int deformflag,
    StringRefNull defgrp_name,
    const BMesh &bm_target,
    StringRefNull layer_prefix)
{
  if (!bke::verify_armature_deform_valid(ob_arm)) {
    return;
  }

  const ListBaseT<bDeformGroup> *defbase = BKE_id_defgroup_list_get(
      static_cast<const ID *>(ob_target.data));
  const int cd_dvert_offset = CustomData_get_offset(&bm_target.vdata, CD_MDEFORMVERT);
  bke::armature_deform_editmesh(ob_arm,
                                ob_target,
                                defbase,
                                vert_coords,
                                vert_deform_mats,
                                deformflag,
                                vert_coords_prev,
                                defgrp_name,
                                bm_target,
                                cd_dvert_offset,
                                layer_prefix);
}

/** \} */

}  // namespace blender
