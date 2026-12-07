/* SPDX-FileCopyrightText: Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>

#include "MEM_guardedalloc.h"

#include "DNA_cloth_types.h"
#include "DNA_action_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_force_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BKE_cloth_collision_frame.hh"
#include "BLI_array.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_task_c.hh"

#include "BKE_cloth.hh"
#include "BKE_action.hh"
#include "BKE_idprop.hh"
#include "BKE_collection.hh"
#include "BKE_modifier.hh"

#include "BKE_collision.h"
#include "BLI_kdopbvh.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_physics.hh"
#include "DEG_depsgraph_query.hh"

namespace blender {

#ifdef WITH_ELTOPO
#  include "eltopo-capi.h"
#endif

struct ColDetectData {
  ClothModifierData *clmd;
  CollisionModifierData *collmd;
  BVHTreeOverlap *overlap;
  CollPair *collisions;
  bool culling;
  bool use_normal;
  bool collided;
};

struct SelfColDetectData {
  ClothModifierData *clmd;
  BVHTreeOverlap *overlap;
  CollPair *collisions;
  bool collided;
};

/* -------------------------------------------------------------------- */
/** \name Collision modifier code start
 * \{ */

void collision_move_object(CollisionModifierData *collmd,
                           const float step,
                           const float prevstep,
                           const bool moving_bvh)
{
  uint i = 0;

  /* the collider doesn't move this frame */
  if (collmd->is_static) {
    for (i = 0; i < collmd->mvert_num; i++) {
      zero_v3(collmd->current_v[i]);
    }

    return;
  }

  for (i = 0; i < collmd->mvert_num; i++) {
    interp_v3_v3v3(collmd->current_x[i], collmd->x[i], collmd->xnew[i], prevstep);
    interp_v3_v3v3(collmd->current_xnew[i], collmd->x[i], collmd->xnew[i], step);
    sub_v3_v3v3(collmd->current_v[i], collmd->current_xnew[i], collmd->current_x[i]);
  }

  bvhtree_update_from_mvert(collmd->bvhtree,
                            collmd->current_xnew,
                            collmd->current_x,
                            reinterpret_cast<const int3 *>(collmd->vert_tris),
                            collmd->tri_num,
                            moving_bvh);
}

BVHTree *bvhtree_build_from_mvert(const float (*positions)[3],
                                  const int3 *vert_tris,
                                  int tri_num,
                                  float epsilon)
{
  BVHTree *tree = BLI_bvhtree_new(tri_num, epsilon, 4, 26);

  /* fill tree */
  for (int i = 0; i < tri_num; i++) {
    float co[3][3];

    copy_v3_v3(co[0], positions[vert_tris[i][0]]);
    copy_v3_v3(co[1], positions[vert_tris[i][1]]);
    copy_v3_v3(co[2], positions[vert_tris[i][2]]);

    BLI_bvhtree_insert(tree, i, co[0], 3);
  }

  /* balance tree */
  BLI_bvhtree_balance(tree);

  return tree;
}

void bvhtree_update_from_mvert(BVHTree *bvhtree,
                               const float (*positions)[3],
                               const float (*positions_moving)[3],
                               const int3 *vert_tris,
                               int tri_num,
                               bool moving)
{

  if ((bvhtree == nullptr) || (positions == nullptr)) {
    return;
  }

  if (positions_moving == nullptr) {
    moving = false;
  }

  for (int i = 0; i < tri_num; i++) {
    float co[3][3];
    bool ret;

    copy_v3_v3(co[0], positions[vert_tris[i][0]]);
    copy_v3_v3(co[1], positions[vert_tris[i][1]]);
    copy_v3_v3(co[2], positions[vert_tris[i][2]]);

    /* copy new locations into array */
    if (moving) {
      float co_moving[3][3];
      /* update moving positions */
      copy_v3_v3(co_moving[0], positions_moving[vert_tris[i][0]]);
      copy_v3_v3(co_moving[1], positions_moving[vert_tris[i][1]]);
      copy_v3_v3(co_moving[2], positions_moving[vert_tris[i][2]]);

      ret = BLI_bvhtree_update_node(bvhtree, i, &co[0][0], &co_moving[0][0], 3);
    }
    else {
      ret = BLI_bvhtree_update_node(bvhtree, i, &co[0][0], nullptr, 3);
    }

    /* check if tree is already full */
    if (ret == false) {
      break;
    }
  }

  BLI_bvhtree_update_tree(bvhtree);
}

/** \} */

BLI_INLINE int next_ind(int i)
{
  return (++i < 3) ? i : 0;
}

static float compute_collision_point_tri_tri(const float a1[3],
                                             const float a2[3],
                                             const float a3[3],
                                             const float b1[3],
                                             const float b2[3],
                                             const float b3[3],
                                             bool culling,
                                             bool use_normal,
                                             float r_a[3],
                                             float r_b[3],
                                             float r_vec[3])
{
  float a[3][3];
  float b[3][3];
  float dist = FLT_MAX;
  float tmp_co1[3], tmp_co2[3];
  float isect_a[3], isect_b[3];
  float tmp, tmp_vec[3];
  float normal[3], cent[3];
  bool backside = false;

  copy_v3_v3(a[0], a1);
  copy_v3_v3(a[1], a2);
  copy_v3_v3(a[2], a3);

  copy_v3_v3(b[0], b1);
  copy_v3_v3(b[1], b2);
  copy_v3_v3(b[2], b3);

  /* Find intersections. */
  int tri_a_edge_isect_count;
  const bool is_intersecting = isect_tri_tri_v3_ex(
      a, b, isect_a, isect_b, &tri_a_edge_isect_count);

  /* Determine collision side. */
  if (culling) {
    normal_tri_v3(normal, b[0], b[1], b[2]);
    mid_v3_v3v3v3(cent, b[0], b[1], b[2]);

    if (!is_intersecting) {
      for (int i = 0; i < 3; i++) {
        sub_v3_v3v3(tmp_vec, a[i], cent);
        if (dot_v3v3(tmp_vec, normal) < 0.0f) {
          backside = true;
          break;
        }
      }
    }
    else if (tri_a_edge_isect_count != 1) {
      /* It is not Edge intersection. */
      backside = true;
    }
  }
  else if (use_normal) {
    normal_tri_v3(normal, b[0], b[1], b[2]);
  }

  if (tri_a_edge_isect_count == 1) {
    /* Edge intersection. */
    copy_v3_v3(r_a, isect_a);
    copy_v3_v3(r_b, isect_b);

    if (use_normal) {
      copy_v3_v3(r_vec, normal);
    }
    else {
      sub_v3_v3v3(r_vec, r_b, r_a);
    }

    return 0.0f;
  }

  if (backside) {
    float maxdist = 0.0f;
    bool found = false;

    /* Point projections. */
    for (int i = 0; i < 3; i++) {
      if (isect_ray_tri_v3(a[i], normal, b[0], b[1], b[2], &tmp, nullptr)) {
        if (tmp > maxdist) {
          maxdist = tmp;
          copy_v3_v3(r_a, a[i]);
          madd_v3_v3v3fl(r_b, a[i], normal, tmp);
          found = true;
        }
      }
    }

    negate_v3(normal);

    for (int i = 0; i < 3; i++) {
      if (isect_ray_tri_v3(b[i], normal, a[0], a[1], a[2], &tmp, nullptr)) {
        if (tmp > maxdist) {
          maxdist = tmp;
          madd_v3_v3v3fl(r_a, b[i], normal, tmp);
          copy_v3_v3(r_b, b[i]);
          found = true;
        }
      }
    }

    negate_v3(normal);

    /* Edge projections. */
    for (int i = 0; i < 3; i++) {
      float dir[3];

      sub_v3_v3v3(tmp_vec, b[next_ind(i)], b[i]);
      cross_v3_v3v3(dir, tmp_vec, normal);

      for (int j = 0; j < 3; j++) {
        if (isect_line_plane_v3(tmp_co1, a[j], a[next_ind(j)], b[i], dir) &&
            point_in_slice_seg(tmp_co1, a[j], a[next_ind(j)]) &&
            point_in_slice_seg(tmp_co1, b[i], b[next_ind(i)]))
        {
          closest_to_line_v3(tmp_co2, tmp_co1, b[i], b[next_ind(i)]);
          sub_v3_v3v3(tmp_vec, tmp_co1, tmp_co2);
          tmp = len_v3(tmp_vec);

          if ((tmp > maxdist) && (dot_v3v3(tmp_vec, normal) < 0.0f)) {
            maxdist = tmp;
            copy_v3_v3(r_a, tmp_co1);
            copy_v3_v3(r_b, tmp_co2);
            found = true;
          }
        }
      }
    }

    /* If no point is found, will fall back onto regular proximity test below. */
    if (found) {
      sub_v3_v3v3(r_vec, r_b, r_a);

      if (use_normal) {
        if (dot_v3v3(normal, r_vec) >= 0.0f) {
          copy_v3_v3(r_vec, normal);
        }
        else {
          negate_v3_v3(r_vec, normal);
        }
      }

      return 0.0f;
    }
  }

  /* Closest point. */
  for (int i = 0; i < 3; i++) {
    closest_on_tri_to_point_v3(tmp_co1, a[i], b[0], b[1], b[2]);
    tmp = len_squared_v3v3(tmp_co1, a[i]);

    if (tmp < dist) {
      dist = tmp;
      copy_v3_v3(r_a, a[i]);
      copy_v3_v3(r_b, tmp_co1);
    }
  }

  for (int i = 0; i < 3; i++) {
    closest_on_tri_to_point_v3(tmp_co1, b[i], a[0], a[1], a[2]);
    tmp = len_squared_v3v3(tmp_co1, b[i]);

    if (tmp < dist) {
      dist = tmp;
      copy_v3_v3(r_a, tmp_co1);
      copy_v3_v3(r_b, b[i]);
    }
  }

  /* Closest edge. */
  if (!is_intersecting) {
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        isect_seg_seg_v3(a[i], a[next_ind(i)], b[j], b[next_ind(j)], tmp_co1, tmp_co2);
        tmp = len_squared_v3v3(tmp_co1, tmp_co2);

        if (tmp < dist) {
          dist = tmp;
          copy_v3_v3(r_a, tmp_co1);
          copy_v3_v3(r_b, tmp_co2);
        }
      }
    }
  }

  if (!is_intersecting) {
    sub_v3_v3v3(r_vec, r_a, r_b);
    dist = sqrtf(dist);
  }
  else {
    sub_v3_v3v3(r_vec, r_b, r_a);
    dist = 0.0f;
  }

  if (culling && use_normal) {
    copy_v3_v3(r_vec, normal);
  }
  else if (use_normal) {
    if (dot_v3v3(normal, r_vec) >= 0.0f) {
      copy_v3_v3(r_vec, normal);
    }
    else {
      negate_v3_v3(r_vec, normal);
    }
  }
  else if (culling && (dot_v3v3(r_vec, normal) < 0.0f)) {
    return FLT_MAX;
  }

  return dist;
}

static float compute_collision_point_edge_tri(const float a1[3],
                                              const float a2[3],
                                              const float b1[3],
                                              const float b2[3],
                                              const float b3[3],
                                              bool culling,
                                              bool use_normal,
                                              float r_a[3],
                                              float r_b[3],
                                              float r_vec[3])
{
  float a[2][3];
  float b[3][3];
  float dist = FLT_MAX;
  float tmp_co1[3], tmp_co2[3];
  float isect_a[3];
  bool isect = false;
  float tmp, tmp_vec[3];
  float normal[3], cent[3];
  bool backside = false;

  copy_v3_v3(a[0], a1);
  copy_v3_v3(a[1], a2);

  copy_v3_v3(b[0], b1);
  copy_v3_v3(b[1], b2);
  copy_v3_v3(b[2], b3);

  normal_tri_v3(normal, b[0], b[1], b[2]);

  /* Find intersection. */
  if (isect_line_segment_tri_v3(a[0], a[1], b[0], b[1], b[2], &tmp, nullptr)) {
    interp_v3_v3v3(isect_a, a[0], a[1], tmp);
    isect = true;
  }

  /* Determine collision side. */
  if (culling) {
    if (isect) {
      backside = true;
    }
    else {
      mid_v3_v3v3v3(cent, b[0], b[1], b[2]);

      for (int i = 0; i < 2; i++) {
        sub_v3_v3v3(tmp_vec, a[i], cent);
        if (dot_v3v3(tmp_vec, normal) < 0.0f) {
          backside = true;
          break;
        }
      }
    }
  }

  if (isect) {
    /* Edge intersection. */
    copy_v3_v3(r_a, isect_a);
    copy_v3_v3(r_b, isect_a);

    copy_v3_v3(r_vec, normal);

    return 0.0f;
  }

  if (backside) {
    float maxdist = 0.0f;
    bool found = false;

    /* Point projections. */
    for (int i = 0; i < 2; i++) {
      if (isect_ray_tri_v3(a[i], normal, b[0], b[1], b[2], &tmp, nullptr)) {
        if (tmp > maxdist) {
          maxdist = tmp;
          copy_v3_v3(r_a, a[i]);
          madd_v3_v3v3fl(r_b, a[i], normal, tmp);
          found = true;
        }
      }
    }

    /* Edge projections. */
    for (int i = 0; i < 3; i++) {
      float dir[3];

      sub_v3_v3v3(tmp_vec, b[next_ind(i)], b[i]);
      cross_v3_v3v3(dir, tmp_vec, normal);

      if (isect_line_plane_v3(tmp_co1, a[0], a[1], b[i], dir) &&
          point_in_slice_seg(tmp_co1, a[0], a[1]) &&
          point_in_slice_seg(tmp_co1, b[i], b[next_ind(i)]))
      {
        closest_to_line_v3(tmp_co2, tmp_co1, b[i], b[next_ind(i)]);
        sub_v3_v3v3(tmp_vec, tmp_co1, tmp_co2);
        tmp = len_v3(tmp_vec);

        if ((tmp > maxdist) && (dot_v3v3(tmp_vec, normal) < 0.0f)) {
          maxdist = tmp;
          copy_v3_v3(r_a, tmp_co1);
          copy_v3_v3(r_b, tmp_co2);
          found = true;
        }
      }
    }

    /* If no point is found, will fall back onto regular proximity test below. */
    if (found) {
      sub_v3_v3v3(r_vec, r_b, r_a);

      if (use_normal) {
        if (dot_v3v3(normal, r_vec) >= 0.0f) {
          copy_v3_v3(r_vec, normal);
        }
        else {
          negate_v3_v3(r_vec, normal);
        }
      }

      return 0.0f;
    }
  }

  /* Closest point. */
  for (int i = 0; i < 2; i++) {
    closest_on_tri_to_point_v3(tmp_co1, a[i], b[0], b[1], b[2]);
    tmp = len_squared_v3v3(tmp_co1, a[i]);

    if (tmp < dist) {
      dist = tmp;
      copy_v3_v3(r_a, a[i]);
      copy_v3_v3(r_b, tmp_co1);
    }
  }

  /* Closest edge. */
  if (!isect) {
    for (int j = 0; j < 3; j++) {
      isect_seg_seg_v3(a[0], a[1], b[j], b[next_ind(j)], tmp_co1, tmp_co2);
      tmp = len_squared_v3v3(tmp_co1, tmp_co2);

      if (tmp < dist) {
        dist = tmp;
        copy_v3_v3(r_a, tmp_co1);
        copy_v3_v3(r_b, tmp_co2);
      }
    }
  }

  if (isect) {
    sub_v3_v3v3(r_vec, r_b, r_a);
    dist = 0.0f;
  }
  else {
    sub_v3_v3v3(r_vec, r_a, r_b);
    dist = sqrtf(dist);
  }

  if (culling && use_normal) {
    copy_v3_v3(r_vec, normal);
  }
  else if (use_normal) {
    if (dot_v3v3(normal, r_vec) >= 0.0f) {
      copy_v3_v3(r_vec, normal);
    }
    else {
      negate_v3_v3(r_vec, normal);
    }
  }
  else if (culling && (dot_v3v3(r_vec, normal) < 0.0f)) {
    return FLT_MAX;
  }

  return dist;
}

/* `w3` is not perfect. */
static void collision_compute_barycentric(const float pv[3],
                                          const float p1[3],
                                          const float p2[3],
                                          const float p3[3],
                                          float *w1,
                                          float *w2,
                                          float *w3)
{
  /* dot_v3v3 */
#define INPR(v1, v2) ((v1)[0] * (v2)[0] + (v1)[1] * (v2)[1] + (v1)[2] * (v2)[2])

  double tempV1[3], tempV2[3], tempV4[3];
  double a, b, c, d, e, f;

  sub_v3db_v3fl_v3fl(tempV1, p1, p3);
  sub_v3db_v3fl_v3fl(tempV2, p2, p3);
  sub_v3db_v3fl_v3fl(tempV4, pv, p3);

  a = INPR(tempV1, tempV1);
  b = INPR(tempV1, tempV2);
  c = INPR(tempV2, tempV2);
  e = INPR(tempV1, tempV4);
  f = INPR(tempV2, tempV4);

  d = (a * c - b * b);

  if (fabs(d) < double(ALMOST_ZERO)) {
    *w1 = *w2 = *w3 = 1.0 / 3.0;
    return;
  }

  w1[0] = float((e * c - b * f) / d);
  w1[0] = std::max<float>(w1[0], 0);

  w2[0] = float((f - b * double(w1[0])) / c);
  w2[0] = std::max<float>(w2[0], 0);

  w3[0] = 1.0f - w1[0] - w2[0];

#undef INPR
}

#ifdef __GNUC__
#  pragma GCC diagnostic push
#  pragma GCC diagnostic ignored "-Wdouble-promotion"
#endif

DO_INLINE void collision_interpolateOnTriangle(float to[3],
                                               const float v1[3],
                                               const float v2[3],
                                               const float v3[3],
                                               const double w1,
                                               const double w2,
                                               const double w3)
{
  zero_v3(to);
  VECADDMUL(to, v1, w1);
  VECADDMUL(to, v2, w2);
  VECADDMUL(to, v3, w3);
}

static void cloth_collision_impulse_vert(const float clamp_sq,
                                         const float impulse[3],
                                         ClothVertex *vert)
{
  float impulse_len_sq = len_squared_v3(impulse);

  if ((clamp_sq > 0.0f) && (impulse_len_sq > clamp_sq)) {
    return;
  }

  if (fabsf(vert->impulse[0]) < fabsf(impulse[0])) {
    vert->impulse[0] = impulse[0];
  }

  if (fabsf(vert->impulse[1]) < fabsf(impulse[1])) {
    vert->impulse[1] = impulse[1];
  }

  if (fabsf(vert->impulse[2]) < fabsf(impulse[2])) {
    vert->impulse[2] = impulse[2];
  }

  vert->impulse_count++;
}

static int cloth_collision_response_static(ClothModifierData *clmd,
                                           CollisionModifierData *collmd,
                                           Object *collob,
                                           CollPair *collpair,
                                           uint collision_count,
                                           const float dt)
{
  int result = 0;
  Cloth *cloth = clmd->clothObject;
  const float clamp_sq = square_f(clmd->coll_parms->clamp * dt);
  const float time_multiplier = 1.0f / (clmd->sim_parms->dt * clmd->sim_parms->timescale);
  const float epsilon2 = BLI_bvhtree_get_epsilon(collmd->bvhtree);
  const float min_distance = (clmd->coll_parms->epsilon + epsilon2) * (8.0f / 9.0f);

  const bool is_hair = (clmd->hairdata != nullptr);
  for (int i = 0; i < collision_count; i++, collpair++) {
    float i1[3], i2[3], i3[3];
    float v1[3], v2[3], relativeVelocity[3];
    zero_v3(i1);
    zero_v3(i2);
    zero_v3(i3);

    /* Only handle static collisions here. */
    if (collpair->flag & (COLLISION_IN_FUTURE | COLLISION_INACTIVE)) {
      continue;
    }

    /* Compute barycentric coordinates and relative "velocity" for both collision points. */
    float w1 = collpair->aw1, w2 = collpair->aw2, w3 = collpair->aw3;
    float u1 = collpair->bw1, u2 = collpair->bw2, u3 = collpair->bw3;

    if (is_hair) {
      interp_v3_v3v3(v1, cloth->verts[collpair->ap1].tv, cloth->verts[collpair->ap2].tv, w2);
    }
    else {
      collision_interpolateOnTriangle(v1,
                                      cloth->verts[collpair->ap1].tv,
                                      cloth->verts[collpair->ap2].tv,
                                      cloth->verts[collpair->ap3].tv,
                                      w1,
                                      w2,
                                      w3);
    }

    collision_interpolateOnTriangle(v2,
                                    collmd->current_v[collpair->bp1],
                                    collmd->current_v[collpair->bp2],
                                    collmd->current_v[collpair->bp3],
                                    u1,
                                    u2,
                                    u3);

    sub_v3_v3v3(relativeVelocity, v2, v1);

    /* Calculate the normal component of the relative velocity
     * (actually only the magnitude - the direction is stored in 'normal'). */
    const float magrelVel = dot_v3v3(relativeVelocity, collpair->normal);
    const float d = min_distance - collpair->distance;

    /* If magrelVel < 0 the edges are approaching each other. */
    if (magrelVel > 0.0f) {
      /* Calculate Impulse magnitude to stop all motion in normal direction. */
      float magtangent = 0, repulse = 0;
      double impulse = 0.0;
      float vrel_t_pre[3];
      float temp[3];

      /* Calculate tangential velocity. */
      copy_v3_v3(temp, collpair->normal);
      mul_v3_fl(temp, magrelVel);
      sub_v3_v3v3(vrel_t_pre, relativeVelocity, temp);

      /* Decrease in magnitude of relative tangential velocity due to coulomb friction
       * in original formula "magrelVel" should be the
       * "change of relative velocity in normal direction". */
      magtangent = min_ff(collob->pd->pdef_cfrict * 0.01f * magrelVel, len_v3(vrel_t_pre));

      /* Apply friction impulse. */
      if (magtangent > ALMOST_ZERO) {
        normalize_v3(vrel_t_pre);

        impulse = magtangent / 1.5;

        VECADDMUL(i1, vrel_t_pre, double(w1) * impulse);
        VECADDMUL(i2, vrel_t_pre, double(w2) * impulse);

        if (!is_hair) {
          VECADDMUL(i3, vrel_t_pre, double(w3) * impulse);
        }
      }

      /* Apply velocity stopping impulse. */
      impulse = magrelVel / 1.5f;

      VECADDMUL(i1, collpair->normal, double(w1) * impulse);
      VECADDMUL(i2, collpair->normal, double(w2) * impulse);
      if (!is_hair) {
        VECADDMUL(i3, collpair->normal, double(w3) * impulse);
      }

      if ((magrelVel < 0.1f * d * time_multiplier) && (d > ALMOST_ZERO)) {
        repulse = std::min(d / time_multiplier, 0.1f * d * time_multiplier - magrelVel);

        /* Stay on the safe side and clamp repulse. */
        if (impulse > ALMOST_ZERO) {
          repulse = min_ff(repulse, 5.0f * impulse);
        }

        repulse = max_ff(impulse, repulse);

        impulse = repulse / 1.5f;

        VECADDMUL(i1, collpair->normal, impulse);
        VECADDMUL(i2, collpair->normal, impulse);
        if (!is_hair) {
          VECADDMUL(i3, collpair->normal, impulse);
        }
      }

      result = 1;
    }
    else if (d > ALMOST_ZERO) {
      /* Stay on the safe side and clamp repulse. */
      float repulse = d / time_multiplier;
      float impulse = repulse / 4.5f;

      VECADDMUL(i1, collpair->normal, w1 * impulse);
      VECADDMUL(i2, collpair->normal, w2 * impulse);

      if (!is_hair) {
        VECADDMUL(i3, collpair->normal, w3 * impulse);
      }

      result = 1;
    }

    if (result) {
      cloth_collision_impulse_vert(clamp_sq, i1, &cloth->verts[collpair->ap1]);
      cloth_collision_impulse_vert(clamp_sq, i2, &cloth->verts[collpair->ap2]);
      if (!is_hair) {
        cloth_collision_impulse_vert(clamp_sq, i3, &cloth->verts[collpair->ap3]);
      }
    }
  }

  return result;
}

static int cloth_selfcollision_response_static(ClothModifierData *clmd,
                                               CollPair *collpair,
                                               uint collision_count,
                                               const float dt)
{
  int result = 0;
  Cloth *cloth = clmd->clothObject;
  const float clamp_sq = square_f(clmd->coll_parms->self_clamp * dt);
  const float time_multiplier = 1.0f / (clmd->sim_parms->dt * clmd->sim_parms->timescale);
  const float min_distance = (2.0f * clmd->coll_parms->selfepsilon) * (8.0f / 9.0f);

  for (int i = 0; i < collision_count; i++, collpair++) {
    float ia[3][3] = {{0.0f}};
    float ib[3][3] = {{0.0f}};
    float v1[3], v2[3], relativeVelocity[3];

    /* Only handle static collisions here. */
    if (collpair->flag & (COLLISION_IN_FUTURE | COLLISION_INACTIVE)) {
      continue;
    }

    /* Retrieve barycentric coordinates for both collision points. */
    float w1 = collpair->aw1, w2 = collpair->aw2, w3 = collpair->aw3;
    float u1 = collpair->bw1, u2 = collpair->bw2, u3 = collpair->bw3;

    /* Calculate relative "velocity". */
    collision_interpolateOnTriangle(v1,
                                    cloth->verts[collpair->ap1].tv,
                                    cloth->verts[collpair->ap2].tv,
                                    cloth->verts[collpair->ap3].tv,
                                    w1,
                                    w2,
                                    w3);

    collision_interpolateOnTriangle(v2,
                                    cloth->verts[collpair->bp1].tv,
                                    cloth->verts[collpair->bp2].tv,
                                    cloth->verts[collpair->bp3].tv,
                                    u1,
                                    u2,
                                    u3);

    sub_v3_v3v3(relativeVelocity, v2, v1);

    /* Calculate the normal component of the relative velocity
     * (actually only the magnitude - the direction is stored in 'normal'). */
    const float magrelVel = dot_v3v3(relativeVelocity, collpair->normal);
    const float d = min_distance - collpair->distance;

    /* TODO: Impulses should be weighed by mass as this is self col,
     * this has to be done after mass distribution is implemented. */

    /* If magrelVel < 0 the edges are approaching each other. */
    if (magrelVel > 0.0f) {
      /* Calculate Impulse magnitude to stop all motion in normal direction. */
      float magtangent = 0, repulse = 0;
      double impulse = 0.0;
      float vrel_t_pre[3];
      float temp[3];

      /* Calculate tangential velocity. */
      copy_v3_v3(temp, collpair->normal);
      mul_v3_fl(temp, magrelVel);
      sub_v3_v3v3(vrel_t_pre, relativeVelocity, temp);

      /* Decrease in magnitude of relative tangential velocity due to coulomb friction
       * in original formula "magrelVel" should be the
       * "change of relative velocity in normal direction". */
      magtangent = min_ff(clmd->coll_parms->self_friction * 0.01f * magrelVel, len_v3(vrel_t_pre));

      /* Apply friction impulse. */
      if (magtangent > ALMOST_ZERO) {
        normalize_v3(vrel_t_pre);

        impulse = magtangent / 1.5;

        VECADDMUL(ia[0], vrel_t_pre, double(w1) * impulse);
        VECADDMUL(ia[1], vrel_t_pre, double(w2) * impulse);
        VECADDMUL(ia[2], vrel_t_pre, double(w3) * impulse);

        VECADDMUL(ib[0], vrel_t_pre, double(u1) * -impulse);
        VECADDMUL(ib[1], vrel_t_pre, double(u2) * -impulse);
        VECADDMUL(ib[2], vrel_t_pre, double(u3) * -impulse);
      }

      /* Apply velocity stopping impulse. */
      impulse = magrelVel / 3.0f;

      VECADDMUL(ia[0], collpair->normal, double(w1) * impulse);
      VECADDMUL(ia[1], collpair->normal, double(w2) * impulse);
      VECADDMUL(ia[2], collpair->normal, double(w3) * impulse);

      VECADDMUL(ib[0], collpair->normal, double(u1) * -impulse);
      VECADDMUL(ib[1], collpair->normal, double(u2) * -impulse);
      VECADDMUL(ib[2], collpair->normal, double(u3) * -impulse);

      if ((magrelVel < 0.1f * d * time_multiplier) && (d > ALMOST_ZERO)) {
        repulse = std::min(d / time_multiplier, 0.1f * d * time_multiplier - magrelVel);

        if (impulse > ALMOST_ZERO) {
          repulse = min_ff(repulse, 5.0 * impulse);
        }

        repulse = max_ff(impulse, repulse);
        impulse = repulse / 1.5f;

        VECADDMUL(ia[0], collpair->normal, double(w1) * impulse);
        VECADDMUL(ia[1], collpair->normal, double(w2) * impulse);
        VECADDMUL(ia[2], collpair->normal, double(w3) * impulse);

        VECADDMUL(ib[0], collpair->normal, double(u1) * -impulse);
        VECADDMUL(ib[1], collpair->normal, double(u2) * -impulse);
        VECADDMUL(ib[2], collpair->normal, double(u3) * -impulse);
      }

      result = 1;
    }
    else if (d > ALMOST_ZERO) {
      /* Stay on the safe side and clamp repulse. */
      float repulse = d * 1.0f / time_multiplier;
      float impulse = repulse / 9.0f;

      VECADDMUL(ia[0], collpair->normal, w1 * impulse);
      VECADDMUL(ia[1], collpair->normal, w2 * impulse);
      VECADDMUL(ia[2], collpair->normal, w3 * impulse);

      VECADDMUL(ib[0], collpair->normal, u1 * -impulse);
      VECADDMUL(ib[1], collpair->normal, u2 * -impulse);
      VECADDMUL(ib[2], collpair->normal, u3 * -impulse);

      result = 1;
    }

    if (result) {
      cloth_collision_impulse_vert(clamp_sq, ia[0], &cloth->verts[collpair->ap1]);
      cloth_collision_impulse_vert(clamp_sq, ia[1], &cloth->verts[collpair->ap2]);
      cloth_collision_impulse_vert(clamp_sq, ia[2], &cloth->verts[collpair->ap3]);

      cloth_collision_impulse_vert(clamp_sq, ib[0], &cloth->verts[collpair->bp1]);
      cloth_collision_impulse_vert(clamp_sq, ib[1], &cloth->verts[collpair->bp2]);
      cloth_collision_impulse_vert(clamp_sq, ib[2], &cloth->verts[collpair->bp3]);
    }
  }

  return result;
}

#ifdef __GNUC__
#  pragma GCC diagnostic pop
#endif

static bool cloth_bvh_collision_is_active(const ClothModifierData * /*clmd*/,
                                          const Cloth *cloth,
                                          const int3 vert_tri_a)
{
  const ClothVertex *verts = cloth->verts;

  /* Fully pinned triangles don't need collision processing. */
  const int flags_a = verts[vert_tri_a[0]].flags & verts[vert_tri_a[1]].flags &
                      verts[vert_tri_a[2]].flags;

  if (flags_a & (CLOTH_VERT_FLAG_PINNED | CLOTH_VERT_FLAG_NOOBJCOLL)) {
    return false;
  }

  return true;
}

static void cloth_collision(void *__restrict userdata,
                            const int index,
                            const TaskParallelTLS *__restrict /*tls*/)
{
  ColDetectData *data = static_cast<ColDetectData *>(userdata);

  ClothModifierData *clmd = data->clmd;
  CollisionModifierData *collmd = data->collmd;
  CollPair *collpair = data->collisions;
  ClothVertex *verts1 = clmd->clothObject->verts;
  float distance = 0.0f;
  float epsilon1 = clmd->coll_parms->epsilon;
  float epsilon2 = BLI_bvhtree_get_epsilon(collmd->bvhtree);
  float pa[3], pb[3], vect[3];

  const int3 vert_tri_a = clmd->clothObject->vert_tris[data->overlap[index].indexA];
  const int3 vert_tri_b = collmd->vert_tris[data->overlap[index].indexB];

  /* Compute distance and normal. */
  distance = compute_collision_point_tri_tri(verts1[vert_tri_a[0]].tx,
                                             verts1[vert_tri_a[1]].tx,
                                             verts1[vert_tri_a[2]].tx,
                                             collmd->current_xnew[vert_tri_b[0]],
                                             collmd->current_xnew[vert_tri_b[1]],
                                             collmd->current_xnew[vert_tri_b[2]],
                                             data->culling,
                                             data->use_normal,
                                             pa,
                                             pb,
                                             vect);

  if ((distance <= (epsilon1 + epsilon2 + ALMOST_ZERO)) && (len_squared_v3(vect) > ALMOST_ZERO)) {
    collpair[index].ap1 = vert_tri_a[0];
    collpair[index].ap2 = vert_tri_a[1];
    collpair[index].ap3 = vert_tri_a[2];

    collpair[index].bp1 = vert_tri_b[0];
    collpair[index].bp2 = vert_tri_b[1];
    collpair[index].bp3 = vert_tri_b[2];

    copy_v3_v3(collpair[index].pa, pa);
    copy_v3_v3(collpair[index].pb, pb);
    copy_v3_v3(collpair[index].vector, vect);

    normalize_v3_v3(collpair[index].normal, collpair[index].vector);

    collpair[index].distance = distance;
    collpair[index].flag = 0;

    data->collided = true;

    /* Compute barycentric coordinates for both collision points. */
    collision_compute_barycentric(pa,
                                  verts1[vert_tri_a[0]].tx,
                                  verts1[vert_tri_a[1]].tx,
                                  verts1[vert_tri_a[2]].tx,
                                  &collpair[index].aw1,
                                  &collpair[index].aw2,
                                  &collpair[index].aw3);

    collision_compute_barycentric(pb,
                                  collmd->current_xnew[vert_tri_b[0]],
                                  collmd->current_xnew[vert_tri_b[1]],
                                  collmd->current_xnew[vert_tri_b[2]],
                                  &collpair[index].bw1,
                                  &collpair[index].bw2,
                                  &collpair[index].bw3);
  }
  else {
    collpair[index].flag = COLLISION_INACTIVE;
  }
}

static bool cloth_bvh_selfcollision_is_active(const ClothModifierData *clmd,
                                              const Cloth *cloth,
                                              const int3 vert_tri_a,
                                              const int3 vert_tri_b)
{
  const ClothVertex *verts = cloth->verts;

  /* Skip when either triangle is excluded. */
  const int flags_a = verts[vert_tri_a[0]].flags & verts[vert_tri_a[1]].flags &
                      verts[vert_tri_a[2]].flags;
  const int flags_b = verts[vert_tri_b[0]].flags & verts[vert_tri_b[1]].flags &
                      verts[vert_tri_b[2]].flags;

  if ((flags_a | flags_b) & CLOTH_VERT_FLAG_NOSELFCOLL) {
    return false;
  }

  /* Skip when both triangles are pinned. */
  if ((flags_a & flags_b) & CLOTH_VERT_FLAG_PINNED) {
    return false;
  }

  /* Ignore overlap of neighboring triangles and triangles connected by a sewing edge. */
  bool sewing_active = (clmd->sim_parms->flags & CLOTH_SIMSETTINGS_FLAG_SEW);

  for (uint i = 0; i < 3; i++) {
    for (uint j = 0; j < 3; j++) {
      if (vert_tri_a[i] == vert_tri_b[j]) {
        return false;
      }

      if (sewing_active) {
        if (cloth->sew_edge_graph.contains({vert_tri_a[i], vert_tri_b[j]})) {
          return false;
        }
      }
    }
  }

  return true;
}

static void cloth_selfcollision(void *__restrict userdata,
                                const int index,
                                const TaskParallelTLS *__restrict /*tls*/)
{
  SelfColDetectData *data = static_cast<SelfColDetectData *>(userdata);

  ClothModifierData *clmd = data->clmd;
  CollPair *collpair = data->collisions;
  ClothVertex *verts1 = clmd->clothObject->verts;
  float distance = 0.0f;
  float epsilon = clmd->coll_parms->selfepsilon;
  float pa[3], pb[3], vect[3];

  /* Collision math is currently not symmetric, so ensure a stable order for each pair. */
  int indexA = data->overlap[index].indexA, indexB = data->overlap[index].indexB;

  if (indexA > indexB) {
    std::swap(indexA, indexB);
  }

  const int3 vert_tri_a = clmd->clothObject->vert_tris[indexA];
  const int3 vert_tri_b = clmd->clothObject->vert_tris[indexB];

  BLI_assert(cloth_bvh_selfcollision_is_active(clmd, clmd->clothObject, vert_tri_a, vert_tri_b));

  /* Compute distance and normal. */
  distance = compute_collision_point_tri_tri(verts1[vert_tri_a[0]].tx,
                                             verts1[vert_tri_a[1]].tx,
                                             verts1[vert_tri_a[2]].tx,
                                             verts1[vert_tri_b[0]].tx,
                                             verts1[vert_tri_b[1]].tx,
                                             verts1[vert_tri_b[2]].tx,
                                             false,
                                             false,
                                             pa,
                                             pb,
                                             vect);

  if ((distance <= (epsilon * 2.0f + ALMOST_ZERO)) && (len_squared_v3(vect) > ALMOST_ZERO)) {
    collpair[index].ap1 = vert_tri_a[0];
    collpair[index].ap2 = vert_tri_a[1];
    collpair[index].ap3 = vert_tri_a[2];

    collpair[index].bp1 = vert_tri_b[0];
    collpair[index].bp2 = vert_tri_b[1];
    collpair[index].bp3 = vert_tri_b[2];

    copy_v3_v3(collpair[index].pa, pa);
    copy_v3_v3(collpair[index].pb, pb);
    copy_v3_v3(collpair[index].vector, vect);

    normalize_v3_v3(collpair[index].normal, collpair[index].vector);

    collpair[index].distance = distance;
    collpair[index].flag = 0;

    data->collided = true;

    /* Compute barycentric coordinates for both collision points. */
    collision_compute_barycentric(pa,
                                  verts1[vert_tri_a[0]].tx,
                                  verts1[vert_tri_a[1]].tx,
                                  verts1[vert_tri_a[2]].tx,
                                  &collpair[index].aw1,
                                  &collpair[index].aw2,
                                  &collpair[index].aw3);

    collision_compute_barycentric(pb,
                                  verts1[vert_tri_b[0]].tx,
                                  verts1[vert_tri_b[1]].tx,
                                  verts1[vert_tri_b[2]].tx,
                                  &collpair[index].bw1,
                                  &collpair[index].bw2,
                                  &collpair[index].bw3);
  }
  else {
    collpair[index].flag = COLLISION_INACTIVE;
  }
}

static void hair_collision(void *__restrict userdata,
                           const int index,
                           const TaskParallelTLS *__restrict /*tls*/)
{
  ColDetectData *data = static_cast<ColDetectData *>(userdata);

  ClothModifierData *clmd = data->clmd;
  CollisionModifierData *collmd = data->collmd;
  CollPair *collpair = data->collisions;
  ClothVertex *verts1 = clmd->clothObject->verts;
  float distance = 0.0f;
  float epsilon1 = clmd->coll_parms->epsilon;
  float epsilon2 = BLI_bvhtree_get_epsilon(collmd->bvhtree);
  float pa[3], pb[3], vect[3];

  /* TODO: This is not efficient. Might be wise to instead build an array before iterating, to
   * avoid walking the list every time. */
  const int2 &edge_coll = reinterpret_cast<const int2 *>(
      clmd->clothObject->edges)[data->overlap[index].indexA];
  const int3 tri_coll = collmd->vert_tris[data->overlap[index].indexB];

  /* Compute distance and normal. */
  distance = compute_collision_point_edge_tri(verts1[edge_coll[0]].tx,
                                              verts1[edge_coll[1]].tx,
                                              collmd->current_x[tri_coll[0]],
                                              collmd->current_x[tri_coll[1]],
                                              collmd->current_x[tri_coll[2]],
                                              data->culling,
                                              data->use_normal,
                                              pa,
                                              pb,
                                              vect);

  if ((distance <= (epsilon1 + epsilon2 + ALMOST_ZERO)) && (len_squared_v3(vect) > ALMOST_ZERO)) {
    collpair[index].ap1 = edge_coll[0];
    collpair[index].ap2 = edge_coll[1];

    collpair[index].bp1 = tri_coll[0];
    collpair[index].bp2 = tri_coll[1];
    collpair[index].bp3 = tri_coll[2];

    copy_v3_v3(collpair[index].pa, pa);
    copy_v3_v3(collpair[index].pb, pb);
    copy_v3_v3(collpair[index].vector, vect);

    normalize_v3_v3(collpair[index].normal, collpair[index].vector);

    collpair[index].distance = distance;
    collpair[index].flag = 0;

    data->collided = true;

    /* Compute barycentric coordinates for the collision points. */
    collpair[index].aw2 = line_point_factor_v3(
        pa, verts1[edge_coll[0]].tx, verts1[edge_coll[1]].tx);

    collpair[index].aw1 = 1.0f - collpair[index].aw2;

    collision_compute_barycentric(pb,
                                  collmd->current_xnew[tri_coll[0]],
                                  collmd->current_xnew[tri_coll[1]],
                                  collmd->current_xnew[tri_coll[2]],
                                  &collpair[index].bw1,
                                  &collpair[index].bw2,
                                  &collpair[index].bw3);
  }
  else {
    collpair[index].flag = COLLISION_INACTIVE;
  }
}

static void add_collision_object(ListBaseT<CollisionRelation> *relations,
                                 Object *ob,
                                 int level,
                                 const ModifierType modifier_type)
{
  /* only get objects with collision modifier */
  ModifierData *cmd = BKE_modifiers_findby_type(ob, modifier_type);

  if (cmd) {
    CollisionRelation *relation = MEM_new_zeroed<CollisionRelation>(__func__);
    relation->ob = ob;
    BLI_addtail(relations, relation);
  }

  /* objects in dupli groups, one level only for now */
  /* TODO: this doesn't really work, we are not taking into account the
   * dupli transforms and can get objects in the list multiple times. */
  if (ob->instance_collection && level == 0) {
    Collection *collection = ob->instance_collection;

    /* add objects */
    FOREACH_COLLECTION_OBJECT_RECURSIVE_BEGIN (collection, object) {
      add_collision_object(relations, object, level + 1, modifier_type);
    }
    FOREACH_COLLECTION_OBJECT_RECURSIVE_END;
  }
}

ListBaseT<CollisionRelation> *BKE_collision_relations_create(Depsgraph *depsgraph,
                                                             Collection *collection,
                                                             uint modifier_type)
{
  const Scene *scene = DEG_get_input_scene(depsgraph);
  ViewLayer *view_layer = DEG_get_input_view_layer(depsgraph);
  Base *base = BKE_collection_or_layer_objects(
      *DEG_get_bmain(depsgraph), scene, view_layer, collection);
  const bool for_render = (DEG_get_mode(depsgraph) == DAG_EVAL_RENDER);
  const int base_flag = (for_render) ? BASE_ENABLED_RENDER : BASE_ENABLED_VIEWPORT;

  ListBaseT<CollisionRelation> *relations = MEM_new_zeroed<ListBaseT<CollisionRelation>>(__func__);

  for (; base; base = base->next) {
    if (base->flag & base_flag) {
      add_collision_object(relations, base->object, 0, ModifierType(modifier_type));
    }
  }

  return relations;
}

void BKE_collision_relations_free(ListBaseT<CollisionRelation> *relations)
{
  if (relations) {
    relations->free_no_destruct();
    MEM_delete(relations);
  }
}

Object **BKE_collision_objects_create(Depsgraph *depsgraph,
                                      Object *self,
                                      Collection *collection,
                                      uint *numcollobj,
                                      uint modifier_type)
{
  ListBaseT<CollisionRelation> *relations = DEG_get_collision_relations(
      depsgraph, collection, modifier_type);

  if (!relations) {
    *numcollobj = 0;
    return nullptr;
  }

  int maxnum = relations->count();
  int num = 0;
  Object **objects = MEM_new_array_zeroed<Object *>(maxnum, __func__);

  for (CollisionRelation &relation : *relations) {
    /* Get evaluated object. */
    Object *ob = DEG_get_evaluated(depsgraph, relation.ob);

    if (modifier_type == eModifierType_Collision && !(ob->pd && ob->pd->deflect)) {
      continue;
    }

    if (ob != self) {
      objects[num] = ob;
      num++;
    }
  }

  if (num == 0) {
    MEM_delete(objects);
    objects = nullptr;
  }

  *numcollobj = num;
  return objects;
}

void BKE_collision_objects_free(Object **objects)
{
  if (objects) {
    MEM_delete(objects);
  }
}

ListBaseT<ColliderCache> *BKE_collider_cache_create(Depsgraph *depsgraph,
                                                    Object *self,
                                                    Collection *collection)
{
  ListBaseT<CollisionRelation> *relations = DEG_get_collision_relations(
      depsgraph, collection, eModifierType_Collision);
  ListBaseT<ColliderCache> *cache = nullptr;

  if (!relations) {
    return nullptr;
  }

  for (CollisionRelation &relation : *relations) {
    /* Get evaluated object. */
    Object *ob = DEG_get_evaluated(depsgraph, relation.ob);

    if (ob == self) {
      continue;
    }

    CollisionModifierData *cmd = reinterpret_cast<CollisionModifierData *>(
        BKE_modifiers_findby_type(ob, eModifierType_Collision));
    if (cmd && cmd->bvhtree) {
      if (cache == nullptr) {
        cache = MEM_new_zeroed<ListBaseT<ColliderCache>>(__func__);
      }

      ColliderCache *col = MEM_new_zeroed<ColliderCache>(__func__);
      col->ob = ob;
      col->collmd = cmd;
      /* make sure collider is properly set up */
      collision_move_object(cmd, 1.0, 0.0, true);
      BLI_addtail(cache, col);
    }
  }

  return cache;
}

void BKE_collider_cache_free(ListBaseT<ColliderCache> **colliders)
{
  if (*colliders) {
    BLI_freelistN(*colliders);
    MEM_delete(*colliders);
    *colliders = nullptr;
  }
}

static bool cloth_bvh_objcollisions_nearcheck(ClothModifierData *clmd,
                                              CollisionModifierData *collmd,
                                              CollPair **collisions,
                                              int numresult,
                                              BVHTreeOverlap *overlap,
                                              bool culling,
                                              bool use_normal)
{
  const bool is_hair = (clmd->hairdata != nullptr);
  *collisions = MEM_new_array_uninitialized<CollPair>(size_t(numresult), "collision array");

  ColDetectData data{};
  data.clmd = clmd;
  data.collmd = collmd;
  data.overlap = overlap;
  data.collisions = *collisions;
  data.culling = culling;
  data.use_normal = use_normal;
  data.collided = false;

  TaskParallelSettings settings;
  BLI_parallel_range_settings_defaults(&settings);
  settings.use_threading = true;
  BLI_task_parallel_range(
      0, numresult, &data, is_hair ? hair_collision : cloth_collision, &settings);

  return data.collided;
}

static bool cloth_bvh_selfcollisions_nearcheck(ClothModifierData *clmd,
                                               CollPair *collisions,
                                               int numresult,
                                               BVHTreeOverlap *overlap)
{
  SelfColDetectData data{};
  data.clmd = clmd;
  data.overlap = overlap;
  data.collisions = collisions;
  data.collided = false;

  TaskParallelSettings settings;
  BLI_parallel_range_settings_defaults(&settings);
  settings.use_threading = true;
  BLI_task_parallel_range(0, numresult, &data, cloth_selfcollision, &settings);

  return data.collided;
}

static int cloth_bvh_objcollisions_resolve(ClothModifierData *clmd,
                                           Object **collobjs,
                                           CollisionModifierData **samples,
                                           CollPair **collisions,
                                           uint *collision_counts,
                                           const uint numcollobj,
                                           const float dt)
{
  Cloth *cloth = clmd->clothObject;
  int i = 0, j = 0, mvert_num = 0;
  ClothVertex *verts = nullptr;
  int ret = 0;
  int result = 0;

  mvert_num = clmd->clothObject->mvert_num;
  verts = cloth->verts;

  result = 1;

  for (j = 0; j < 2; j++) {
    result = 0;

    for (i = 0; i < numcollobj; i++) {
      Object *collob = collobjs[i];
      CollisionModifierData *collmd = samples[i];

      if (collmd->bvhtree) {
        result += cloth_collision_response_static(
            clmd, collmd, collob, collisions[i], collision_counts[i], dt);
      }
    }

    /* Apply impulses in parallel. */
    if (result) {
      for (i = 0; i < mvert_num; i++) {
        /* Calculate "velocities" (just `xnew = xold + v`; no `dt` in `v`). */
        if (verts[i].impulse_count) {
          add_v3_v3(verts[i].tv, verts[i].impulse);
          add_v3_v3(verts[i].dcvel, verts[i].impulse);
          zero_v3(verts[i].impulse);
          verts[i].impulse_count = 0;

          ret++;
        }
      }
    }
    else {
      break;
    }
  }
  return ret;
}

static int cloth_bvh_selfcollisions_resolve(ClothModifierData *clmd,
                                            CollPair *collisions,
                                            int collision_count,
                                            const float dt)
{
  Cloth *cloth = clmd->clothObject;
  int i = 0, j = 0, mvert_num = 0;
  ClothVertex *verts = nullptr;
  int ret = 0;
  int result = 0;

  mvert_num = clmd->clothObject->mvert_num;
  verts = cloth->verts;

  for (j = 0; j < 2; j++) {
    result = 0;

    result += cloth_selfcollision_response_static(clmd, collisions, collision_count, dt);

    /* Apply impulses in parallel. */
    if (result) {
      for (i = 0; i < mvert_num; i++) {
        if (verts[i].impulse_count) {
          // VECADDMUL ( verts[i].tv, verts[i].impulse, 1.0f / verts[i].impulse_count );
          add_v3_v3(verts[i].tv, verts[i].impulse);
          add_v3_v3(verts[i].dcvel, verts[i].impulse);
          zero_v3(verts[i].impulse);
          verts[i].impulse_count = 0;

          ret++;
        }
      }
    }

    if (!result) {
      break;
    }
  }
  return ret;
}

static bool cloth_bvh_obj_overlap_cb(void *userdata, int index_a, int /*index_b*/, int /*thread*/)
{
  ClothModifierData *clmd = static_cast<ClothModifierData *>(userdata);
  Cloth *clothObject = clmd->clothObject;
  const int3 tri_a = clothObject->vert_tris[index_a];

  return cloth_bvh_collision_is_active(clmd, clothObject, tri_a);
}

static bool cloth_bvh_self_overlap_cb(void *userdata, int index_a, int index_b, int /*thread*/)
{
  /* This shouldn't happen, but just in case. Note that equal combinations
   * (eg. (0,1) & (1,0)) would be filtered out by BLI_bvhtree_overlap_self. */
  if (index_a != index_b) {
    ClothModifierData *clmd = static_cast<ClothModifierData *>(userdata);
    Cloth *clothObject = clmd->clothObject;
    const int3 tri_a = clothObject->vert_tris[index_a];
    const int3 tri_b = clothObject->vert_tris[index_b];

    if (cloth_bvh_selfcollision_is_active(clmd, clothObject, tri_a, tri_b)) {
      return true;
    }
  }
  return false;
}

struct FrameCollider {
  CollisionModifierData sample{};
  Array<float3> positions, displacements;
  std::unique_ptr<BVHTree, BVHTreeDeleter> swept_tree;
  float3 region_min, region_max;
  bool has_region = false;

  explicit FrameCollider(const CollisionModifierData &src)
      : positions(src.mvert_num), displacements(src.mvert_num)
  {
    sample.vert_tris = src.vert_tris;
    sample.current_xnew = reinterpret_cast<float (*)[3]>(positions.data());
    sample.current_v = reinterpret_cast<float (*)[3]>(displacements.data());
    if (src.is_static) {
      sample.bvhtree = src.bvhtree;
      for (int i : positions.index_range()) {
        positions[i] = float3(src.xnew[i]);
        displacements[i] = float3(0);
      }
    }
  }

  void update(const CollisionModifierData &src, const BVHTree *cloth, float step, float dt)
  {
    if (src.is_static) {
      return;
    }
    float3 lo, hi;
    BLI_bvhtree_get_bounding_box(cloth, lo, hi);
    const float epsilon = BLI_bvhtree_get_epsilon(src.bvhtree);
    lo -= float3(epsilon);
    hi += float3(epsilon);
    if (!has_region || math::reduce_min(lo - region_min) < 0 ||
        math::reduce_min(region_max - hi) < 0)
    {
      const float3 margin = (hi - lo) * .25f + float3(epsilon);
      region_min = lo - margin;
      region_max = hi + margin;
      has_region = true;
      Vector<int> faces;
      for (int i = 0; i < int(src.tri_num); i++) {
        float3 tmin(FLT_MAX), tmax(-FLT_MAX);
        for (int j = 0; j < 3; j++) {
          const int v = src.vert_tris[i][j];
          tmin = math::min(tmin, math::min(float3(src.x[v]), float3(src.xnew[v])));
          tmax = math::max(tmax, math::max(float3(src.x[v]), float3(src.xnew[v])));
        }
        if (math::reduce_min(tmax - region_min) >= 0 && math::reduce_min(region_max - tmin) >= 0) {
          faces.append(i);
        }
      }
      swept_tree.reset();
      if (!faces.is_empty()) {
        swept_tree.reset(BLI_bvhtree_new(faces.size(), epsilon, 4, 26));
        for (const int i : faces) {
          float co[6][3];
          for (int j = 0; j < 3; j++) {
            const int v = src.vert_tris[i][j];
            copy_v3_v3(co[j], src.x[v]);
            copy_v3_v3(co[j + 3], src.xnew[v]);
          }
          BLI_bvhtree_insert(swept_tree.get(), i, co[0], 6);
        }
        BLI_bvhtree_balance(swept_tree.get());
      }
      sample.bvhtree = swept_tree.get();
    }
    if (sample.bvhtree) {
      for (int i : positions.index_range()) {
        const float3 start(src.x[i]), motion = float3(src.xnew[i]) - start;
        positions[i] = start + (step + dt) * motion;
        displacements[i] = dt * motion;
      }
    }
  }
};

struct ClothCollisionFrame::Impl {
  Map<CollisionModifierData *, std::unique_ptr<FrameCollider>> colliders;
};

ClothCollisionFrame::ClothCollisionFrame() : impl(std::make_unique<Impl>()) {}
ClothCollisionFrame::~ClothCollisionFrame() = default;

/* Proxy cloth stores its independent capsule list on the display mesh. Only read
 * evaluated pose and property data here; no collider Object or Mesh is needed. */
const IDProperty *cloth_proxy_settings(Object *object, const ClothModifierData *clmd)
{
  const IDProperty *cfg = IDP_GetPropertyFromGroup_null(object->id.system_properties, "proxy_cloth");
  const IDProperty *uid = IDP_GetPropertyFromGroup_null(cfg, "modifier_uid");
  return uid && uid->type == IDP_INT && IDP_int_get(uid) == clmd->modifier.persistent_uid ? cfg : nullptr;
}

static Object *cloth_capsule_owner(Object *proxy, const ClothModifierData *clmd)
{
  if (cloth_proxy_settings(proxy, clmd)) {
    return proxy;
  }
  if (!proxy->parent) {
    return nullptr;
  }
  const IDProperty *role = IDP_GetPropertyFromGroup_null(proxy->id.properties,
                                                         "_xblender_proxy_cloth");
  return role && role->type == IDP_STRING && STREQ(IDP_string_get(role), "proxy") ? proxy->parent :
                                                                                    nullptr;
}

static Object *cloth_capsule_rig(Object &owner)
{
  const IDProperty *settings = IDP_GetPropertyFromGroup_null(owner.id.system_properties,
                                                             "proxy_cloth");
  const IDProperty *rig = IDP_GetPropertyFromGroup_null(settings, "capsule_armature");
  if (!rig || rig->type != IDP_ID || !IDP_ID_get(rig) || GS(IDP_ID_get(rig)->name) != ID_OB) {
    return nullptr;
  }
  Object *object = reinterpret_cast<Object *>(IDP_ID_get(rig));
  return object->type == OB_ARMATURE ? object : nullptr;
}

void cloth_capsule_dependencies(DepsNodeHandle *node, Object *proxy, const ClothModifierData *clmd)
{
  if (Object *owner = cloth_capsule_owner(proxy, clmd)) {
    DEG_add_object_pointcache_relation(
        node, owner, DEG_OB_COMP_PARAMETERS, "Cloth Capsule Settings");
    if (Object *rig = cloth_capsule_rig(*owner)) {
      DEG_add_object_pointcache_relation(
          node, rig, DEG_OB_COMP_TRANSFORM, "Cloth Capsule Armature");
      DEG_add_object_pointcache_relation(node, rig, DEG_OB_COMP_EVAL_POSE, "Cloth Capsule Bones");
    }
  }
}

static bool read_cloth_capsule(const IDProperty &col,
                               Object &owner,
                               Object *rig,
                               ClothCapsule &out)
{
  const auto field = [&](const char *key) { return IDP_GetPropertyFromGroup(&col, key); };
  const auto number = [&](const char *key, float fallback) {
    const IDProperty *p = field(key);
    return p ? IDP_coerce_to_float_or_zero(p) : fallback;
  };
  const auto str = [&](const char *key) {
    const IDProperty *p = field(key);
    return p && p->type == IDP_STRING ? IDP_string_get(p) : "";
  };
  float4x4 base = owner.object_to_world();
  float3 axis(0, 1, 0);
  float height = 0.2f;
  if (rig || str("bone")[0]) {
    if (!rig || !rig->pose) {
      return false;
    }
    const bPoseChannel *joint = BKE_pose_channel_find_name(rig->pose, str("bone"));
    const char *end_name = str("end");
    const bPoseChannel *end = end_name[0] ? BKE_pose_channel_find_name(rig->pose, end_name) :
                                            nullptr;
    if (!joint || (end_name[0] && !end)) {
      return false;
    }
    base = rig->object_to_world() * float4x4(joint->pose_mat);
    const float3 segment = math::transform_point(rig->object_to_world(),
                                                 float3(end ? end->pose_head : joint->pose_tail)) -
                           base.location();
    axis = math::normalize_and_get_length(segment, height);
  }
  float rotation[4], inverse[4];
  mat4_to_quat(rotation, base.ptr());
  invert_qt_qt(inverse, rotation);
  if (rig && height > 0) {
    mul_qt_v3(inverse, axis);
  }
  else {
    axis = float3(0, 1, 0);
  }
  if (const IDProperty *q = field("axis_rotation");
      q && q->type == IDP_ARRAY && q->subtype == IDP_FLOAT && q->len == 4)
  {
    float turn[4];
    normalize_qt_qt(turn, IDP_array_float_get(q));
    mul_qt_v3(turn, axis);
  }
  mul_qt_v3(rotation, axis);
  float3 offset(0);
  if (const IDProperty *p = field("offset");
      p && p->type == IDP_ARRAY && p->subtype == IDP_FLOAT && p->len == 3)
  {
    offset = float3(IDP_array_float_get(p));
  }
  out.a = math::transform_point(base, offset);
  out.b = out.a + axis * number("cylinder_height", height);
  out.ra = number("radius", .15f);
  const IDProperty *separate = field("separate_radii");
  out.rb = separate && IDP_coerce_to_int_or_zero(separate) ? number("radius_b", out.ra) : out.ra;
  out.key = get_default_hash(StringRef(str("collider_id")));
  return true;
}

static void cloth_capsule_push(ClothVertex &vert, const float3 &correction)
{
  add_v3_v3(vert.tx, correction);
  add_v3_v3(vert.tv, correction);
  add_v3_v3(vert.dcvel, correction);
}

/* A narrow capsule can support the middle of a coarse face without touching any
 * of its vertices. Minimize distance to the triangle minus the interpolated radius
 * along the shaft. This function is convex, including across face/edge boundaries. */
static bool capsule_face_contact(Cloth &cloth,
                                 const int3 tri,
                                 const float3 a,
                                 const float3 b,
                                 const float ra,
                                 const float rb,
                                 const float3 low,
                                 const float3 high)
{
  ClothVertex &v0 = cloth.verts[tri[0]], &v1 = cloth.verts[tri[1]], &v2 = cloth.verts[tri[2]];
  const int fixed = CLOTH_VERT_FLAG_PINNED | CLOTH_VERT_FLAG_NOOBJCOLL;
  if ((v0.flags & v1.flags & v2.flags & fixed) != 0 ||
      ((v0.flags | v1.flags | v2.flags) & CLOTH_VERT_FLAG_NOOBJCOLL))
  {
    return false;
  }
  const float3 p0(v0.tx), p1(v1.tx), p2(v2.tx);
  for (int dim = 0; dim < 3; dim++) {
    if (std::min({p0[dim], p1[dim], p2[dim]}) > high[dim] ||
        std::max({p0[dim], p1[dim], p2[dim]}) < low[dim])
    {
      return false;
    }
  }
  if (math::length_squared(math::cross(p1 - p0, p2 - p0)) < 1e-24f) {
    return false;
  }
  const float3 ab = b - a;
  const float growth = rb - ra;
  float3 weights, normal;
  float distance;
  auto derivative = [&](float t) {
    const float3 center = a + t * ab;
    float3 point;
    closest_on_tri_to_point_v3(point, weights, center, p0, p1, p2);
    normal = math::normalize_and_get_length(point - center, distance);
    return -math::dot(normal, ab) - growth;
  };
  float t = 0;
  if (derivative(0) < 0.f) {
    t = 1.f;
    if (derivative(1) > 0.f) {
      float left = 0, right = 1;
      for (int j = 0; j < 14; j++) {
        t = (left + right) * .5f;
        if (derivative(t) > 0) {
          right = t;
        }
        else {
          left = t;
        }
      }
    }
  }
  const float depth = ra + t * growth - distance;
  if (depth < 1e-6f) {
    return false;
  }
  if (distance < 1e-7f) {
    normal = math::normalize(math::cross(p1 - p0, p2 - p0));
    const float3 old = weights.x * float3(v0.txold) + weights.y * float3(v1.txold) +
                       weights.z * float3(v2.txold);
    if (math::dot(normal, old - (a + t * ab)) < 0) {
      normal = -normal;
    }
  }
  float3 factors;
  for (int k = 0; k < 3; k++) {
    const ClothVertex &v = cloth.verts[tri[k]];
    factors[k] = (v.flags & fixed) ? 0.f : weights[k] / std::max(v.mass, 1e-6f);
  }
  const float denominator = math::dot(weights, factors);
  if (denominator < 1e-8f) {
    return false;
  }
  for (int k = 0; k < 3; k++) {
    cloth_capsule_push(cloth.verts[tri[k]], normal * (depth * factors[k] / denominator));
  }
  return true;
}

static bool solve_cloth_capsules(Object *proxy,
                                 ClothModifierData *clmd,
                                 float frame,
                                 float fraction)
{
  Object *owner = cloth_capsule_owner(proxy, clmd);
  if (!owner) {
    return false;
  }
  Cloth &cloth = *clmd->clothObject;
  ClothCapsuleMotion &motion = cloth.capsule_motion;
  if (motion.frame != frame) {
    motion.previous = std::move(motion.current);
    motion.current.clear();
    if (frame != motion.frame + 1) {
      motion.previous.clear();
    }
    motion.frame = frame;
    const IDProperty *list = IDP_GetPropertyFromGroup_null(owner->id.system_properties,
                                                           "proxy_cloth_capsules");
    if (list && list->type == IDP_IDPARRAY) {
      Object *rig = cloth_capsule_rig(*owner);
      for (const IDProperty &entry : Span(IDP_property_array_get(list), list->len)) {
        ClothCapsule shape;
        if (read_cloth_capsule(entry, *owner, rig, shape)) {
          motion.current.append(shape);
        }
      }
    }
  }
  bool collided = false;
  for (const int i : motion.current.index_range()) {
    const ClothCapsule &next = motion.current[i];
    const ClothCapsule &prev = i < motion.previous.size() && motion.previous[i].key == next.key ?
                                   motion.previous[i] :
                                   next;
    const float3 a = math::interpolate(prev.a, next.a, fraction);
    const float3 b = math::interpolate(prev.b, next.b, fraction);
    const float ra = math::interpolate(prev.ra, next.ra, fraction) + clmd->coll_parms->epsilon;
    const float rb = math::interpolate(prev.rb, next.rb, fraction) + clmd->coll_parms->epsilon;
    const float3 ab = b - a;
    float length;
    const float3 axis = math::normalize_and_get_length(ab, length);
    const float growth = rb - ra;
    const bool sphere = length <= std::abs(growth) + 1e-8f;
    const float slope = sphere ? 0.f : growth / std::sqrt(length * length - growth * growth);
    const float3 low = math::min(a - ra, b - rb), high = math::max(a + ra, b + rb);
    for (ClothVertex &v : MutableSpan(cloth.verts, cloth.mvert_num)) {
      if (v.flags & (CLOTH_VERT_FLAG_PINNED | CLOTH_VERT_FLAG_NOOBJCOLL)) {
        continue;
      }
      const float3 p(v.tx);
      if (p.x < low.x || p.y < low.y || p.z < low.z || p.x > high.x || p.y > high.y ||
          p.z > high.z)
      {
        continue;
      }
      const float h = math::dot(p - a, axis);
      const float radial = math::length(p - a - h * axis);
      const float t = sphere ? float(rb > ra) :
                               std::clamp((h + radial * slope) / length, 0.f, 1.f);
      const float3 center = a + t * ab;
      float distance;
      float3 normal = math::normalize_and_get_length(p - center, distance);
      const float depth = ra + growth * t - distance;
      if (depth <= 0) {
        continue;
      }
      if (distance < 1e-8f) {
        normal = math::normalize(float3(v.txold) - center);
        if (math::is_zero(normal)) {
          normal = sphere ? float3(0, 0, 1) : math::normalize(math::orthogonal(axis));
        }
      }
      cloth_capsule_push(v, normal * depth);
      collided = true;
    }
    for (const int3 tri : Span(cloth.vert_tris, cloth.primitive_num)) {
      collided |= capsule_face_contact(cloth, tri, a, b, ra, rb, low, high);
    }
  }
  return collided;
}

static int cloth_contacts(Depsgraph *depsgraph,
                          Object *ob,
                          ClothModifierData *clmd,
                          float step,
                          float dt,
                          ClothCollisionFrame::Impl *frame)
{
  Cloth *cloth = clmd->clothObject;
  BVHTree *cloth_bvh = cloth->bvhtree;
  uint i = 0, mvert_num = 0;
  int rounds = 0;
  ClothVertex *verts = nullptr;
  int ret = 0, ret2 = 0;
  Object **collobjs = nullptr;
  Vector<CollisionModifierData *> samples;
  uint numcollobj = 0;
  uint *coll_counts_obj = nullptr;
  BVHTreeOverlap **overlap_obj = nullptr;
  uint coll_count_self = 0;
  BVHTreeOverlap *overlap_self = nullptr;
  bool bvh_updated = false;

  if ((clmd->sim_parms->flags & CLOTH_SIMSETTINGS_FLAG_COLLOBJ) || cloth_bvh == nullptr) {
    return 0;
  }

  verts = cloth->verts;
  mvert_num = cloth->mvert_num;

  if (clmd->coll_parms->flags & CLOTH_COLLSETTINGS_FLAG_ENABLED) {
    bvhtree_update_from_cloth(clmd, false, false);
    bvh_updated = true;

    /* Enable self collision if this is a hair sim */
    const bool is_hair = (clmd->hairdata != nullptr);

    collobjs = BKE_collision_objects_create(depsgraph,
                                            is_hair ? nullptr : ob,
                                            clmd->coll_parms->group,
                                            &numcollobj,
                                            eModifierType_Collision);

    if (collobjs) {
      coll_counts_obj = MEM_new_array_zeroed<uint>(numcollobj, "CollCounts");
      overlap_obj = MEM_new_array_zeroed<BVHTreeOverlap *>(numcollobj, "BVHOverlap");

      for (i = 0; i < numcollobj; i++) {
        Object *collob = collobjs[i];
        CollisionModifierData *collmd = reinterpret_cast<CollisionModifierData *>(
            BKE_modifiers_findby_type(collob, eModifierType_Collision));

        if (frame && collmd->bvhtree) {
          auto &entry = frame->colliders.lookup_or_add_cb(
              collmd, [&]() { return std::make_unique<FrameCollider>(*collmd); });
          entry->update(*collmd, cloth_bvh, step, dt);
          collmd = &entry->sample;
        }
        samples.append(collmd);
        if (!collmd->bvhtree) {
          continue;
        }

        /* Move object to position (step) in time. */
        if (!frame) {
          collision_move_object(collmd, step + dt, step, false);
        }

        overlap_obj[i] = BLI_bvhtree_overlap(cloth_bvh,
                                             collmd->bvhtree,
                                             &coll_counts_obj[i],
                                             is_hair ? nullptr : cloth_bvh_obj_overlap_cb,
                                             clmd);
      }
    }
  }

  if (clmd->coll_parms->flags & CLOTH_COLLSETTINGS_FLAG_SELF) {
    if (cloth->bvhselftree != cloth->bvhtree || !bvh_updated) {
      bvhtree_update_from_cloth(clmd, false, true);
    }

    overlap_self = BLI_bvhtree_overlap_self(
        cloth->bvhselftree, &coll_count_self, cloth_bvh_self_overlap_cb, clmd);
  }

  do {
    ret2 = 0;

    /* Object collisions. */
    if ((clmd->coll_parms->flags & CLOTH_COLLSETTINGS_FLAG_ENABLED) && collobjs) {
      CollPair **collisions;
      bool collided = false;

      collisions = MEM_new_array_zeroed<CollPair *>(numcollobj, "CollPair");

      for (i = 0; i < numcollobj; i++) {
        Object *collob = collobjs[i];
        CollisionModifierData *collmd = samples[i];

        if (!collmd->bvhtree) {
          continue;
        }

        if (coll_counts_obj[i] && overlap_obj[i]) {
          collided = cloth_bvh_objcollisions_nearcheck(
                         clmd,
                         collmd,
                         &collisions[i],
                         coll_counts_obj[i],
                         overlap_obj[i],
                         (collob->pd->flag & PFIELD_CLOTH_USE_CULLING),
                         (collob->pd->flag & PFIELD_CLOTH_USE_NORMAL)) ||
                     collided;
        }
      }

      if (collided) {
        ret += cloth_bvh_objcollisions_resolve(
            clmd, collobjs, samples.data(), collisions, coll_counts_obj, numcollobj, dt);
        ret2 += ret;
      }

      for (i = 0; i < numcollobj; i++) {
        MEM_SAFE_DELETE(collisions[i]);
      }

      MEM_delete(collisions);
    }

    /* Self collisions. */
    if (clmd->coll_parms->flags & CLOTH_COLLSETTINGS_FLAG_SELF) {
      CollPair *collisions = nullptr;

      verts = cloth->verts;
      mvert_num = cloth->mvert_num;

      if (cloth->bvhselftree) {
        if (coll_count_self && overlap_self) {
          collisions = MEM_new_array_uninitialized<CollPair>(coll_count_self, "collision array");

          if (cloth_bvh_selfcollisions_nearcheck(clmd, collisions, coll_count_self, overlap_self))
          {
            ret += cloth_bvh_selfcollisions_resolve(clmd, collisions, coll_count_self, dt);
            ret2 += ret;
          }
        }
      }

      MEM_SAFE_DELETE(collisions);
    }

    /* Apply all collision resolution. */
    if (ret2) {
      for (i = 0; i < mvert_num; i++) {
        if (clmd->sim_parms->vgroup_mass > 0) {
          if (verts[i].flags & CLOTH_VERT_FLAG_PINNED) {
            continue;
          }
        }

        add_v3_v3v3(verts[i].tx, verts[i].txold, verts[i].tv);
      }
    }

    rounds++;
  } while (ret2 && (clmd->coll_parms->loop_count > rounds));

  if (overlap_obj) {
    for (i = 0; i < numcollobj; i++) {
      MEM_SAFE_DELETE(overlap_obj[i]);
    }

    MEM_delete(overlap_obj);
  }

  MEM_SAFE_DELETE(coll_counts_obj);

  MEM_SAFE_DELETE(overlap_self);

  BKE_collision_objects_free(collobjs);

  if ((clmd->coll_parms->flags & CLOTH_COLLSETTINGS_FLAG_ENABLED) &&
      solve_cloth_capsules(ob, clmd, cloth_preview_time(clmd, DEG_get_ctime(depsgraph)), step + dt)) {
    ret = 1;
  }
  return std::min(ret, 1);
}

int cloth_bvh_collision(
    Depsgraph *depsgraph, Object *ob, ClothModifierData *clmd, float step, float dt)
{
  return cloth_contacts(depsgraph, ob, clmd, step, dt, nullptr);
}

bool ClothCollisionFrame::solve(
    Depsgraph *depsgraph, Object *ob, ClothModifierData *clmd, float step, float dt)
{
  return cloth_contacts(depsgraph, ob, clmd, step, dt, impl.get()) != 0;
}

BLI_INLINE void max_v3_v3v3(float r[3], const float a[3], const float b[3])
{
  r[0] = max_ff(a[0], b[0]);
  r[1] = max_ff(a[1], b[1]);
  r[2] = max_ff(a[2], b[2]);
}

void collision_get_collider_velocity(float vel_old[3],
                                     float vel_new[3],
                                     CollisionModifierData *collmd,
                                     CollPair *collpair)
{
  float u1, u2, u3;

  /* compute barycentric coordinates */
  collision_compute_barycentric(collpair->pb,
                                collmd->current_x[collpair->bp1],
                                collmd->current_x[collpair->bp2],
                                collmd->current_x[collpair->bp3],
                                &u1,
                                &u2,
                                &u3);

  collision_interpolateOnTriangle(vel_new,
                                  collmd->current_v[collpair->bp1],
                                  collmd->current_v[collpair->bp2],
                                  collmd->current_v[collpair->bp3],
                                  u1,
                                  u2,
                                  u3);
  /* XXX assume constant velocity of the collider for now */
  copy_v3_v3(vel_old, vel_new);
}

}  // namespace blender
