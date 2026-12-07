/* SPDX-FileCopyrightText: 2013 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup depsgraph
 *
 * Core routines for how the Depsgraph works.
 */

#include "intern/eval/deg_eval_flush.h"

#include <algorithm>
#include <deque>

#include "BLI_listbase.hh"
#include "BLI_task_c.hh"
#include "BLI_utildefines.hh"

#include "BKE_global.hh"
#include "BKE_idprop.hh"
#include "BKE_key.hh"
#include "BKE_mesh_types.hh"
#include "BKE_object.hh"
#include "BKE_scene.hh"

#include "DRW_engine.hh"
#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_debug.hh"

#include "intern/debug/deg_debug.h"
#include "intern/depsgraph.hh"
#include "intern/depsgraph_relation.hh"
#include "intern/depsgraph_update.hh"
#include "intern/node/deg_node.hh"
#include "intern/node/deg_node_component.hh"
#include "intern/node/deg_node_factory.hh"
#include "intern/node/deg_node_id.hh"
#include "intern/node/deg_node_operation.hh"
#include "intern/node/deg_node_time.hh"

#include "intern/eval/deg_eval_copy_on_write.h"

/* Invalidate data-block data when update is flushed on it.
 *
 * The idea of this is to help catching cases when area is accessing data which
 * is not yet evaluated, which could happen due to missing relations. The issue
 * is that usually that data will be kept from previous frame, and it looks to
 * be plausible.
 *
 * This ensures that data does not look plausible, making it much easier to
 * catch usage of invalid state. */
#undef INVALIDATE_ON_FLUSH

namespace blender::deg {

enum {
  ID_STATE_NONE = 0,
  ID_STATE_MODIFIED = 1,
};

enum {
  COMPONENT_STATE_NONE = 0,
  COMPONENT_STATE_SCHEDULED = 1,
  COMPONENT_STATE_DONE = 2,
  COMPONENT_STATE_PARTIAL = 3,
};

using FlushQueue = std::deque<OperationNode *>;

namespace {

void flush_init_id_node_func(void *__restrict data_v,
                             const int i,
                             const TaskParallelTLS *__restrict /*tls*/)
{
  Depsgraph *graph = static_cast<Depsgraph *>(data_v);
  IDNode *id_node = graph->id_nodes[i];
  id_node->custom_flags = ID_STATE_NONE;
  for (ComponentNode *comp_node : id_node->components.values()) {
    comp_node->custom_flags = COMPONENT_STATE_NONE;
  }
}

inline void flush_prepare(Depsgraph *graph)
{
  for (OperationNode *node : graph->operations) {
    node->scheduled = false;
  }

  {
    const int num_id_nodes = graph->id_nodes.size();
    TaskParallelSettings settings;
    BLI_parallel_range_settings_defaults(&settings);
    settings.min_iter_per_thread = 1024;
    BLI_task_parallel_range(0, num_id_nodes, graph, flush_init_id_node_func, &settings);
  }
}

inline void flush_schedule_entrypoints(Depsgraph *graph, FlushQueue *queue)
{
  for (OperationNode *op_node : graph->entry_tags) {
    queue->push_back(op_node);
    op_node->scheduled = true;
    DEG_DEBUG_PRINTF((::blender::Depsgraph *)graph,
                     EVAL,
                     "Operation is entry point for update: %s\n",
                     op_node->identifier().c_str());
  }
}

inline void flush_handle_id_node(IDNode *id_node)
{
  id_node->custom_flags = ID_STATE_MODIFIED;
}

/* TODO(sergey): We can reduce number of arguments here. */
inline void flush_handle_component_node(IDNode *id_node,
                                        ComponentNode *comp_node,
                                        FlushQueue *queue,
                                        const OperationNode *op_node,
                                        const IDProperty *fk_names)
{
  /* We only handle component once. */
  if (comp_node->custom_flags == COMPONENT_STATE_DONE) {
    return;
  }
  /* A private rotation-only sample on unconstrained FK twigs already has direct
   * relations to their constraints, children and consumers. Evaluate the pose
   * outputs they reach without turning a completion event into a whole-rig
   * invalidation. A real pose-init/IK input can still promote this to a full update. */
  if (fk_names && comp_node->type == NodeType::EVAL_POSE &&
      ELEM(op_node->opcode, OperationCode::POSE_DONE, OperationCode::POSE_CLEANUP))
  {
    if (comp_node->custom_flags == COMPONENT_STATE_NONE) {
      comp_node->custom_flags = COMPONENT_STATE_PARTIAL;
    }
    return;
  }
  if (fk_names && comp_node->type == NodeType::EVAL_POSE) {
    /* An indirect consumer (e.g. an IK target) needs the normal pose-wide setup. */
    OperationNode *init = comp_node->get_entry_operation();
    if (!init->scheduled) {
      init->scheduled = true;
      queue->push_front(init);
    }
  }
  comp_node->custom_flags = COMPONENT_STATE_DONE;
  /* Tag all required operations in component for update, unless this is a
   * special component where we don't want all operations to be tagged.
   *
   * TODO(sergey): Make this a more generic solution. */
  if (!ELEM(comp_node->type, NodeType::PARTICLE_SETTINGS, NodeType::PARTICLE_SYSTEM)) {
    const bool is_geometry_component = comp_node->type == NodeType::GEOMETRY;
    for (OperationNode *op : comp_node->operations) {
      /* Special case for the visibility operation in the geometry component.
       *
       * This operation is a part of the geometry component so that manual tag for geometry recalc
       * ensures that the visibility is re-evaluated. This operation is not to be re-evaluated when
       * an update is flushed to the geometry component via a time dependency or a driver targeting
       * a modifier. Skipping update in this case avoids CPU time unnecessarily spent looping over
       * modifiers and looking up operations by name in the visibility evaluation function. */
      if (is_geometry_component && op->opcode == OperationCode::VISIBILITY) {
        continue;
      }
      op->flag |= DEPSOP_FLAG_NEEDS_UPDATE;
    }
  }
  /* when some target changes bone, we might need to re-run the
   * whole IK solver, otherwise result might be unpredictable. */
  if (comp_node->type == NodeType::BONE &&
      !IDP_GetPropertyFromGroup_null(fk_names, comp_node->name)) {
    ComponentNode *pose_comp = id_node->find_component(NodeType::EVAL_POSE);
    BLI_assert(pose_comp != nullptr);
    if (ELEM(pose_comp->custom_flags, COMPONENT_STATE_NONE, COMPONENT_STATE_PARTIAL)) {
      queue->push_front(pose_comp->get_entry_operation());
      pose_comp->custom_flags = COMPONENT_STATE_SCHEDULED;
    }
  }
}

using MeshWeights = Map<const Mesh *, Set<StringRef>>;

/* Imported characters often retain the entire skeleton's group list on every material part.
 * Keep all scheduling relations. During a preview flush, inspect actual membership once per
 * original mesh. The cache ends with this flush, so adding a weight needs no graph rebuild. */
static bool mesh_uses_bone(MeshWeights &cache, const OperationNode &target, const StringRef bone)
{
  const Object *ob = id_cast<const Object *>(target.owner->owner->id_orig);
  const Mesh *mesh = id_cast<const Mesh *>(ob->data);
  if (mesh->runtime->edit_mesh || ob->mode != OB_MODE_OBJECT ||
      IDP_GetPropertyFromGroup_null(ob->id.properties, "_skin_modifier")) {
    return true;
  }
  const Set<StringRef> &names = cache.lookup_or_add_cb(mesh, [&]() {
    Array<bool> used(mesh->vertex_group_names.count(), false);
    for (const MDeformVert &dv : mesh->deform_verts()) {
      for (const MDeformWeight &weight : Span(dv.dw, dv.totweight)) {
        if (used.index_range().contains(weight.def_nr)) {
          used[weight.def_nr] = true;
        }
      }
    }
    Set<StringRef> result;
    for (const auto [i, group] : mesh->vertex_group_names.enumerate()) {
      if (used[i]) {
        result.add(group.name);
      }
    }
    return result;
  });
  return names.contains(bone);
}

/* An intermediate dynamics sample only needs evaluated bones: the solver reads the authored
 * pose or a parent stage between publications. Deforming every skinned surface for these
 * samples is wasted work. The final publication flushes through the same pose operations again
 * without this flag, so the skipped geometry is still evaluated before it is drawn. */
static bool is_skipped_pose_only_target(const OperationNode &target)
{
  if (target.owner->type != NodeType::GEOMETRY) {
    return false;
  }
  const ID *id = target.owner->owner->id_orig;
  return !(GS(id->name) == ID_OB && id_cast<const Object *>(id)->type == OB_ARMATURE);
}

/* A pose-only flush starts from an XBone preview input whose `_xbone_pose_only` holds the
 * simulated rig's session UID. Edits of that rig itself, such as dragging the character, may
 * share the flush. Returns the rig UID, or zero when anything else is being updated. */
static uint32_t pose_only_rig(const FlushQueue &queue)
{
  const ID *state = nullptr;
  uint32_t rig = 0;
  for (const OperationNode *op : queue) {
    const ID *id = op->owner->owner->id_orig;
    if (GS(id->name) != ID_OB || id_cast<const Object *>(id)->type != OB_EMPTY) {
      continue;
    }
    const IDProperty *prop = IDP_GetPropertyFromGroup_null(id->properties, "_xbone_pose_only");
    if (prop && prop->type == IDP_INT && IDP_int_get(prop) &&
        IDP_GetPropertyFromGroup_null(id->properties, "_xbone_pose_samples_v1"))
    {
      state = id;
      rig = uint32_t(IDP_int_get(prop));
      break;
    }
  }
  if (state == nullptr) {
    return 0;
  }
  for (const OperationNode *op : queue) {
    const ID *id = op->owner->owner->id_orig;
    if (id != state && id->session_uid != rig) {
      return 0;
    }
  }
  return rig;
}

/* Tag geometry that earlier pose-only flushes skipped. */
static void schedule_pose_only_deferred(Depsgraph *graph, FlushQueue *queue)
{
  for (IDNode *id_node : graph->id_nodes) {
    if (!graph->pose_only_deferred_geometry.contains(id_node->id_orig->session_uid)) {
      continue;
    }
    ComponentNode *geometry = id_node->find_component(NodeType::GEOMETRY);
    OperationNode *entry = geometry ? geometry->get_entry_operation() : nullptr;
    if (entry && !entry->scheduled) {
      entry->scheduled = true;
      queue->push_back(entry);
    }
  }
  graph->pose_only_deferred_geometry.clear();
}

/* Schedule the children for traversal, returning one directly to keep the queue small. */
inline OperationNode *flush_schedule_children(OperationNode *op_node,
                                              FlushQueue *queue,
                                              MeshWeights *weights,
                                              Set<uint32_t> *pose_only_deferred)
{
  if (op_node->flag & DEPSOP_FLAG_USER_MODIFIED) {
    ComponentNode *component_node = op_node->owner;
    component_node->is_user_modified = true;
    component_node->owner->is_user_modified = true;
  }

  OperationNode *result = nullptr;
  for (Relation *rel : op_node->outlinks) {
    /* Flush is forbidden, completely. */
    if (rel->flag & RELATION_FLAG_NO_FLUSH) {
      continue;
    }
    /* Relation only allows flushes on user changes, but the node was not
     * affected by user. */
    if ((rel->flag & RELATION_FLAG_FLUSH_USER_EDIT_ONLY) &&
        (op_node->flag & DEPSOP_FLAG_USER_MODIFIED) == 0)
    {
      continue;
    }
    OperationNode *to_node = static_cast<OperationNode *>(rel->to);
    if (pose_only_deferred && is_skipped_pose_only_target(*to_node)) {
      pose_only_deferred->add(to_node->owner->owner->id_orig->session_uid);
      continue;
    }
    if (weights && (rel->flag & RELATION_FLAG_ORIGINAL_MESH_WEIGHT) &&
        !mesh_uses_bone(*weights, *to_node, op_node->owner->name))
    {
      continue;
    }
    /* Always flush flushable flags, so children always know what happened
     * to their parents. */
    to_node->flag |= (op_node->flag & DEPSOP_FLAG_FLUSH);
    /* Flush update over the relation, if it was not flushed yet. */
    if (to_node->scheduled) {
      continue;
    }
    if (result != nullptr) {
      queue->push_front(to_node);
    }
    else {
      result = to_node;
    }
    to_node->scheduled = true;
  }
  return result;
}

/* NOTE: It will also accumulate flags from changed components. */
void flush_editors_id_update(Depsgraph *graph, const DEGEditorUpdateContext *update_ctx)
{
  for (IDNode *id_node : graph->id_nodes) {
    if (id_node->custom_flags != ID_STATE_MODIFIED) {
      continue;
    }
    DEG_graph_id_type_tag(reinterpret_cast<::blender::Depsgraph *>(graph),
                          GS(id_node->id_orig->name));
    /* TODO(sergey): Do we need to pass original or evaluated ID here? */
    ID *id_orig = id_node->id_orig;
    ID *id_cow = id_node->id_cow;
    /* Gather recalc flags from all changed components. */
    for (ComponentNode *comp_node : id_node->components.values()) {
      if (!ELEM(comp_node->custom_flags, COMPONENT_STATE_DONE, COMPONENT_STATE_PARTIAL)) {
        continue;
      }
      DepsNodeFactory *factory = type_get_factory(comp_node->type);
      BLI_assert(factory != nullptr);
      id_cow->recalc |= factory->id_recalc_tag();
    }
    DEG_DEBUG_PRINTF((blender::Depsgraph *)graph,
                     EVAL,
                     "Accumulated recalc bits for %s: %u\n",
                     id_orig->name,
                     uint(id_cow->recalc));

    /* Inform editors. Only if the data-block is being evaluated a second
     * time, to distinguish between user edits and initial evaluation when
     * the data-block becomes visible.
     *
     * TODO: image data-blocks do not use copy-on-eval, so might not be detected
     * correctly. */
    if (deg_eval_copy_is_expanded(id_cow)) {
      if (graph->is_active && id_node->is_user_modified) {
        deg_editors_id_update(update_ctx, id_orig);
      }
    }
  }
}

#ifdef INVALIDATE_ON_FLUSH
void invalidate_tagged_evaluated_transform(ID *id)
{
  const ID_Type id_type = GS(id->name);
  switch (id_type) {
    case ID_OB: {
      Object *object = (Object *)id;
      std::fill_n((float *)object->object_to_world().ptr(), 16, NAN);
      break;
    }
    default:
      break;
  }
}

void invalidate_tagged_evaluated_geometry(ID *id)
{
  const ID_Type id_type = GS(id->name);
  switch (id_type) {
    case ID_OB: {
      Object *object = (Object *)id;
      BKE_object_free_derived_caches(object);
      break;
    }
    default:
      break;
  }
}
#endif

void invalidate_tagged_evaluated_data(Depsgraph *graph)
{
#ifdef INVALIDATE_ON_FLUSH
  for (IDNode *id_node : graph->id_nodes) {
    if (id_node->custom_flags != ID_STATE_MODIFIED) {
      continue;
    }
    ID *id_cow = id_node->id_cow;
    if (!deg_eval_copy_is_expanded(id_cow)) {
      continue;
    }
    for (ComponentNode *comp_node : id_node->components.values()) {
      if (comp_node->custom_flags != COMPONENT_STATE_DONE) {
        continue;
      }
      switch (comp_node->type) {
        case ID_RECALC_TRANSFORM:
          invalidate_tagged_evaluated_transform(id_cow);
          break;
        case ID_RECALC_GEOMETRY:
          invalidate_tagged_evaluated_geometry(id_cow);
          break;
        default:
          break;
      }
    }
  }
#else
  (void)graph;
#endif
}

}  // namespace

void deg_graph_flush_updates(Depsgraph *graph)
{
  /* Sanity checks. */
  BLI_assert(graph != nullptr);
  Main *bmain = graph->bmain;

  graph->time_source->flush_update_tag(graph);

  /* Nothing to update, early out. */
  if (graph->entry_tags.is_empty()) {
    return;
  }
  /* Reset all flags, get ready for the flush. */
  flush_prepare(graph);
  /* Starting from the tagged "entry" nodes, flush outwards. */
  FlushQueue queue;
  flush_schedule_entrypoints(graph, &queue);
  MeshWeights weights;
  const ID *source = queue.front()->owner->owner->id_orig;
  const bool preview_sample = GS(source->name) == ID_OB && id_cast<const Object *>(source)->type == OB_EMPTY &&
                              IDP_GetPropertyFromGroup_null(source->properties, "_xbone_pose_samples_v1") &&
                              std::all_of(queue.begin(), queue.end(), [source](const OperationNode *op) {
                                return op->owner->owner->id_orig == source;
                              });
  const bool pose_only = pose_only_rig(queue) != 0;
  if (!pose_only && !graph->pose_only_deferred_geometry.is_empty()) {
    schedule_pose_only_deferred(graph, &queue);
  }
  uint32_t fk_uid = 0;
  const IDProperty *fk_names = nullptr;
  if (preview_sample) {
    const IDProperty *uid = IDP_GetPropertyFromGroup_null(source->properties, "_xbone_fk_rig_uid");
    const IDProperty *names = IDP_GetPropertyFromGroup_null(source->properties, "_xbone_fk_names");
    if (uid && uid->type == IDP_INT && names && names->type == IDP_GROUP) {
      fk_uid = uint32_t(IDP_int_get(uid));
      fk_names = names;
    }
  }
  /* Prepare update context for editors. */
  DEGEditorUpdateContext update_ctx;
  update_ctx.bmain = bmain;
  update_ctx.depsgraph = reinterpret_cast<::blender::Depsgraph *>(graph);
  update_ctx.scene = graph->scene;
  update_ctx.view_layer = graph->view_layer;
  /* Do actual flush. */
  while (!queue.empty()) {
    OperationNode *op_node = queue.front();
    queue.pop_front();
    while (op_node != nullptr) {
      /* Tag operation as required for update. */
      op_node->flag |= DEPSOP_FLAG_NEEDS_UPDATE;
      /* Inform corresponding ID and component nodes about the change. */
      ComponentNode *comp_node = op_node->owner;
      IDNode *id_node = comp_node->owner;
      flush_handle_id_node(id_node);
      flush_handle_component_node(id_node,
                                  comp_node,
                                  &queue,
                                  op_node,
                                  id_node->id_orig->session_uid == fk_uid ? fk_names : nullptr);
      /* Flush to nodes along links. */
      op_node = flush_schedule_children(
          op_node,
          &queue,
          preview_sample ? &weights : nullptr,
          pose_only ? &graph->pose_only_deferred_geometry : nullptr);
    }
  }
  /* Inform editors about all changes. */
  flush_editors_id_update(graph, &update_ctx);
  /* Reset evaluation result tagged which is tagged for update to some state
   * which is obvious to catch. */
  invalidate_tagged_evaluated_data(graph);
}

void deg_graph_clear_tags(Depsgraph *graph)
{
  /* Clear any entry tags which haven't been flushed. */
  graph->entry_tags.clear();

  graph->time_source->tagged_for_update = false;
}

}  // namespace blender::deg
