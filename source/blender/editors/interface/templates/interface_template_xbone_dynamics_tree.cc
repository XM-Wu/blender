/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_context.hh"
#include "BLI_map.hh"
#include "BLT_translation.hh"
#include "ED_undo.hh"
#include "RNA_access.hh"
#include "UI_interface.hh"
#include "UI_tree_view.hh"
#include "UI_xbone_dynamics_tree.hh"
#include "WM_api.hh"

#include <fmt/format.h>

namespace blender::ui {
namespace {

class DynamicsItem;

class DynamicsTree : public AbstractTreeView {
 public:
  PointerRNA settings;
  const bool can_edit;
  Map<void *, DynamicsItem *> chains;
  bool group_active = false;
  int active_index = 0;

  DynamicsTree(const PointerRNA &settings, const bool can_edit)
      : settings(settings), can_edit(can_edit)
  {
  }
  void build_tree() override;
  std::unique_ptr<DropTargetInterface> create_drop_target() override;
};

class ChainDrag : public AbstractViewItemDragController {
  PointerRNA chain_;

 public:
  ChainDrag(DynamicsTree &tree, const PointerRNA &chain)
      : AbstractViewItemDragController(tree), chain_(chain)
  {
  }
  std::optional<eWM_DragDataType> get_drag_type() const override
  {
    return WM_DRAG_RNA;
  }
  void *create_drag_data() const override
  {
    return MEM_new<PointerRNA>(__func__, chain_);
  }
};

class DynamicsItem : public AbstractTreeViewItem {
  DynamicsTree &tree_;
  PointerRNA item_;
  const bool is_group_;

 public:
  const int index;
  /* The group's stable key for a group row, or its parent's key for a chain row. */
  const std::string group_key;

  DynamicsItem(DynamicsTree &tree,
               const PointerRNA &item,
               const bool is_group,
               const int index,
               std::string group_key)
      : tree_(tree),
        item_(item),
        is_group_(is_group),
        index(index),
        group_key(std::move(group_key))
  {
    if (is_group_) {
      label_ = RNA_string_get(&item_, "label");
    }
    else {
      label_ = RNA_string_get(&item_, "root");
      if (!RNA_boolean_get(&item_, "all_descendants")) {
        const std::string tip = RNA_string_get(&item_, "tip");
        if (!tip.empty()) {
          label_ += label_.empty() ? tip : " → " + tip;
        }
      }
      if (label_.empty()) {
        label_ = fmt::format(fmt::runtime(IFACE_("Chain {index}")), fmt::arg("index", index + 1));
      }
    }
  }
  void build_row(Layout &row) override
  {
    const bool enabled = RNA_boolean_get(&item_, "enabled");
    auto *parent = static_cast<DynamicsItem *>(get_parent());
    const bool parent_enabled = !parent || RNA_boolean_get(&parent->item_, "enabled");
    Layout &label = row.row(true);
    label.active_set(enabled && parent_enabled);
    label.label(label_, is_group_ ? ICON_GROUP_BONE : ICON_BONE_DATA);
    Layout &toggle = row.row(true);
    toggle.active_set(parent_enabled);
    toggle.prop(&item_, "enabled", ITEM_R_ICON_ONLY, "", enabled ? ICON_CHECKBOX_HLT : ICON_CHECKBOX_DEHLT);
  }
  std::optional<bool> should_be_active() const override
  {
    return tree_.group_active == is_group_ && tree_.active_index == index;
  }
  void on_activate(bContext &C) override
  {
    if (!is_group_ && get_parent()) {
      RNA_int_set(
          &tree_.settings, "group_index", static_cast<DynamicsItem *>(get_parent())->index);
    }
    /* The index update callback also selects this row's type for the parameter panel. */
    const char *property = is_group_ ? "group_index" : "chain_index";
    RNA_int_set(&tree_.settings, property, index);
    RNA_property_update(&C, &tree_.settings, RNA_struct_find_property(&tree_.settings, property));
    WM_event_add_notifier(&C, NC_OBJECT | ND_DRAW, tree_.settings.owner_id);
  }
  std::optional<bool> should_be_collapsed() const override
  {
    if (is_group_) {
      PointerRNA group = item_;
      return !RNA_boolean_get(&group, "expanded");
    }
    return std::nullopt;
  }
  void on_collapse_change(bContext & /*C*/, const bool collapsed) override
  {
    RNA_boolean_set(&item_, "expanded", !collapsed);
  }
  bool matches_single(const AbstractTreeViewItem &other) const override
  {
    const auto *item = dynamic_cast<const DynamicsItem *>(&other);
    return item && item_.owner_id == item->item_.owner_id && is_group_ == item->is_group_ &&
           (is_group_ ? group_key == item->group_key : item_.data == item->item_.data);
  }
  bool supports_renaming() const override
  {
    return is_group_ && tree_.can_edit;
  }
  bool rename(const bContext &C, const StringRefNull name) override
  {
    if (name.is_empty()) {
      return false;
    }
    RNA_string_set(&item_, "label", name.c_str());
    ED_undo_push(const_cast<bContext *>(&C), "Rename Dynamics Group");
    return true;
  }
  std::unique_ptr<AbstractViewItemDragController> create_drag_controller() const override
  {
    if (is_group_ || !tree_.can_edit) {
      return nullptr;
    }
    return std::make_unique<ChainDrag>(tree_, item_);
  }
  std::unique_ptr<TreeViewItemDropTarget> create_drop_target() override;
};

/* The same assignment applies to drops on a group row and drops on the empty tree background.
 * A chain row blocks the tree-level target so dropping on another chain never unlinks it. */
template<typename Base> class ChainDrop : public Base {
  DynamicsTree &tree_;
  const std::optional<std::string> group_key_;

 public:
  template<typename... Args>
  ChainDrop(DynamicsTree &tree, std::optional<std::string> group_key, Args &&...args)
      : Base(std::forward<Args>(args)...), tree_(tree), group_key_(std::move(group_key))
  {
  }
  const DynamicsItem *source(const wmDrag &drag) const
  {
    if (!tree_.can_edit || !group_key_ || drag.type != WM_DRAG_RNA || !drag.poin) {
      return nullptr;
    }
    const PointerRNA &ptr = *static_cast<const PointerRNA *>(drag.poin);
    if (ptr.owner_id != tree_.settings.owner_id ||
        !STREQ(RNA_struct_identifier(ptr.type), "XBD_Chain"))
    {
      return nullptr;
    }
    const DynamicsItem *chain = tree_.chains.lookup_default(ptr.data, nullptr);
    return chain && chain->group_key != *group_key_ ? chain : nullptr;
  }
  bool can_drop(const wmDrag &drag, const char ** /*r_disabled_hint*/) const override
  {
    return source(drag) != nullptr;
  }
  std::string drop_tooltip(const DragInfo & /*info*/) const override
  {
    return group_key_->empty() ? TIP_("Unlink chain from group") : TIP_("Move chain into group");
  }
  bool on_drop(bContext *C, const DragInfo &info) const override
  {
    const DynamicsItem *chain = source(info.drag_data);
    /* The Python operator acts on context.object, including a pinned Properties editor. */
    PointerRNA rig = CTX_data_pointer_get(C, "object");
    if (!chain || rig.owner_id != tree_.settings.owner_id || !rig.data) {
      return false;
    }
    PointerRNA settings = RNA_pointer_get(&rig, "xbone_dynamics");
    PointerRNA current;
    if (!RNA_property_collection_lookup_int(
            &settings, RNA_struct_find_property(&settings, "chains"), chain->index, &current) ||
        current.data != static_cast<const PointerRNA *>(info.drag_data.poin)->data)
    {
      return false;
    }
    wmOperatorType *ot = WM_operatortype_find("XBONE_OT_dynamics_edit", true);
    if (!ot || !WM_operator_poll(C, ot)) {
      return false;
    }
    PointerRNA props = WM_operator_properties_create_ptr(ot);
    RNA_enum_set_identifier(C, &props, "action", "ASSIGN_GROUP");
    RNA_int_set(&props, "index", chain->index);
    RNA_string_set(&props, "group_id", group_key_->c_str());
    const auto result = WM_operator_name_call_ptr(
        C, ot, wm::OpCallContext::ExecDefault, &props, nullptr);
    WM_operator_properties_free(&props);
    return (result & OPERATOR_FINISHED) != 0;
  }
};

std::unique_ptr<TreeViewItemDropTarget> DynamicsItem::create_drop_target()
{
  return std::make_unique<ChainDrop<TreeViewItemDropTarget>>(
      tree_, is_group_ ? std::optional(group_key) : std::nullopt, *this);
}

std::unique_ptr<DropTargetInterface> DynamicsTree::create_drop_target()
{
  return std::make_unique<ChainDrop<DropTargetInterface>>(*this, std::string());
}

void DynamicsTree::build_tree()
{
  Map<std::string, DynamicsItem *> groups;
  int group_index = 0;
  RNA_BEGIN (&settings, item, "groups") {
    const std::string key = RNA_string_get(&item, "name");
    auto &row = add_tree_item<DynamicsItem>(*this, item, true, group_index++, key);
    if (!key.empty()) {
      groups.add(key, &row);
    }
  }
  RNA_END;
  int chain_index = 0;
  RNA_BEGIN (&settings, item, "chains") {
    const std::string key = RNA_string_get(&item, "group_id");
    DynamicsItem *group = groups.lookup_default(key, nullptr);
    TreeViewItemContainer &parent = group ? static_cast<TreeViewItemContainer &>(*group) : *this;
    auto &row = parent.add_tree_item<DynamicsItem>(*this, item, false, chain_index++, key);
    chains.add_new(item.data, &row);
  }
  RNA_END;
  /* Legacy files saved both indices but had no active row type. */
  group_active = group_index > 0 &&
                 (chain_index == 0 || RNA_enum_get(&settings, "active_item_type") == 1);
  active_index = RNA_int_get(&settings, group_active ? "group_index" : "chain_index");
}

}  // namespace

bool focus_xbone_chain_from_bone(bContext *C, AbstractView *view)
{
  auto *tree = dynamic_cast<DynamicsTree *>(view);
  if (!tree || CTX_data_pointer_get(C, "object").owner_id != tree->settings.owner_id) {
    return false;
  }
  wmOperatorType *ot = WM_operatortype_find("XBONE_OT_find_bone_chain", true);
  if (ot && WM_operator_poll(C, ot) &&
      (WM_operator_name_call_ptr(C, ot, wm::OpCallContext::ExecDefault, nullptr, nullptr) &
       OPERATOR_FINISHED))
  {
    PointerRNA chain;
    const int index = RNA_int_get(&tree->settings, "chain_index");
    if (RNA_property_collection_lookup_int(
            &tree->settings, RNA_struct_find_property(&tree->settings, "chains"), index, &chain))
    {
      if (DynamicsItem *item = tree->chains.lookup_default(chain.data, nullptr)) {
        if (AbstractTreeViewItem *parent = item->get_parent()) {
          parent->set_collapsed(false);
        }
        item->activate(*C);
        tree->scroll_active_into_view(C);
      }
    }
  }
  return true;
}

void template_xbone_dynamics_tree(Layout *layout, bContext *C, PointerRNA *settings)
{
  if (!STREQ(RNA_struct_identifier(settings->type), "XBD_Settings")) {
    return;
  }
  wmOperatorType *edit = WM_operatortype_find("XBONE_OT_dynamics_edit", true);
  auto *tree = block_add_view(
      *layout->block(),
      "XBone Dynamics",
      std::make_unique<DynamicsTree>(*settings, edit && WM_operator_poll(C, edit)));
  tree->set_default_rows(6);
  TreeViewBuilder::build_tree_view(*C, *tree, *layout);
}

}  // namespace blender::ui
