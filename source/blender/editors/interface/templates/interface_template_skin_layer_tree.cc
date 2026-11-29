// SPDX-License-Identifier: GPL-2.0-or-later

#include "BKE_context.hh"
#include "BLI_map.hh"
#include "BLT_translation.hh"
#include "ED_undo.hh"
#include "RNA_access.hh"
#include "RNA_prototypes.hh"
#include "UI_interface_layout.hh"
#include "UI_skin_layer_tree.hh"
#include "UI_tree_view.hh"
#include "WM_api.hh"

namespace blender::ui {
namespace {

struct Layer {
  PointerRNA ptr;
  std::string key, parent;
  int index;
};

class LayerTree : public AbstractTreeView {
 public:
  PointerRNA state;
  Vector<Layer> layers;
  Map<std::string, Vector<int>> children;
  Map<std::string, int> by_key;

  explicit LayerTree(const PointerRNA &settings) : state(settings)
  {
    RNA_BEGIN (&state, item, "layers") {
      const int i = layers.size();
      layers.append({item, RNA_string_get(&item, "key"), RNA_string_get(&item, "parent_key"), i});
      children.lookup_or_add_default(layers.last().parent).append(i);
      by_key.add_new(layers.last().key, i);
    }
    RNA_END;
  }
  void build_tree() override;
  void build_children(TreeViewItemContainer &parent, const std::string &key);
};

class LayerDrag : public AbstractViewItemDragController {
  Layer &layer_;

 public:
  LayerDrag(LayerTree &tree, Layer &layer) : AbstractViewItemDragController(tree), layer_(layer) {}
  std::optional<eWM_DragDataType> get_drag_type() const override
  {
    return WM_DRAG_RNA;
  }
  void *create_drag_data() const override
  {
    return MEM_new<PointerRNA>(__func__, layer_.ptr.owner_id, layer_.ptr.type, layer_.ptr.data);
  }
};

class LayerDrop : public TreeViewItemDropTarget {
  LayerTree &tree_;
  Layer &target_;

 public:
  LayerDrop(AbstractTreeViewItem &row, LayerTree &tree, Layer &target)
      : TreeViewItemDropTarget(row,
                               RNA_boolean_get(&target.ptr, "is_group") ?
                                   DropBehavior::ReorderAndInsert :
                                   DropBehavior::Reorder),
        tree_(tree),
        target_(target)
  {
  }
  Layer *source(const wmDrag &drag) const
  {
    if (drag.type != WM_DRAG_RNA || !drag.poin) {
      return nullptr;
    }
    const PointerRNA &ptr = *static_cast<const PointerRNA *>(drag.poin);
    if (ptr.owner_id == target_.ptr.owner_id && ptr.type == target_.ptr.type) {
      for (Layer &layer : tree_.layers) {
        if (layer.ptr.data == ptr.data) {
          return &layer;
        }
      }
    }
    return nullptr;
  }
  bool can_drop(const wmDrag &drag, const char ** /*hint*/) const override
  {
    Layer *from = source(drag);
    if (!from) {
      return false;
    }
    const bool multi = RNA_boolean_get(&from->ptr, "selected");
    for (Layer *layer = &target_;; layer = &tree_.layers[tree_.by_key.lookup(layer->parent)]) {
      if (layer == from || (multi && RNA_boolean_get(&layer->ptr, "selected"))) {
        return false;
      }
      if (layer->parent.empty()) {
        return true;
      }
    }
  }
  std::string drop_tooltip(const DragInfo &info) const override
  {
    switch (info.drop_location) {
      case DropLocation::Before:
        return TIP_("Move layers above");
      case DropLocation::After:
        return TIP_("Move layers below");
      case DropLocation::Into:
        return TIP_("Move layers into group");
    }
    return {};
  }
  bool on_drop(bContext *C, const DragInfo &info) const override
  {
    Layer *from = source(info.drag_data);
    if (!from || !can_drop(info.drag_data, nullptr)) {
      return false;
    }
    wmOperatorType *ot = WM_operatortype_find("PAINT_OT_skin_layer_drop", true);
    if (!ot) {
      return false;
    }
    PointerRNA props = WM_operator_properties_create_ptr(ot);
    RNA_string_set(&props, "source", from->key.c_str());
    RNA_string_set(&props, "target", target_.key.c_str());
    RNA_enum_set_identifier(C,
                            &props,
                            "position",
                            info.drop_location == DropLocation::Into   ? "INTO" :
                            info.drop_location == DropLocation::Before ? "ABOVE" :
                                                                         "BELOW");
    const auto result = WM_operator_name_call_ptr(
        C, ot, wm::OpCallContext::ExecDefault, &props, nullptr);
    WM_operator_properties_free(&props);
    return (result & OPERATOR_FINISHED) != 0;
  }
};

class LayerItem : public AbstractTreeViewItem {
  LayerTree &tree_;
  Layer &layer_;

 public:
  LayerItem(LayerTree &tree, Layer &layer) : tree_(tree), layer_(layer)
  {
    always_reactivate_on_click();
    label_ = RNA_string_get(&layer_.ptr, "name");
  }
  void build_row(Layout &row) override
  {
    row.label(label_,
              RNA_boolean_get(&layer_.ptr, "is_group") ? ICON_FILE_FOLDER :
                                                         ICON_MOD_VERTEX_WEIGHT);
    row.prop(&layer_.ptr,
             "enabled",
             ITEM_R_ICON_ONLY,
             "",
             RNA_boolean_get(&layer_.ptr, "enabled") ? ICON_HIDE_OFF : ICON_HIDE_ON);
  }
  std::optional<bool> should_be_active() const override
  {
    return RNA_int_get(&tree_.state, "index") == layer_.index;
  }
  void on_activate(bContext &C) override
  {
    int active = layer_.index;
    /* A plain click clears the previous selection before activating. An
     * extend-click keeps it, so activating a selected row toggles it off. */
    if (is_selected()) {
      /* Keep one active paint target when removing an item from the selection. */
      for (Layer &other : tree_.layers) {
        if (other.index != layer_.index && RNA_boolean_get(&other.ptr, "selected")) {
          set_selected(false);
          deactivate();
          const int previous = RNA_int_get(&tree_.state, "index");
          active = previous != layer_.index && previous >= 0 && previous < tree_.layers.size() &&
                           RNA_boolean_get(&tree_.layers[previous].ptr, "selected") ?
                       previous :
                       other.index;
          break;
        }
      }
    }
    RNA_int_set(&tree_.state, "index", active);
    RNA_property_update(&C, &tree_.state, RNA_struct_find_property(&tree_.state, "index"));
  }
  std::optional<bool> should_be_selected() const override
  {
    return RNA_boolean_get(&layer_.ptr, "selected");
  }
  void set_selected(bool selected) override
  {
    if (selected) {
      for (std::string key = layer_.parent; !key.empty();) {
        Layer &parent = tree_.layers[tree_.by_key.lookup(key)];
        if (!RNA_boolean_get(&parent.ptr, "expanded")) {
          selected = false;
          break;
        }
        key = parent.parent;
      }
    }
    AbstractTreeViewItem::set_selected(selected);
    RNA_boolean_set(&layer_.ptr, "selected", selected);
  }
  std::optional<bool> should_be_collapsed() const override
  {
    return !RNA_boolean_get(&layer_.ptr, "expanded");
  }
  void on_collapse_change(bContext &, bool collapsed) override
  {
    RNA_boolean_set(&layer_.ptr, "expanded", !collapsed);
  }
  bool matches_single(const AbstractTreeViewItem &other) const override
  {
    const auto *item = dynamic_cast<const LayerItem *>(&other);
    return item && layer_.ptr.owner_id == item->layer_.ptr.owner_id &&
           layer_.key == item->layer_.key;
  }
  bool supports_renaming() const override
  {
    return true;
  }
  bool rename(const bContext &C, StringRefNull name) override
  {
    RNA_string_set(&layer_.ptr, "name", name.c_str());
    ED_undo_push(const_cast<bContext *>(&C), "Rename Skin Layer");
    return true;
  }
  std::unique_ptr<AbstractViewItemDragController> create_drag_controller() const override
  {
    return std::make_unique<LayerDrag>(tree_, layer_);
  }
  std::unique_ptr<TreeViewItemDropTarget> create_drop_target() override
  {
    return std::make_unique<LayerDrop>(*this, tree_, layer_);
  }
};

void LayerTree::build_children(TreeViewItemContainer &parent, const std::string &key)
{
  if (const Vector<int> *items = children.lookup_ptr(key)) {
    for (int i = items->size(); i-- > 0;) {
      Layer &layer = layers[(*items)[i]];
      LayerItem &row = parent.add_tree_item<LayerItem>(*this, layer);
      build_children(row, layer.key);
    }
  }
}
void LayerTree::build_tree()
{
  build_children(*this, "");
}
}  // namespace

void template_skin_layer_tree(Layout *layout, bContext *C)
{
  PointerRNA ptr = CTX_data_pointer_get(C, "active_object");
  if (!ptr.data || !RNA_struct_find_property(&ptr, "skin_layers")) {
    return;
  }
  PointerRNA settings = RNA_pointer_get(&ptr, "skin_layers");
  auto *tree = block_add_view(
      *layout->block(), "Skin Layers", std::make_unique<LayerTree>(settings));
  tree->set_default_rows(5);
  tree->allow_multiselect_items();
  TreeViewBuilder::build_tree_view(*C, *tree, *layout);
}
}  // namespace blender::ui
