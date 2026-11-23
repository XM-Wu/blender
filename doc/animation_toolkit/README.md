# XBlender 动画工具箱

- [第二阶段：角色与动作复用](character-reuse.md) 包括姿势快照、选择集、镜像、片段剪贴板和键时刻传递。每项附 animBot 对照与按钮截图。
- [第三阶段：曲线精修](curve-refinement.md) 包括参考采样、减键、切线、错峰、拼接和主曲线。每项附操作条件和按钮截图。

第二、三阶段的实机回归脚本为 `tests/python/bl_animation_toolkit_reuse_refine.py`。从源码根目录运行 `blender --factory-startup --python-exit-code 1 --python tests/python/bl_animation_toolkit_reuse_refine.py`；末尾增加 `-- doc/animation_toolkit` 可重新生成两个面板全景。

## 第一阶段 · 姿势与节奏

在 **曲线编辑器（Graph Editor）** 中打开一段动画，选中要修改的关键点，按 **N → Animation → Animation Toolkit**。面板用于 F-Curve 模式。可直接点击比例预设，也可使用前三组的 **Adjust** 按钮进入 Blender 原生交互调整。

下列编号沿用 animBot 调研工作簿的目录顺序。四张图均由 Blender 从实际编辑器帧缓冲生成。示例使用 X 位移曲线，每次从同样的三个键开始：第 1 帧值为 0，第 5 帧值为 8，第 9 帧值为 4；仅选中中间键。

## 041 · Tweener → Tweener

**位置**　面板第一组。点击 **25% / 50% / 75%**，按左右邻键的值计算所选键的新值。**Adjust Tween** 可连续调整。此版本覆盖已有曲线键的本地数值补间；空帧创建姿势和世界空间补间仍待实现。

图中点击 **50%** 后，第 5 帧的值变为 2，即左右邻键 0 和 4 的中点。连续选择多个键时，Blender 会按整段两侧邻键计算同一个目标值。[animBot 原功能](https://animbot.ca/tooltips/zh/#tweener)

**animBot 官方按钮**　[![Tweener](animbot-icons/yellow-tw.png)](https://animbot.ca/tooltips/icons/yellow/tw.png)

**XBlender 入口**

![Tweener 位于第一组。右侧显示比例预设，左侧曲线在第 5 帧通过值 2。](tweener.png)

## 048 · Blend to Neighbors → Blend to Neighbors

**位置**　面板第二组。**Half to Left / Half to Right** 从每个所选键的现有值出发，向所在选段的左邻键或右邻键靠近一半。**Adjust Blend** 可连续控制方向与强度。

图中点击 **Half to Right** 后，第 5 帧从 8 向右邻键的 4 靠近一半，得到 6。与上一组的 50% 补间相比，这个操作保留了当前姿势对结果的影响。[animBot 原功能](https://animbot.ca/tooltips/zh/#blendto_neighbors)

**animBot 官方按钮**　[![Blend to Neighbors](animbot-icons/yellow-bn.png)](https://animbot.ca/tooltips/icons/yellow/bn.png)

**XBlender 入口**

![Blend to Neighbors 位于第二组。右邻混合后，第 5 帧的曲线峰值为 6。](neighbors.png)

## 031 · Pull Push → Pull / Push

**位置**　面板第三组。**Soften** 将所选键相对于两端连线的偏差缩为一半，**Exaggerate** 将偏差放大到 1.5 倍。**Adjust Strength** 可连续调整。

第 5 帧对应的两端连线值为 2，原始偏差为 6。图中点击 **Soften** 后得到 5；从原始状态点击 **Exaggerate** 则得到 11。[animBot 原功能](https://animbot.ca/tooltips/zh/#pull_push)

**animBot 官方按钮**　[![Pull Push](animbot-icons/green-pp.png)](https://animbot.ca/tooltips/icons/green/pp.png)

**XBlender 入口**

![Pull / Push 位于第三组。Soften 将第 5 帧的峰值从 8 降至 5。](pull-push.png)

## 002 · Nudge Left Right → Nudge Keys

**位置**　面板第四组。选中关键点后点击 **−1 Frame / +1 Frame**，在时间轴方向平移一个场景帧。此入口面向曲线编辑器的显式选区；animBot 在空帧自动捕获邻键的行为尚未接入。

图中点击 **+1 Frame** 后，选中键从第 5 帧移至第 6 帧，值仍为 8。蓝色播放头留在第 5 帧，可直接对照位移量。[animBot 原功能](https://animbot.ca/tooltips/zh/#nudge_left_right)

**animBot 官方按钮**　[![Nudge Left Right](animbot-icons/green-nudge_left.png)](https://animbot.ca/tooltips/icons/green/nudge_left.png)

**XBlender 入口**

![Nudge Keys 位于第四组。选中峰值位于蓝色播放头右侧一帧。](nudge.png)

## 复验

在包含该面板的构建中，从 Blender 源码仓库根目录运行下列命令，可重做九个预设的数值检查并更新本文截图。脚本创建工厂设置测试会话，通过 bpy 调用实际预设对应的操作符，同时核对所选键和两个未选邻键。交互滑块沿用原生操作符，本次自动化覆盖预设按钮。

```sh
blender --factory-startup --python-exit-code 1 --python tests/python/bl_animation_toolkit.py -- doc/animation_toolkit
```
