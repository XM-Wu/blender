# 第二阶段 · 角色与动作复用

姿势工具在 **3D 视图 → Pose Mode → N → Animation → Character Reuse**。键时刻工具在 **曲线编辑器 → N → Refine → Key Times / Sampling**。先选源骨或源键；执行单向镜像时，最后选中的活动骨是接收侧。

![第二阶段 · 角色与动作复用面板全景](character-reuse.png)

快照与配对随角色保存在 .blend 中。片段与时刻剪贴板在当前 Blender 会话中使用。普通片段保留已有键的插值与手柄；镜像片段覆盖局部变换及标量自定义属性，在源键时刻重采样。非均匀缩放遇到不同静止轴向时按目标局部缩放轴投影。

### 074 · Select Sets

**New from Bones / Select Set**　选骨后建集。点击列表中的集合，再点击 Select Set 将成员加入选择。集合随角色保存。 [官方说明](https://animbot.ca/tooltips/zh/#select_sets)

**animBot 官方按钮**　[![Select Sets](animbot-icons/purple-select_sets.png)](https://animbot.ca/tooltips/icons/purple/select_sets.png)

**XBlender 入口**

![New from Bones / Select Set 的按钮位置](locations/sets.png)

### 011 · Snapshot Preferred Default Pose

**Capture**　先摆出常用姿势，再捕获所选骨骼的局部变换和数值型自定义属性。每根骨骼各自保存，改名仍可恢复。 [官方说明](https://animbot.ca/tooltips/zh/#snapshot_preferred_default_pose)

**animBot 官方按钮**　[![Snapshot Preferred Default Pose](animbot-icons/green-snapshot_preferred_default_pose.png)](https://animbot.ca/tooltips/icons/green/snapshot_preferred_default_pose.png)

**XBlender 入口**

![Capture 的按钮位置](locations/capture.png)

### 009 · Reset Pose

**Restore**　恢复各骨自己的快照。旋转模式发生变化时转换姿态，遵守变换锁；开自动打键时在当前帧写入。 [官方说明](https://animbot.ca/tooltips/zh/#reset_pose)

**animBot 官方按钮**　[![Reset Pose](animbot-icons/green-reset_pose.png)](https://animbot.ca/tooltips/icons/green/reset_pose.png)

**XBlender 入口**

![Restore 的按钮位置](locations/restore.png)

### 076 · Snapshot Opposite Controls

**Pair Bones**　选择两根骨骼建立双向配对。配对使用保存在骨骼上的标识；没有手工配对时使用 Blender 左右命名规则。 [官方说明](https://animbot.ca/tooltips/zh/#snapshot_opposite_controls)

**animBot 官方按钮**　[![Snapshot Opposite Controls](animbot-icons/purple-snapshot_opposite_controls.png)](https://animbot.ca/tooltips/icons/purple/snapshot_opposite_controls.png)

**XBlender 入口**

![Pair Bones 的按钮位置](locations/pair.png)

### 086 · Snapshot Mirror Settings

**Pair Bones → Negate Custom Properties**　输入需要翻转符号的标量属性名，以英文逗号分隔。双方须有对应属性，例如两只手的 curl。 [官方说明](https://animbot.ca/tooltips/zh/#snapshot_mirror_settings)

**animBot 官方按钮**　[![Snapshot Mirror Settings](animbot-icons/pink-snapshot_mirror_settings.png)](https://animbot.ca/tooltips/icons/pink/snapshot_mirror_settings.png)

**XBlender 入口**

![Pair Bones → Negate Custom Properties 的按钮位置](locations/pair.png)

### 075 · Select Opposite

**Select Opposite**　用已配对的对侧骨骼替换当前选择。 [官方说明](https://animbot.ca/tooltips/zh/#select_opposite)

**animBot 官方按钮**　[![Select Opposite](animbot-icons/purple-select_opposite.png)](https://animbot.ca/tooltips/icons/purple/select_opposite.png)

**XBlender 入口**

![Select Opposite 的按钮位置](locations/opposite.png)

### 082 · Mirror Pose

**Mirror Pose**　只选一侧时写给对侧，同时选两侧时先取样再交换。反射平面为骨架局部 X，按两骨的静止轴向换算位置和旋转。 [官方说明](https://animbot.ca/tooltips/zh/#mirror_pose)

**animBot 官方按钮**　[![Mirror Pose](animbot-icons/pink-mirror_pose.png)](https://animbot.ca/tooltips/icons/pink/mirror_pose.png)

**XBlender 入口**

![Mirror Pose 的按钮位置](locations/mirror.png)

### 083 · Mirror to Right

**To Active**　同时选中左、右骨，让右骨成为活动骨。点击后将左侧姿态镜像到右侧。 [官方说明](https://animbot.ca/tooltips/zh/#mirrorto_right)

**animBot 官方按钮**　[![Mirror to Right](animbot-icons/pink-mirror_to_right.png)](https://animbot.ca/tooltips/icons/pink/mirror_to_right.png)

**XBlender 入口**

![To Active 的按钮位置](locations/oneway.png)

### 084 · Mirror to Left

**To Active**　同时选中左、右骨，让左骨成为活动骨。点击后将右侧姿态镜像到左侧。 [官方说明](https://animbot.ca/tooltips/zh/#mirrorto_left)

**animBot 官方按钮**　[![Mirror to Left](animbot-icons/pink-mirror_to_left.png)](https://animbot.ca/tooltips/icons/pink/mirror_to_left.png)

**XBlender 入口**

![To Active 的按钮位置](locations/oneway.png)

### 085 · Mirror All Keys

**Mirror Animation**　读取源骨活动 Action 插槽中变换及标量属性的键时刻，先采样所有帧，再写入对侧。保留子帧；目标通道在源片段范围内按源节奏重建。 [官方说明](https://animbot.ca/tooltips/zh/#mirror_all_keys)

**animBot 官方按钮**　[![Mirror All Keys](animbot-icons/pink-mirror_all_keys.png)](https://animbot.ca/tooltips/icons/pink/mirror_all_keys.png)

**XBlender 入口**

![Mirror Animation 的按钮位置](locations/all.png)

### 080 · Copy Pose

**Copy Pose**　用 Blender 原生姿势剪贴板记录所选骨骼。 [官方说明](https://animbot.ca/tooltips/zh/#copy_pose)

**animBot 官方按钮**　[![Copy Pose](animbot-icons/purple-copy_pose.png)](https://animbot.ca/tooltips/icons/purple/copy_pose.png)

**XBlender 入口**

![Copy Pose 的按钮位置](locations/pcopy.png)

### 081 · Paste Pose

**Paste Pose**　按原生骨名匹配规则粘贴姿势。 [官方说明](https://animbot.ca/tooltips/zh/#paste_pose)

**animBot 官方按钮**　[![Paste Pose](animbot-icons/purple-paste_pose.png)](https://animbot.ca/tooltips/icons/purple/paste_pose.png)

**XBlender 入口**

![Paste Pose 的按钮位置](locations/ppaste.png)

### Paste Mirror Pose

**Paste Flipped**　通过原生左右骨名匹配粘贴镜像姿势。自定义配对的当前姿势镜像请使用 Mirror Pose。 [官方说明](https://animbot.ca/versions/)

**animBot 官方按钮**　[![Paste Mirror Pose](animbot-icons/purple-paste_mirror_pose.png)](https://animbot.ca/tooltips/icons/purple/paste_mirror_pose.png)

**XBlender 入口**

![Paste Flipped 的按钮位置](locations/pflip.png)

### 077 · Copy Animation

**Copy Clip**　复制选骨的动画键、插值类型和手柄。开启 Preview Range 时只取范围内已有键。普通及镜像片段都能在当前会话内跨角色粘贴。 [官方说明](https://animbot.ca/tooltips/zh/#copy_animation)

**animBot 官方按钮**　[![Copy Animation](animbot-icons/purple-copy_animation.png)](https://animbot.ca/tooltips/icons/purple/copy_animation.png)

**XBlender 入口**

![Copy Clip 的按钮位置](locations/ccopy.png)

### 078 · Paste Insert Animation

**Insert**　片段首键落在播放头；把目标通道从播放头起的旧键后移“末键时刻减首键时刻再加一帧”。单源骨且只选一根目标骨时可改名映射。 [官方说明](https://animbot.ca/tooltips/zh/#paste_insert_animation)

**animBot 官方按钮**　[![Paste Insert Animation](animbot-icons/purple-paste_insert_animation.png)](https://animbot.ca/tooltips/icons/purple/paste_insert_animation.png)

**XBlender 入口**

![Insert 的按钮位置](locations/insert.png)

### 079 · Paste Replace Animation

**Replace**　仅替换匹配目标通道在片段跨度内的键。其他时段的键保留；缺失属性在 Blender 的操作报告中列出。 [官方说明](https://animbot.ca/tooltips/zh/#paste_replace_animation)

**animBot 官方按钮**　[![Paste Replace Animation](animbot-icons/purple-paste_replace_animation.png)](https://animbot.ca/tooltips/icons/purple/paste_replace_animation.png)

**XBlender 入口**

![Replace 的按钮位置](locations/replace.png)

### Paste Mirror Animation

**Paste Mirrored Clip**　在播放头按目标静止轴向镜像替换片段。单骨可显式指定目的骨，多骨按配对查找。在源键时刻采样，再使用线性插值连接。 [官方说明](https://animbot.ca/versions/)

**animBot 官方按钮**　[![Paste Mirror Animation](animbot-icons/purple-paste_mirror_animation.png)](https://animbot.ca/tooltips/icons/purple/paste_mirror_animation.png)

**XBlender 入口**

![Paste Mirrored Clip 的按钮位置](locations/mclip.png)

### 021 · Copy Key Times

**Copy Times**　在曲线编辑器选中键，记录其时刻并去重；这个剪贴板与动画片段剪贴板独立。 [官方说明](https://animbot.ca/tooltips/zh/#copy_key_times)

**animBot 官方按钮**　[![Copy Key Times](animbot-icons/green-copy_key_times.png)](https://animbot.ca/tooltips/icons/green/copy_key_times.png)

**XBlender 入口**

![Copy Times 的按钮位置](locations/times.png)

### 022 · Copy Color Key Times

**Copy by Type**　选择 Breakdown、Extreme 等 Blender 键类型，只记录类型匹配的键时刻。 [官方说明](https://animbot.ca/tooltips/zh/#copy_color_key_times)

**animBot 官方按钮**　[![Copy Color Key Times](animbot-icons/green-copy_color_key_times.png)](https://animbot.ca/tooltips/icons/green/copy_color_key_times.png)

**XBlender 入口**

![Copy by Type 的按钮位置](locations/ctype.png)

### 023 · Paste Merge Key Times

**Merge**　在目标曲线上按已存时刻补键，保留原有键。补键取各目标曲线自己的值。 [官方说明](https://animbot.ca/tooltips/zh/#paste_merge_key_times)

**animBot 官方按钮**　[![Paste Merge Key Times](animbot-icons/green-paste_merge_key_times.png)](https://animbot.ca/tooltips/icons/green/paste_merge_key_times.png)

**XBlender 入口**

![Merge 的按钮位置](locations/merge.png)

### 024 · Paste Insert Key Times

**Insert**　将记录的首个时刻对齐播放头，再按相对间隔补键。目标已有键保持原时刻。 [官方说明](https://animbot.ca/tooltips/zh/#paste_insert_key_times)

**animBot 官方按钮**　[![Paste Insert Key Times](animbot-icons/green-paste_insert_key_times.png)](https://animbot.ca/tooltips/icons/green/paste_insert_key_times.png)

**XBlender 入口**

![Insert 的按钮位置](locations/ins.png)

### 025 · Paste Replace Key Times

**Replace**　目标曲线在复制时间跨度内只保留匹配时刻；开启 Preview Range 时以预览范围作为替换边界。 [官方说明](https://animbot.ca/tooltips/zh/#paste_replace_key_times)

**animBot 官方按钮**　[![Paste Replace Key Times](animbot-icons/green-paste_replace_key_times.png)](https://animbot.ca/tooltips/icons/green/paste_replace_key_times.png)

**XBlender 入口**

![Replace 的按钮位置](locations/rep.png)

### 026 · Paste Tint Key Times

**Tag at Times**　把目标曲线上时刻匹配的已有键改为复制时指定的类型；普通 Copy Times 默认使用 Breakdown。不产生新键。 [官方说明](https://animbot.ca/tooltips/zh/#paste_tint_key_times)

**animBot 官方按钮**　[![Paste Tint Key Times](animbot-icons/green-paste_tint_key_times.png)](https://animbot.ca/tooltips/icons/green/paste_tint_key_times.png)

**XBlender 入口**

![Tag at Times 的按钮位置](locations/tag.png)

### 019 · Share Key Times

**Share Times**　取所选曲线键时刻的并集，再给每条目标曲线补齐。 [官方说明](https://animbot.ca/tooltips/zh/#share_key_times)

**animBot 官方按钮**　[![Share Key Times](animbot-icons/green-share_key_times.png)](https://animbot.ca/tooltips/icons/green/share_key_times.png)

**XBlender 入口**

![Share Times 的按钮位置](locations/share.png)

### 020 · Share Key Times From Last Selected

**Share Active Times**　以活动曲线为参考，给其余选中通道补齐相同键时刻，保留额外键。 [官方说明](https://animbot.ca/tooltips/zh/#share_key_times_from_last_selected)

**animBot 官方按钮**　[![Share Key Times From Last Selected](animbot-icons/green-share_key_times_from_last_selected.png)](https://animbot.ca/tooltips/icons/green/share_key_times_from_last_selected.png)

**XBlender 入口**

![Share Active Times 的按钮位置](locations/shareref.png)
