# 第三阶段 · 曲线精修

入口为 **曲线编辑器 → N → Refine → Curve Refinement**。通道选择决定修改哪些 F-Curve，键选择决定处理曲线上的哪一段。参考骨骼入口另设在 **3D 视图 → Pose Mode → N → Animation → Character Reuse**。

![第三阶段 · 曲线精修面板全景](curve-refinement.png)

参考采样针对活动 Action 插槽内的本地动画曲线。约束后世界空间回烘属于第四阶段。切线名称沿用调研目录，算法基于 Blender 的 Bézier 手柄。主曲线在 Apply Delta 时写回；同一次基线只应用一次。

### 017 · Bake From Last Selected

**Bake to Active Bone Times**　在姿势模式选择目标骨与最后激活的参考骨。按参考骨现有键时刻重采样其他选骨的本地 Action 曲线。曲线模式下也可用 Bake to Active Curve Times 对单条参考曲线执行同一工作流。 [官方说明](https://animbot.ca/tooltips/zh/#bake_from_last_selected)

**animBot 官方按钮**　[![Bake From Last Selected](animbot-icons/green-bake_from_last_selected.png)](https://animbot.ca/tooltips/icons/green/bake_from_last_selected.png)

**XBlender 入口**

![Bake to Active Bone Times 的按钮位置](locations/boneref.png)

### 012 · Bake on Ones

**Bake Each Frame**　在曲线编辑器选择区间两端及内部需要处理的键，用原生 Bake Keys 在选段内逐帧补键。 [官方说明](https://animbot.ca/tooltips/zh/#bakeon_ones)

**animBot 官方按钮**　[![Bake on Ones](animbot-icons/green-bake_on_ones.png)](https://animbot.ca/tooltips/icons/green/bake_on_ones.png)

**XBlender 入口**

![Bake Each Frame 的按钮位置](locations/each.png)

### 013 · Bake on Twos

**Bake Interval → 2**　在预览范围内按两帧采样，重建目标曲线的键分布，同时保留范围终点。 [官方说明](https://animbot.ca/tooltips/zh/#bakeon_twos)

**animBot 官方按钮**　[![Bake on Twos](animbot-icons/green-bake_on_twos.png)](https://animbot.ca/tooltips/icons/green/bake_on_twos.png)

**XBlender 入口**

![Bake Interval → 2 的按钮位置](locations/interval.png)

### 014 · Bake on Threes

**Bake Interval → 3**　按三帧采样；可先设置 Preview Range 来限定目标区段。 [官方说明](https://animbot.ca/tooltips/zh/#bakeon_threes)

**animBot 官方按钮**　[![Bake on Threes](animbot-icons/green-bake_on_threes.png)](https://animbot.ca/tooltips/icons/green/bake_on_threes.png)

**XBlender 入口**

![Bake Interval → 3 的按钮位置](locations/interval.png)

### 015 · Bake on Fours

**Bake Interval → 4**　按四帧采样，适合先检查较低采样密度下的动作节奏。 [官方说明](https://animbot.ca/tooltips/zh/#bakeon_fours)

**animBot 官方按钮**　[![Bake on Fours](animbot-icons/green-bake_on_fours.png)](https://animbot.ca/tooltips/icons/green/bake_on_fours.png)

**XBlender 入口**

![Bake Interval → 4 的按钮位置](locations/interval.png)

### 016 · Bake Custom Interval

**Bake Interval → Frame Interval**　指定正整数间隔。关闭预览范围时取所选通道的键时刻总跨度。 [官方说明](https://animbot.ca/tooltips/zh/#bake_custom_interval)

**animBot 官方按钮**　[![Bake Custom Interval](animbot-icons/green-bake_custom_interval.png)](https://animbot.ca/tooltips/icons/green/bake_custom_interval.png)

**XBlender 入口**

![Bake Interval → Frame Interval 的按钮位置](locations/interval.png)

### 032 · Simplify Bake Keys

**Reduce Keys / Bake Each Frame**　Reduce Keys 以 0.01 为默认误差参数执行 Blender 原生减键，F9 可调整。Bake Each Frame 用于加密。先选中需要处理的键。 [官方说明](https://animbot.ca/tooltips/zh/#simplify_bake_keys)

**animBot 官方按钮**　[![Simplify Bake Keys](animbot-icons/green-sb.png)](https://animbot.ca/tooltips/icons/green/sb.png)

**XBlender 入口**

![Reduce Keys / Bake Each Frame 的按钮位置](locations/reduce.png)

### 054 · Best Guess Tangent

**Smart**　依据邻段斜率选择原生矢量或自动钳制手柄，作为第一轮切线整理。 [官方说明](https://animbot.ca/tooltips/zh/#best_guess_tangent)

**animBot 官方按钮**　[![Best Guess Tangent](animbot-icons/orange-best_guess_tangent.png)](https://animbot.ca/tooltips/icons/orange/best_guess_tangent.png)

**XBlender 入口**

![Smart 的按钮位置](locations/smart.png)

### 055 · Polished Tangent

**Polished**　同向斜率用调和平均，局部极值处放平。用于压低姿势之间的过冲。 [官方说明](https://animbot.ca/tooltips/zh/#polished_tangent)

**animBot 官方按钮**　[![Polished Tangent](animbot-icons/orange-polished_tangent.png)](https://animbot.ca/tooltips/icons/orange/polished_tangent.png)

**XBlender 入口**

![Polished 的按钮位置](locations/polish.png)

### 056 · Flow Tangent

**Flow**　从前后邻键中心差分得到共同斜率，保留通过当前键的动势。 [官方说明](https://animbot.ca/tooltips/zh/#flow_tangent)

**animBot 官方按钮**　[![Flow Tangent](animbot-icons/orange-flow_tangent.png)](https://animbot.ca/tooltips/icons/orange/flow_tangent.png)

**XBlender 入口**

![Flow 的按钮位置](locations/flow.png)

### 057 · Bounce Tangent

**Bounce**　出入手柄分别沿前后线段定向，形成碰撞或急停所需的锐角。 [官方说明](https://animbot.ca/tooltips/zh/#bounce_tangent)

**animBot 官方按钮**　[![Bounce Tangent](animbot-icons/orange-bounce_tangent.png)](https://animbot.ca/tooltips/icons/orange/bounce_tangent.png)

**XBlender 入口**

![Bounce 的按钮位置](locations/bounce.png)

### 053 · Cycle Match Tangent

**Match Cycle**　让末键入切线匹配首键出切线。先自行匹配首尾姿势，再用此入口匹配接缝速度。 [官方说明](https://animbot.ca/tooltips/zh/#cycle_match_tangent)

**animBot 官方按钮**　[![Cycle Match Tangent](animbot-icons/orange-cycle_match_tangent.png)](https://animbot.ca/tooltips/icons/orange/cycle_match_tangent.png)

**XBlender 入口**

![Match Cycle 的按钮位置](locations/cycle.png)

### 058 · Native Tangents

**Native Handle Types**　从下拉菜单选择 Blender 原生手柄类型。分段插值仍可从曲线编辑器 Key 菜单设置。 [官方说明](https://animbot.ca/tooltips/zh/#native_tangents)

**animBot 官方按钮**　[![Native Tangents](animbot-icons/orange-auto_tangent.png)](https://animbot.ca/tooltips/icons/orange/auto_tangent.png)

**XBlender 入口**

![Native Handle Types 的按钮位置](locations/native.png)

### 059 · Blend to Best Guess Tangent

**Blend Tangents → Smart**　选择 Smart 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。自动推断适合的类型。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_best_guess_tangent)

**animBot 官方按钮**　[![Blend to Best Guess Tangent](animbot-icons/orange-bbgt.png)](https://animbot.ca/tooltips/icons/orange/bbgt.png)

**XBlender 入口**

![Blend Tangents → Smart 的按钮位置](locations/blend.png)

### 060 · Blend to Polished Tangent

**Blend Tangents → Polished**　选择 Polished 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。向抑制极值过冲的切线靠近。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_polished_tangent)

**animBot 官方按钮**　[![Blend to Polished Tangent](animbot-icons/orange-bpt.png)](https://animbot.ca/tooltips/icons/orange/bpt.png)

**XBlender 入口**

![Blend Tangents → Polished 的按钮位置](locations/blend.png)

### 061 · Blend to Flow Tangent

**Blend Tangents → Flow**　选择 Flow 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。向贯穿邻键的动势靠近。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_flow_tangent)

**animBot 官方按钮**　[![Blend to Flow Tangent](animbot-icons/orange-bfwt.png)](https://animbot.ca/tooltips/icons/orange/bfwt.png)

**XBlender 入口**

![Blend Tangents → Flow 的按钮位置](locations/blend.png)

### 062 · Blend to Bounce Tangent

**Blend Tangents → Bounce**　选择 Bounce 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。向尖锐的左右独立斜率靠近。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_bounce_tangent)

**animBot 官方按钮**　[![Blend to Bounce Tangent](animbot-icons/orange-bbt.png)](https://animbot.ca/tooltips/icons/orange/bbt.png)

**XBlender 入口**

![Blend Tangents → Bounce 的按钮位置](locations/blend.png)

### 063 · Blend to Auto Tangent

**Blend Tangents → Auto**　选择 Auto 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。使用 Blender 自动手柄作为目标。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_auto_tangent)

**animBot 官方按钮**　[![Blend to Auto Tangent](animbot-icons/orange-bat.png)](https://animbot.ca/tooltips/icons/orange/bat.png)

**XBlender 入口**

![Blend Tangents → Auto 的按钮位置](locations/blend.png)

### 064 · Blend to Spline Tangent

**Blend Tangents → Spline**　选择 Spline 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。使用邻键差分构造样条方向。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_spline_tangent)

**animBot 官方按钮**　[![Blend to Spline Tangent](animbot-icons/orange-bst.png)](https://animbot.ca/tooltips/icons/orange/bst.png)

**XBlender 入口**

![Blend Tangents → Spline 的按钮位置](locations/blend.png)

### 065 · Blend to Clamped Tangent

**Blend Tangents → Clamped**　选择 Clamped 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。使用自动钳制手柄。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_clamped_tangent)

**animBot 官方按钮**　[![Blend to Clamped Tangent](animbot-icons/orange-bct.png)](https://animbot.ca/tooltips/icons/orange/bct.png)

**XBlender 入口**

![Blend Tangents → Clamped 的按钮位置](locations/blend.png)

### 066 · Blend to Linear Tangent

**Blend Tangents → Linear**　选择 Linear 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。向相邻线段方向靠近。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_linear_tangent)

**animBot 官方按钮**　[![Blend to Linear Tangent](animbot-icons/orange-blt.png)](https://animbot.ca/tooltips/icons/orange/blt.png)

**XBlender 入口**

![Blend Tangents → Linear 的按钮位置](locations/blend.png)

### 067 · Blend to Flat Tangent

**Blend Tangents → Flat**　选择 Flat 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。向水平手柄靠近。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_flat_tangent)

**animBot 官方按钮**　[![Blend to Flat Tangent](animbot-icons/orange-bft.png)](https://animbot.ca/tooltips/icons/orange/bft.png)

**XBlender 入口**

![Blend Tangents → Flat 的按钮位置](locations/blend.png)

### 068 · Blend to Plateau Tangent

**Blend Tangents → Plateau**　选择 Plateau 作为目标手柄形状，以 Strength 指定混合比例，Side 可选双侧、仅入或仅出。在局部极值形成平台。 [官方说明](https://animbot.ca/tooltips/zh/#blendto_plateau_tangent)

**animBot 官方按钮**　[![Blend to Plateau Tangent](animbot-icons/orange-bplt.png)](https://animbot.ca/tooltips/icons/orange/bplt.png)

**XBlender 入口**

![Blend Tangents → Plateau 的按钮位置](locations/blend.png)

### 035 · Time Offsetter Stagger

**Stagger Channels**　按曲线通道遍历顺序把曲线错开。第一条作基准，后续每条递增一个步长；F9 可设 Frame Step。保留原键时刻，在偏移时刻取值。 [官方说明](https://animbot.ca/tooltips/zh/#time_offsetter_stagger)

**animBot 官方按钮**　[![Time Offsetter Stagger](animbot-icons/green-ts.png)](https://animbot.ca/tooltips/icons/green/ts.png)

**XBlender 入口**

![Stagger Channels 的按钮位置](locations/stagger.png)

### 027 · Connect to Neighbors

**Connect Left**　选择需衔接的连续键段，把整段沿数值轴平移，令段首接上左邻姿势，保留段内的相对变化。 [官方说明](https://animbot.ca/tooltips/zh/#connectto_neighbors)

**animBot 官方按钮**　[![Connect to Neighbors](animbot-icons/green-cn.png)](https://animbot.ca/tooltips/icons/green/cn.png)

**XBlender 入口**

![Connect Left 的按钮位置](locations/connect.png)

### 029 · Gap Stitcher

**Stitch Gap**　把所选段首接到左邻键。偏移按平滑权重向段尾消退，至少选两键时末键原值保留。 [官方说明](https://animbot.ca/tooltips/zh/#gap_stitcher)

**animBot 官方按钮**　[![Gap Stitcher](animbot-icons/green-gs.png)](https://animbot.ca/tooltips/icons/green/gs.png)

**XBlender 入口**

![Stitch Gap 的按钮位置](locations/stitch.png)

### 100 · Master Spline

**Create Guide Curve / Capture Guide / Apply Delta**　选中目标曲线，用 Create Guide Curve 建立单独的零值主曲线，在 Animation Guides 组中编辑它，再用 Apply Delta 向目标键叠加差量。也可把一条现有曲线设为活动曲线并 Capture Guide。目标键发生冲突时中止写回。 [官方说明](https://animbot.ca/tooltips/zh/#master_spline)

**animBot 官方按钮**　[![Master Spline](animbot-icons/turquoise-master_spline.png)](https://animbot.ca/tooltips/icons/turquoise/master_spline.png)

**XBlender 入口**

![Create Guide Curve / Capture Guide / Apply Delta 的按钮位置](locations/master.png)
