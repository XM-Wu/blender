# Hoshina 绑定与求解器

本页记录改造前的 Hoshina 测试绑定 XBiped Guide.001.Rig。旧绑定有 2,506 根骨，启用变形的有 256 根；按集合设置可见 571 根，Mechanism 集合隐藏 1,815 根。另有 258 根骨的独立引导骨架。骨骼总数、可见数、变形数以及一次编辑实际触发的求值量，应分别统计。

例如 collar_001 通过 Copy Transforms 跟随 FK.collar_001。spine_04 使用名为 Skin Bind 的 Child Of 跟随 MCH.Bind.spine_C0_4_jnt。修改绑定前先检查目标、空间、逆绑定矩阵，以及动画和导出引用。[绑定生成器](../../scripts/startup/xbone_rigging/biped_skeleton.py)

Hoshina 的 130 根 Display.Link 骨各带 Copy Location 和 Stretch To。对脊柱、衣领 FK、马尾 FK 的三个测试姿势分别禁用全部 260 个连线约束，256 根变形骨的求值矩阵最大差值均为零。该实验验证了这些姿势的变形输出。删除前还要检查已有文件中的自定义引用及视口连线。

旧版 LocalFrames.rotation 用 5 根机制骨提取一次局部旋转，需要缩放输出时用 10 根。Hoshina 有 71 组，其中 14 组带缩放，共 425 根。新实现保留 156 根输出骨。在同一 Hoshina 副本上同时转换控制器连线和矩阵运算后，成品有 2,107 根骨、1,801 个骨骼约束和 829 条对象驱动。[生成器](../../scripts/startup/xbone_rigging/affine.py) · [控制器实现](controller-design.md)
