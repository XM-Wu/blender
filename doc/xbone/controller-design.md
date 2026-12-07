# 控制器实现取舍

当前生成器已实现下面前两项。已保存的旧绑定继续使用其原有约束；新建或显式重建才采用新的表示。[绑定记录](rig-evaluation.md)

1. 控制骨保存两个端点的整数标识。视口从求值后的关节取得端点位置，按照控制骨的可见性绘线。新生成的连线不占用额外骨骼、约束或隐藏驱动。用户脚本可能引用旧的具名显示骨，因此不在打开文件时自动迁移。
2. LocalFrames 使用 Copy Transforms 的 XBONE_FRAME 与 XBONE_SCALE 模式。原生代码复用 Damped Track 和 Locked Track 的数学运算，提取沿 X、Y 对齐的旋转框架，以及在框架中测得的带符号缩放。保留 QR、Relative 和需要的 Scale 输出，供其他组件引用。变更此处时检查非均匀缩放、负缩放、空间切换、IK/FK 混合、保存重开和导出。
3. 用依赖图明确登记输入与输出。跨肢体目标、父级变换和驱动也可能让缓存失效。只有相同输入序列下的端到端与组件计时才能确认收益。旧绑定可继续用原求值路径，新建或显式重建时采用验证后的实现。

Auto-Rig Pro 公开文档区分主、次、变形、参考和内部机制骨。Twist 方案保留真实可导出扭转骨；Bendy Bones 方案每肢两个次级控制器并由 B-Bone 系统内部求值；Additive 可使用额外骨架。其资料支持按输出要求选择实现方式，未提供与 Hoshina 同机同角色的时延对照。[ARP 绑定组织](https://www.lucky3d.fr/auto-rig-pro/doc/rig_behaviour_doc.html) · [次级控制器模式](https://www.lucky3d.fr/auto-rig-pro/doc/auto_rig.html) · [导出约定](https://www.lucky3d.fr/auto-rig-pro/doc/ge_export_doc.html)
