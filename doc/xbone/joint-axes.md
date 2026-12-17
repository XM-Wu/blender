# 关节坐标系

## 转为原生骨架

在物体模式激活 XBone，选择 **Object → Convert → Native Armature**，或右键选择 **Convert To → Native Armature**。脚本入口为 `bpy.ops.object.xbone_to_armature()`。转换直接修改活动骨架，可撤销。共享骨架数据时先创建单用户副本。

转换保留静止坐标系、层级和动画引用，沿局部 +Y 显示原生骨尾。骨尾不一定指向子关节。转换后请检查依赖骨尾的 IK 约束。回归测试见 [bl_xbone_to_armature.py](../../tests/python/bl_xbone_to_armature.py)。

## 静止坐标系与子关节方向

标准 Biped 的蒙皮关节层级与静止坐标系参考 Maya 2027 mGear Shifter。文档指定 joint X 为纵轴。XBone 的 Orient Joints 可以选择主轴；主轴为 X 时，测试检查父关节的局部 +X 对齐指向子关节的方向。Blender 编辑骨的 head 到 tail、XBone 的父子关节点连线、求解器内部用于曲线采样的轴是不同的量。[绑定说明](../xbone_rigging.md) · [定向回归测试](../../tests/python/bl_xbone_orient.py)

在已有角色上使用实际静止矩阵并明确目标子骨。Hoshina 的上臂、前臂、大腿与相应 roll 子骨沿 +X；分叉处 spine_04 到 neck_01 的方向与局部 +Y 点积约 0.973。比较轴向时，应在同一坐标空间取归一化的静止矩阵列和关节点差向量。
