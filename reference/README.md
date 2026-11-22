# reference/CoreReference —— 核心算法参考实现

这是本人在搭建阶段实现并**通过数值测试**的完整版核心算法（正运动学、解析逆解、
OBB 碰撞检测、PTP 运动规划），按你的要求不参与构建，仅供实现骨架时参考。

## 内容

| 文件 | 说明 |
|---|---|
| `RobotModel.cs` | 含 `Forward()` 正运动学的完整版本（DH 表与骨架版一致） |
| `InverseKinematics.cs` | Pieper 解析逆解（肩×肘×腕 8 分支、奇异处理、最近解选择） |
| `Collision.cs` | OBB×OBB SAT、球×OBB、球×球 |
| `Station.cs` | 含 `LinkWorldObbs` / `EvaluateCollisions` 的完整版 |
| `MotionPlanner.cs` | 同步梯形速度 PTP 规划 |
| `MathUtil.cs` / `Obstacle.cs` | 依赖的数学工具与数据结构（与骨架版相同，保证自洽） |
| `ReferenceTests.Program.cs` | 当时的验证测试（FK 位姿、IK 往返、碰撞深度、PTP） |

## 关键约定（实现你自己的算法时务必保持）

1. **行向量约定**：System.Numerics 矩阵按 `v' = v·M`（行向量）使用，平移存放在
   `M41/M42/M43`。`MathUtil.Dh` 已实现经典 DH 变换的行向量形式：
   `CreateRotationX(α)·Tx(a)·Tz(d)·Rz(θ)`（同号反序）。
2. **FK 链式关系**：`T0_i = A_i · T0_{i-1}`（新矩阵左乘）。把 7 个位姿
   `T0_0..T0_6` 返回给渲染层，链节 i 用 `T0_{i-1}` 做局部变换。
3. **行向量矩阵 → gp_Trsf（OCCT 列约定）**：两者互为转置，
   `gp_Trsf = Mᵀ`（见 `OcctUtil.TrsfFromMatrix` 与 native 的 `TrsfFromRowMajor`）。
4. **距离约定**：`BRepExtrema_DistShapeShape::Value()` 返回的是最小距离的平方。
5. 机器人 DH 表（α: 0/−90/+90/−90/+90/0，尺寸仿 ABB IRB 120）与关节限位见骨架版
   `RobotModel.cs`，两者保持一致。
