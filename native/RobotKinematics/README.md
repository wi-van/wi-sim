# RobotKinematics

这是正逆运动学算法 DLL 的独立 C++ 工程。公开接口位于 `robot_kinematics.h`：

- `rk_forward` 输入 6 个弧度关节角，输出基座和 J1～J6 共 7 个行主序 4×4 位姿矩阵。
- `rk_inverse` 输入行主序目标法兰位姿和 6 个种子关节角，输出一组弧度关节解。
- 坐标长度单位统一为米，返回 `RK_SUCCESS` 表示成功。

当前 `.cpp` 是安全占位实现，返回 `RK_NOT_IMPLEMENTED`。把对应函数体替换为你的算法即可；请保留函数名、参数和调用约定，以免 C# 适配层失效。

生成解决方案后，`RobotKinematics.dll` 输出到 `native/out`。当前 WPF 应用尚未调用该接口；添加 C# 适配层时，再将 DLL 复制到应用输出目录。Debug 配置还会生成 PDB，便于从 C# 进入 C++ 断点调试。
