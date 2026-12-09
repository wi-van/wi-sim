# RobotKinematics

这是正逆运动学算法 DLL 的独立 C++ 工程。公开接口位于 `robot_kinematics.h`：

- `rk_forward` 输入 6 个关节角（度）、DH 参数和关节方向，输出基座和 J1～J6 共 7 个行主序 4×4 位姿矩阵。
- `rk_inverse` 预留目标法兰位姿、种子关节角及结果缓冲区，目前返回 `RK_NOT_IMPLEMENTED`。
- 坐标长度单位统一为米，返回 `RK_SUCCESS` 表示成功。

Qt 应用直接调用 DLL。构建解决方案中的 WiSim 时，CMake 将 DLL 放在同一配置的 WiSim.exe 旁边，Debug 配置同时生成 PDB。单独构建 RobotKinematics.vcxproj 时，输出在 `native/out`。
