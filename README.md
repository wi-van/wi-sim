# Wi-Sim 机器人工作站

桌面界面使用 Qt 6 Widgets，三维视口使用 QOpenGLWidget，正运动学调用独立的 RobotKinematics.dll。

### 在 Visual Studio 中编译和调试

打开 `RoboSim.slnx`，选择 **Debug | x64**，启动项目为解决方案根节点下的 **WiSim**，按 **F5**。可以在 `src/qt/main.cpp` 的 `main` 或 `native/RobotKinematics/robot_kinematics.cpp` 的 `rk_forward` 中设置断点。后者会在添加机器人或调整关节时触发。

WiSim 项目使用 MSVC 和根目录的 CMake 构建定义。Debug 和 Release 分别输出到 `out/qt-vs/Debug` 和 `out/qt-vs/Release`，构建会同时准备 Qt 运行库、平台插件和模型资源。Debug 目录中包含应用和运动学 DLL 的 PDB。

本机已配置 Qt 6.8.3 MSVC x64。其他机器需安装 Visual Studio 的 C++ 桌面开发工具、CMake、Ninja、Windows SDK，并准备 Eigen 头文件。默认 Qt 路径为 `deps/qt/6.8.3/msvc2022_64`，可通过 MSBuild 属性或启动 VS 前的环境变量 `QtRoot` 指向其他 MSVC x64 Qt 安装。

### 使用 MinGW 从命令行构建

安装 Qt 6（Widgets、OpenGL、OpenGLWidgets）、CMake 和对应的 C++ 编译器。将 Eigen 头文件放在 `deps/eigen/Eigen`，或在配置时传入 `-DEIGEN_INCLUDE_DIR=<包含 Eigen 文件夹的路径>`。本机 Qt 安装在 `deps/qt/6.8.3/mingw_64`；其他安装位置可通过 `QTDIR` 指定。在编译器和 Ninja 已加入 PATH 的 PowerShell 中运行：

```powershell
$env:PATH = "$(Resolve-Path deps/qt/Tools/mingw1310_64/bin);$env:PATH"
cmake --preset qt-mingw
cmake --build --preset qt-mingw
& "./deps/qt/6.8.3/mingw_64/bin/windeployqt.exe" --release --no-translations out/qt-release/WiSim.exe
./out/qt-release/WiSim.exe --robot Fanuc
```

机器人库扫描可执行文件旁的 `data/robot`。当前 FANUC M-710iC/70 有完整网格和关节参数，支持多实例。滚轮缩放、左键旋转、右键或中键平移。右侧显示机器人 Base 下的法兰位姿（零工具偏置），位置为 mm、W/P/R 为度。TCP 目标可按机器人保存于当前会话和读回。逆运动学由原 DLL 预留。命令行支持 `--robot Fanuc --joints "0,20,-30,0,15,0" --screenshot scene.png`。
