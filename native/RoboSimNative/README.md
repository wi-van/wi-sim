# Visual Studio C++ 工程

打开根目录 `RoboSim.slnx`，在 `native / RoboSimNative` 下查看 `robo_sim.cpp` 和 `robo_sim.h`。将 `RoboSim.App` 设置为启动项目，选择 `Debug | x64` 或 `Release | x64` 后生成解决方案。

这是一个 Visual C++ Makefile 工程：Visual Studio 提供源码导航和 IntelliSense，生成操作调用 `native/build_native.ps1`，复用本项目的 OCCT 和本地 Windows SDK。Debug 使用 `/Od /Zi` 并输出 PDB；Release 使用 `/O2`。两种配置都输出到 `native/out`，随后由应用工程复制到运行目录。不要同时构建两种配置。

整个混合解决方案请使用 Visual Studio 的 MSBuild，而不是 `dotnet build RoboSim.slnx`：

```powershell
& 'D:\VisualStudio\MSBuild\Current\Bin\MSBuild.exe' RoboSim.slnx /t:Build /p:Configuration=Release /p:Platform=x64
```

只构建 C# 时仍可使用 `dotnet build src/RoboSim.App/RoboSim.App.csproj -c Release`，但需先生成原生 DLL。

当前脚本使用本机 `D:\VisualStudio` 的 C++ 工具链，以及仓库 `deps` 下的 OCCT 和 SDK。换电脑时需调整脚本中的工具链路径并准备依赖。调试原生代码时，在 WPF 启动项目的调试设置中启用本机代码调试。

`RoboSimNative` 是现有渲染模块。独立的 `RobotKinematics` 工程用于实现正逆运动学；接口见 `native/RobotKinematics/robot_kinematics.h`，占位实现见同目录的 `.cpp` 文件。
