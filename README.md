# RoboSim —— RoboDK 式机器人仿真软件雏形（C# WPF + 原生 OCCT）

一个机器人离线编程/仿真软件的最小骨架：**场景渲染用原生 Open CASCADE（OCCT C++，从 7.8.1 源码构建）**，
UI 用 **C# WPF**，核心算法（正逆运动学、碰撞检测、运动规划）**只留骨架，由你实现**。

## 架构

```
┌─────────────────────────────────────────────────────────────┐
│ RoboSim.App（WPF，net10.0-windows）                          │
│   机器人库 / 场景树 / 所选机器人关节控制 / 状态栏              │
│   截图模式：--screenshot <路径>                               │
└───────────────┬──────────────────────────┬──────────────────┘
                │                          │
┌───────────────▼───────────────┐  ┌───────▼────────────────────┐
│ RoboSim.Occt（C# 渲染层）     │  │ RoboSim.Core（C#，纯结构+骨架）│
│  OcctViewHost：WPF HwndHost   │  │  RobotModel：DH 表/限位/尺寸  │
│  OcctScene：场景封装          │  │  Station/Obstacle：场景结构   │
│  NativeInterop：P/Invoke      │  │  MathUtil：DH 矩阵/RPY/工具   │
└───────────────┬───────────────┘  │  Kinematics：演示模型正运动学 │
                │ P/Invoke (C ABI)  │  InverseKinematics：【骨架】   │
┌───────────────▼───────────────┐  │  CollisionDetector：【骨架】   │
│ RoboSimNative.dll（原生 C++） │  │  MotionPlan：PTP【骨架】       │
│  OCCT 7.8.1：V3d_Viewer + AIS │  └─────────────────────────────┘
│  BRep 基本体 / 相机 / Dump     │
└───────────────────────────────┘
```

- **原生渲染**：`native/RoboSimNative/`（C++）用经典 OCCT API（`V3d_Viewer`、`WNT_Window`、
  `AIS_InteractiveContext`、`BRepPrimAPI_*`）实现，导出 `extern "C"` 接口供 C# P/Invoke。
  3D 子窗口接收鼠标消息，并将左键拖动、中键拖动和滚轮操作传给 OCCT 相机。
- **核心算法由你实现**：`src/RoboSim.Core` 里 4 个类只有签名 + TODO 桩；
  我搭框架时写过的**完整参考实现**在 `reference/CoreReference/`（不参与构建），
  包括经过数值测试的正运动学、Pieper 解析逆解、OBB SAT 碰撞、梯形 PTP。

## 目录结构

```
E:\wi-sim\
├─ RoboSim.slnx
├─ NuGet.config                    # 本地包源（nuget.org 兜底）
├─ native\
│  ├─ build_occt.ps1               # ★ 从源码全量构建 OCCT 17 个模块 → deps\occt\{inc,lib,bin}
│  ├─ build_native.ps1             # ★ 编译 RoboSimNative.dll → native\out
│  ├─ build_cl.bat                 #   导入 vcvars64 + NuGet Windows SDK 的 cl/link 包装器
│  └─ RoboSimNative\
│     ├─ robo_sim.h / robo_sim.cpp #   C 接口 + OCCT 实现（ASCII 编码，勿用中文注释）
│     ├─ Font_FTFontStub.cxx       #   无 freetype：字体接口空桩
│     ├─ OpenGl_TextStub.cxx       #   无字体渲染：OpenGl 文字空桩
│     ├─ StdPrs_FontStub.cxx       #   3D 文字相关空桩
│     └─ Media_TimerStub.cxx       #   无 ffmpeg：动画计时器空桩
├─ src\
│  ├─ RoboSim.Core\                # ★ 结构 + 算法骨架（待你实现）
│  │  ├─ RobotModel.cs             #   DH 表 / 关节限位 / 尺寸
│  │  ├─ Kinematics.cs             #   演示模型正运动学（当前 UI 不使用）
│  │  ├─ InverseKinematics.cs      #   【骨架】解析逆解
│  │  ├─ CollisionDetector.cs      #   【骨架】碰撞检测
│  │  ├─ MotionPlanner.cs          #   【骨架】PTP 规划
│  │  ├─ Station.cs / Obstacle.cs  #   场景结构
│  │  └─ MathUtil.cs               #   DH 矩阵 / RPY / 对齐等工具
│  ├─ RoboSim.Occt\                # 渲染层（C# 封装原生 DLL）
│  │  ├─ OcctViewHost.cs           #   HwndHost：WPF 里嵌 OCCT 子窗口
│  │  ├─ OcctScene.cs              #   场景构建 / 链节更新 / 碰撞染色
│  │  ├─ NativeInterop.cs          #   P/Invoke 声明
│  │  └─ OcctUtil.cs               #   矩阵→double[16]、颜色
│  └─ RoboSim.App\                 # WPF 主程序（RoboSim.exe）
├─ tests\RoboSim.Tests\            # 结构数据 + 骨架行为测试（18 项）
├─ reference\CoreReference\        # ★ 完整算法参考实现（不参与构建）
└─ deps\
   ├─ occt\                        # ★ 源码构建产物：inc\（头文件）/ lib\（导入库）/ bin\（17 个 DLL）
   ├─ occt-src\OCCT-7_8_1\         # OCCT 7.8.1 源码（含少量本地化补丁，见下文）
   ├─ winsdk\ + winsdk-x64\        # Windows SDK 头文件/导入库（NuGet Microsoft.Windows.SDK.CPP[.x64]）
   └─ *.nupkg / *.zip              # 依赖包缓存
```

## 构建步骤

> 前置：VS 2026（C++ 工具集，`cl.exe`/`link.exe`）。Windows SDK 不要求系统安装，
> 已通过 NuGet 包 `Microsoft.Windows.SDK.CPP`（头文件）+ `.x64`（导入库）提供。

### 1.（一次性）从源码构建 OCCT

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File E:\wi-sim\native\build_occt.ps1
```

- 构建 17 个模块（TKernel … TKOpenGl），产物落在 `deps\occt\{inc,lib,bin}`；
  已构建的模块会自动跳过，重跑即增量。
- **本地化说明**（改动在 `deps\occt-src\OCCT-7_8_1` 内）：
  - 无 freetype/ffmpeg：跳过 `Font`/`Media` 包与相关文件，用 `native\RoboSimNative\*Stub.cxx` 空桩补齐符号；
    因此**没有 3D 文字/三轴仪标签/动画计时器**（场景不受影响）。
  - `NCollection_BaseAllocator::CommonBaseAllocator()` 由函数级静态改为文件级静态（规避托管宿主下的初始化问题）。

### 2. 编译原生渲染模块

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File E:\wi-sim\native\build_native.ps1
```

产物：`native\out\RoboSimNative.dll`（链接 `deps\occt` 的导入库）。

### 3. 构建 C# 侧并运行

```powershell
cd E:\wi-sim
dotnet build -c Release
dotnet run --project tests\RoboSim.Tests -c Release   # 结构/骨架测试（18 项）
.\src\RoboSim.App\bin\Release\net10.0-windows\win-x64\RoboSim.exe
```

App 构建会把 `deps\occt\bin\*.dll` 与 `RoboSimNative.dll` 拷到输出目录。

### 4. 截图验证（无头自检）

```powershell
.\src\RoboSim.App\bin\Release\net10.0-windows\win-x64\RoboSim.exe --screenshot E:\wi-sim\shots\home.png
```

会弹出窗口约 1.5 秒，自动保存 `home.occt.png`（**OCCT Dump，权威画面**）与
`home.bmp`（WPF 窗口抓屏；OpenGL 子窗口内容是黑的，属正常）后退出。

## 你要实现的 4 个算法（都在 `src\RoboSim.Core`）

| 类 | 签名 | 说明 |
|---|---|---|
| `Kinematics.Forward(robot, q)` | `Matrix4x4[]`（7 个） | 正运动学，链节 i 用 `T0_{i-1}` |
| `Kinematics.EndEffector(robot, q)` | `(Vector3, Quaternion)` | 末端 TCP 位姿（状态栏显示用） |
| `InverseKinematics.Solve(robot, pos, rot, current)` | `IkResult` | 解析逆解，多分支选最近解 |
| `CollisionDetector.Evaluate(station, q)` | `List<CollisionPair>` | 命中链节自动染红 |
| `MotionPlan(q0, q1, v, a)` | `Duration` + `Sample(t)` | PTP 动画用，`Duration=0` 表示不动 |

参考实现：`reference/CoreReference/`（含当时的数值测试 `ReferenceTests.Program.cs`）。

### 关键约定（实现时务必保持一致）

1. **行向量约定**：`System.Numerics` 矩阵按 `v' = v·M`，平移在 `M41/M42/M43`。
   `MathUtil.Dh(a, α, d, θ) = CreateRotationX(α)·Tx(a)·Tz(d)·Rz(θ)`（同号反序）。
2. **FK 链式关系**：`T0_i = A_i · T0_{i-1}`（新矩阵**左乘**）。
3. **C# 矩阵 → gp_Trsf**：两者互为转置（C# 行向量 ↔ OCCT 列约定）。
   渲染层已处理好（`OcctUtil.ToRowMajor16` + 原生 `TrsfFromRowMajor`），你只需产出标准行向量矩阵。
4. **碰撞对命名**：链节用 `J1..J6`/`基座`，障碍物用场景里的名字（如 `工作台`），
   渲染层按 `pair.A == "J{i}"` 决定染色。
5. 机器人 DH 表（α: 0/−90/+90/−90/+90/0，尺寸仿 ABB IRB 120）与关节限位见
   `RobotModel.cs`，链节 i 的梁几何为「帧 i−1 原点到 (a_i, 0, d_i)」+ 原点关节球。

## UI 功能

- 工作站初始为空。顶部「添加机器人」扫描 `data/robot/*.robot`，可向场景添加 FANUC M-710iC/70 和 KUKA KR 210 R2700 prime；默认演示机械臂与演示障碍物不再加载。
- 左侧场景树可切换当前机器人。右侧六个滑块直接控制所选机器人，各机器人保留自己的关节角；「恢复初始位姿」仅重置所选机器人。
- FANUC M-710iC/70 使用 FANUC 官方 ROS 描述中的详细 DAE 外观网格，经材质分组转换为 STL 后显示；关节偏移和轴向来自同一官方 URDF。CAD 目录根部的 `base.stl`、`j1.stl` 等是简化碰撞网格，不用于外观显示。
- KUKA KR 210 R2700 prime 的真实 CAD 尚未取得。机器人库明确标记“CAD 待获取”，点击会提示来源；程序不再显示手工拼出的示意机械臂。精确型号 CAD 可从 [myKUKA 产品页](https://my.kuka.com/s/product/kr-210-r2700-prime-incl-kr-c4-eu-ral-7016/01tc100000GONiHAAX?language=en_US) 获取，下载可能需要登录。
- `.robot` 文件含长度头与 zlib 压缩的专有二进制数据。程序校验文件完整性，但不把其中的几何直接当作 STEP/STL 导入。
- 中央 OCCT 3D 视图支持等轴测、俯视、适配场景、左键旋转、中键平移和滚轮缩放。

可用 `RoboSim.exe --robot Fanuc` 启动并预加载 FANUC；`--joints 0,30,-45,0,0,0` 可指定初始角度。KUKA 当前因缺少可用的精确型号几何而不能加入场景。FANUC 网格的来源和许可证见 `data/cad/FANUC-M-710iC-70/SOURCE.md`。

## 踩坑记录（渲染层两个重要约定）

1. **OCCT 对象必须直接构造进 `opencascade::handle<T>`**。`V3d_Viewer`、`AIS_Shape` 等
   都是引用计数对象；用裸指针 `auto p = new T(...)` 保存会让计数停在 0，
   下一次临时 `handle` 析构时把对象 delete，出现随机崩溃/内存清零。
   正确写法：`opencascade::handle<AIS_Shape> ais = new AIS_Shape(shape);`。
2. **OCCT 7.8 的 `ZFitAll` 只调整深度范围，不再移动相机**。适配视图请用
   `View->FitAll()`（或 `FitAll()` + `ZFitAll()` 两者连用），否则场景停留在默认
   500 单位视距下变成几个像素。

## 备注

- OCCT 7.8.1 从源码构建（`deps\occt-src\OCCT-7_8_1`），许可证：LGPL-2.1（带 OCCT 例外条款）。
- 之前试过的 `Occt.NET`（C++/CLI 包装）与 NuGet `OCCT.WIN64`（仅建模模块、无 TKOpenGl）方案已弃用。
- 构建脚本与原生源码请保持 **纯 ASCII 编码**（Windows PowerShell 5.1 会按 GBK 读取无 BOM 的 UTF-8 文件）。
