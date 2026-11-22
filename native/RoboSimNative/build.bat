@echo off
rem 编译 RoboSimNative.dll（原生 OCCT 渲染模块）。
rem 前提：VS 已安装 C++ 工具集 + Windows 11 SDK；OCCT.WIN64 NuGet 已解包到 deps\occtwin64。
setlocal
call "D:\VisualStudio\VC\Auxiliary\Build\vcvars64.bat" >nul 2>&1
if errorlevel 1 (
  echo [FAIL] 找不到 vcvars64.bat —— 请先安装 VS C++ 工具集:
  echo   "C:\Program Files (x86)\Microsoft Visual Studio\Installer\setup.exe" modify --installPath "D:\VisualStudio" --add Microsoft.VisualStudio.Component.VC.Tools.x86.x64 --add Microsoft.VisualStudio.Component.Windows11SDK.26100 --quiet --norestart
  exit /b 1
)

set OCCT=E:\wi-sim\deps\occtwin64\build
set OUT=E:\wi-sim\native\out
if not exist "%OUT%" mkdir "%OUT%"

cl /nologo /O2 /EHsc /MD /std:c++17 /DROBO_SIM_NATIVE_EXPORTS ^
   /I"%OCCT%\include" ^
   robo_sim.cpp /LD /Fe:"%OUT%\RoboSimNative.dll" ^
   /link /LIBPATH:"%OCCT%\lib" ^
   TKernel.lib TKMath.lib TKG2d.lib TKG3d.lib TKGeomBase.lib TKBRep.lib ^
   TKTopAlgo.lib TKPrim.lib TKBO.lib TKBool.lib TKShHealing.lib ^
   TKService.lib TKV3d.lib TKOpenGl.lib TKXSBase.lib ^
   opengl32.lib
if errorlevel 1 (
  echo [FAIL] 编译失败
  exit /b 1
)
echo [OK] %OUT%\RoboSimNative.dll
endlocal
