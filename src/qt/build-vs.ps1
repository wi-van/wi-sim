param(
    [Parameter(Mandatory)][ValidateSet('Debug','Release')][string]$Configuration,
    [string]$QtRoot = $env:QtRoot,
    [string]$VsRoot = $env:VSINSTALLDIR,
    [ValidateSet('Build','Rebuild','Clean')][string]$Action = 'Build'
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot\..\..").Path
if (!$QtRoot) { $QtRoot = Join-Path $root 'deps\qt\6.8.3\msvc2022_64' }
if (!$VsRoot) {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    $VsRoot = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 Microsoft.VisualStudio.Component.VC.CMake.Project -property installationPath
    if (!$VsRoot) { throw 'Install the Visual Studio C++ desktop tools with CMake support.' }
}
$build = Join-Path $root "out\qt-vs\$Configuration"
if ($Action -eq 'Clean' -and !(Test-Path "$build\build.ninja")) { exit 0 }

$vcvars = Join-Path $VsRoot 'VC\Auxiliary\Build\vcvars64.bat'
if (!(Test-Path $vcvars)) { throw "Missing x64 MSVC environment: $vcvars" }
$settings = cmd.exe /d /c "call `"$vcvars`" >nul && set"
if ($LASTEXITCODE -ne 0) { throw "vcvars64 failed ($LASTEXITCODE)" }
foreach ($line in $settings) {
    if ($line -match '^([^=]+)=(.*)$') {
        [Environment]::SetEnvironmentVariable($Matches[1], $Matches[2], 'Process')
    }
}

# Some installations use the project's unpacked Microsoft Windows SDK.
if (!(Test-Path "$env:WindowsSdkDir\Include\$env:WindowsSDKVersion\um\Windows.h")) {
    $kit = Join-Path $root 'deps\winsdk\c'
    $libs = Join-Path $root 'deps\winsdk-x64\c'
    $version = Get-ChildItem "$kit\Include" -Directory | Sort-Object Name -Descending | Select-Object -First 1
    $inc = $version.FullName
    $env:INCLUDE = "$inc\um;$inc\shared;$inc\ucrt;$inc\winrt;$env:INCLUDE"
    $env:LIB = "$libs\um\x64;$libs\ucrt\x64;$env:LIB"
    $env:Path = "$kit\bin\$($version.Name)\x64;$env:Path"
}
$tools = Join-Path $VsRoot 'Common7\IDE\CommonExtensions\Microsoft\CMake'
$env:Path = "$tools\CMake\bin;$tools\Ninja;$env:Path"
function Run([string]$program, [string[]]$arguments) {
    & $program @arguments
    if ($LASTEXITCODE -ne 0) { throw "$program failed ($LASTEXITCODE)" }
}
if ($Action -eq 'Clean') {
    Run cmake @('--build',$build,'--target','clean')
    exit 0
}
if (!(Test-Path "$QtRoot\lib\cmake\Qt6\Qt6Config.cmake")) {
    throw "Missing Qt MSVC x64 SDK at $QtRoot. Set the MSBuild QtRoot property to your Qt MSVC kit."
}
$QtRoot = (Resolve-Path $QtRoot).Path
Run cmake @('-S',$root,'-B',$build,'-G','Ninja','-DCMAKE_CXX_COMPILER=cl',
    "-DCMAKE_PREFIX_PATH=$QtRoot","-DCMAKE_BUILD_TYPE=$Configuration",'-DBUILD_TESTING=OFF')
$buildArgs = @('--build',$build,'--target','WiSim')
if ($Action -eq 'Rebuild') { $buildArgs += '--clean-first' }
Run cmake $buildArgs
$mode = '--' + $Configuration.ToLowerInvariant()
Run "$QtRoot\bin\windeployqt.exe" @($mode,'--no-translations',"$build\WiSim.exe")
