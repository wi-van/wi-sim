# Build RoboSimNative.dll against the locally built OCCT (deps\occt).
# Prereq: run build_occt.ps1 first.
# Usage: powershell -NoProfile -ExecutionPolicy Bypass -File E:\wi-sim\native\build_native.ps1
param(
  [ValidateSet('Debug', 'Release')][string]$Configuration = 'Release',
  [switch]$Clean
)
$ErrorActionPreference = 'Stop'
$root   = Split-Path -Parent $PSScriptRoot
$deps   = "$root\deps"
$occt   = "$deps\occt"
$out    = "$root\native\out"
$sdkInc = "$deps\winsdk\c\Include\10.0.29648.0"
$sdkLib = "$deps\winsdk-x64\c"

if ($Clean) {
  foreach ($name in @('RoboSimNative.dll', 'RoboSimNative.lib', 'RoboSimNative.exp', 'RoboSimNative.pdb', 'RoboSimNative.ilk', 'robo_sim.obj', 'robo_sim.pdb', 'robo_sim.rsp')) {
    $artifact = Join-Path $out $name
    if (Test-Path -LiteralPath $artifact) { Remove-Item -LiteralPath $artifact -Force }
  }
  exit 0
}

$vcvars = 'D:\VisualStudio\VC\Auxiliary\Build\vcvars64.bat'
if (-not (Test-Path $vcvars)) { throw "vcvars64.bat not found" }
if (-not (Test-Path "$occt\lib\TKernel.lib")) { throw "OCCT not built - run build_occt.ps1 first" }

$envDump = cmd /c "call `"$vcvars`" >nul 2>&1 && set"
foreach ($line in $envDump) {
  if ($line -match '^([^=]+)=(.*)$') {
    Set-Item -Path "env:$($Matches[1])" -Value $Matches[2] -ErrorAction SilentlyContinue
  }
}
$env:INCLUDE = "$sdkInc\um;$sdkInc\shared;$sdkInc\ucrt;$env:INCLUDE"
$env:LIB    = "$sdkLib\um\x64;$sdkLib\ucrt\x64;$env:LIB"

New-Item -ItemType Directory -Force -Path $out | Out-Null
$lockPath = Join-Path $out '.native-build.lock'
$buildLock = $null
for ($attempt = 0; $attempt -lt 300 -and $null -eq $buildLock; $attempt++) {
  try {
    $buildLock = [System.IO.File]::Open($lockPath, 'OpenOrCreate', 'ReadWrite', 'None')
  } catch [System.IO.IOException] {
    Start-Sleep -Milliseconds 100
  }
}
if ($null -eq $buildLock) { throw 'Timed out waiting for the native build lock' }

try {
Write-Host "[1/1] compiling RoboSimNative.dll"
$nativeSrc = "$root\native\RoboSimNative"
$libs = 'TKernel.lib TKMath.lib TKG2d.lib TKG3d.lib TKGeomBase.lib TKBRep.lib TKTopAlgo.lib ' +
        'TKPrim.lib TKBO.lib TKBool.lib TKShHealing.lib TKService.lib TKV3d.lib TKOpenGl.lib ' +
        'kernel32.lib user32.lib gdi32.lib advapi32.lib opengl32.lib'
$rsp = "$out\robo_sim.rsp"
$stageId = [guid]::NewGuid().ToString('N')
$stageBase = Join-Path $out "RoboSimNative.$stageId"
Set-Content -LiteralPath $rsp -Value @(
  '/nologo', '/DLL',
  "/OUT:$stageBase.dll",
  "/IMPLIB:$stageBase.lib",
  "/LIBPATH:$occt\lib"
) -Encoding Ascii
Add-Content -LiteralPath $rsp -Value ($libs.Split(' ')) -Encoding Ascii
Add-Content -LiteralPath $rsp -Value "$out\robo_sim.obj" -Encoding Ascii
if ($Configuration -eq 'Debug') {
  Add-Content -LiteralPath $rsp -Value @('/DEBUG', "/PDB:$stageBase.pdb", "/ILK:$stageBase.ilk") -Encoding Ascii
}

$cl = (Get-Command cl.exe).Source
[string[]]$optimization = if ($Configuration -eq 'Debug') { @('/Od', '/Zi', "/Fd$out\robo_sim.pdb") } else { @('/O2') }
& $cl /nologo /c @optimization /EHsc /MT /std:c++17 /utf-8 /DROBO_SIM_NATIVE_EXPORTS /I"$occt\inc" "$nativeSrc\robo_sim.cpp" /Fo"$out\robo_sim.obj"
if ($LASTEXITCODE -ne 0) { throw "compile failed" }

cmd /c "link @`"$rsp`"" 2>&1 | Select-Object -Last 6
if ($LASTEXITCODE -ne 0) { throw "link failed" }

function Publish-Artifact([string]$Source, [string]$Destination) {
  if (-not (Test-Path -LiteralPath $Source)) { return }
  for ($attempt = 0; $attempt -lt 10; $attempt++) {
    try {
      Move-Item -LiteralPath $Source -Destination $Destination -Force
      return
    } catch {
      if ($attempt -eq 9) { throw }
      Start-Sleep -Milliseconds 100
    }
  }
}
Publish-Artifact "$stageBase.dll" "$out\RoboSimNative.dll"
Publish-Artifact "$stageBase.lib" "$out\RoboSimNative.lib"
Publish-Artifact "$stageBase.exp" "$out\RoboSimNative.exp"
Publish-Artifact "$stageBase.pdb" "$out\RoboSimNative.pdb"
Publish-Artifact "$stageBase.ilk" "$out\RoboSimNative.ilk"

Write-Host "[ok] RoboSimNative.dll"
} finally {
  $buildLock.Dispose()
}
