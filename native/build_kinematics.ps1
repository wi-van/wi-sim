param(
  [ValidateSet('Debug', 'Release')][string]$Configuration = 'Release',
  [switch]$Clean
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$out = Join-Path $root 'native\out'

if ($Clean) {
  foreach ($name in @('RobotKinematics.dll', 'RobotKinematics.lib', 'RobotKinematics.exp', 'RobotKinematics.pdb', 'RobotKinematics.ilk', 'robot_kinematics.obj', 'robot_kinematics.pdb', 'robot_kinematics.rsp')) {
    $artifact = Join-Path $out $name
    if (Test-Path -LiteralPath $artifact) { Remove-Item -LiteralPath $artifact -Force }
  }
  exit 0
}

$vcvars = 'D:\VisualStudio\VC\Auxiliary\Build\vcvars64.bat'
if (-not (Test-Path -LiteralPath $vcvars)) { throw 'vcvars64.bat not found' }
$envDump = cmd /c "call `"$vcvars`" >nul 2>&1 && set"
foreach ($line in $envDump) {
  if ($line -match '^([^=]+)=(.*)$') {
    Set-Item -Path "env:$($Matches[1])" -Value $Matches[2] -ErrorAction SilentlyContinue
  }
}

$sdkInc = Join-Path $root 'deps\winsdk\c\Include\10.0.29648.0'
$sdkLib = Join-Path $root 'deps\winsdk-x64\c'
$eigen = Join-Path $root 'deps\eigen'
$env:INCLUDE = "$sdkInc\um;$sdkInc\shared;$sdkInc\ucrt;$eigen;$env:INCLUDE"
$env:LIB = "$sdkLib\um\x64;$sdkLib\ucrt\x64;$env:LIB"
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
$source = Join-Path $root 'native\RobotKinematics\robot_kinematics.cpp'
$object = Join-Path $out 'robot_kinematics.obj'
$rsp = Join-Path $out 'robot_kinematics.rsp'
$stageId = [guid]::NewGuid().ToString('N')
$stageBase = Join-Path $out "RobotKinematics.$stageId"
Set-Content -LiteralPath $rsp -Value @(
  '/nologo', '/DLL',
  "/OUT:$stageBase.dll",
  "/IMPLIB:$stageBase.lib",
  'kernel32.lib', $object
) -Encoding Ascii
if ($Configuration -eq 'Debug') {
  Add-Content -LiteralPath $rsp -Value @('/DEBUG', "/PDB:$stageBase.pdb", "/ILK:$stageBase.ilk") -Encoding Ascii
}

[string[]]$optimization = if ($Configuration -eq 'Debug') { @('/Od', '/Zi', "/Fd$out\robot_kinematics.pdb") } else { @('/O2') }
$cl = (Get-Command cl.exe).Source
& $cl /nologo /c @optimization /EHsc /MT /std:c++17 /utf-8 /DROBOT_KINEMATICS_EXPORTS $source /Fo$object
if ($LASTEXITCODE -ne 0) { throw 'compile failed' }
cmd /c "link @`"$rsp`"" 2>&1 | Select-Object -Last 6
if ($LASTEXITCODE -ne 0) { throw 'link failed' }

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
Publish-Artifact "$stageBase.dll" "$out\RobotKinematics.dll"
Publish-Artifact "$stageBase.lib" "$out\RobotKinematics.lib"
Publish-Artifact "$stageBase.exp" "$out\RobotKinematics.exp"
Publish-Artifact "$stageBase.pdb" "$out\RobotKinematics.pdb"
Publish-Artifact "$stageBase.ilk" "$out\RobotKinematics.ilk"
Write-Host '[ok] RobotKinematics.dll'
} finally {
  $buildLock.Dispose()
}
