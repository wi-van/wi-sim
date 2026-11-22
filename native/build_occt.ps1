# Full OCCT build from V7_8_1 sources (17 modules, Windows x64, no freetype/media).
# Output: deps\occt\{inc,lib,bin}
# Usage: powershell -NoProfile -ExecutionPolicy Bypass -File E:\wi-sim\native\build_occt.ps1
$ErrorActionPreference = 'Stop'
$root   = 'E:\wi-sim'
$src    = "$root\deps\occt-src\OCCT-7_8_1\src"
$outInc = "$root\deps\occt\inc"
$outLib = "$root\deps\occt\lib"
$outBin = "$root\deps\occt\bin"
$sdkInc = "$root\deps\winsdk\c\Include\10.0.29648.0"
$sdkLib = "$root\deps\winsdk-x64\c"
$objRoot = "$root\native\obj-occt"

$vcvars = 'D:\VisualStudio\VC\Auxiliary\Build\vcvars64.bat'
if (-not (Test-Path $vcvars)) { throw "vcvars64.bat not found" }

# ---- 1. import vcvars64 environment into this session ----
Write-Host "[env] importing vcvars64"
$envDump = cmd /c "call `"$vcvars`" >nul 2>&1 && set"
foreach ($line in $envDump) {
  if ($line -match '^([^=]+)=(.*)$') {
    Set-Item -Path "env:$($Matches[1])" -Value $Matches[2] -ErrorAction SilentlyContinue
  }
}
$env:INCLUDE = "$sdkInc\um;$sdkInc\shared;$sdkInc\ucrt;$env:INCLUDE"
$env:LIB    = "$sdkLib\um\x64;$sdkLib\ucrt\x64;$env:LIB"
$cl = (Get-Command cl.exe).Source
Write-Host "[env] cl = $cl"

# ---- 2. flatten headers into single include dir ----
if (-not (Test-Path "$outInc\Standard_Transient.hxx")) {
  Write-Host "[inc] copying headers"
  New-Item -ItemType Directory -Force -Path $outInc | Out-Null
  Get-ChildItem -LiteralPath $src -Recurse | Where-Object { $_.Extension -in '.hxx', '.lxx', '.h', '.gxx', '.pxx', '.hpp' } | ForEach-Object {
    Copy-Item -LiteralPath $_.FullName -Destination $outInc -Force
  }
  Write-Host "[inc] headers copied"
}

# ---- 3. modules in dependency order ----
$modules = @(
  @{ N='TKernel' },
  @{ N='TKMath' },
  @{ N='TKG2d' },
  @{ N='TKG3d' },
  @{ N='TKGeomBase' },
  @{ N='TKBRep' },
  @{ N='TKGeomAlgo' },
  @{ N='TKTopAlgo' },
  @{ N='TKShHealing' },
  @{ N='TKPrim' },
  @{ N='TKBO' },
  @{ N='TKBool' },
  @{ N='TKXSBase' },
  @{ N='TKMesh' },
  @{ N='TKHLR' },
  @{ N='TKService' },
  @{ N='TKV3d' },
  @{ N='TKOpenGl' }
)

$skipPackages = @('Xw','Cocoa','Wasm','Media','Font')
$skipFiles = @('StdPrs_BRepFont.cxx','StdPrs_BRepTextBuilder.cxx',
               'OpenGl_Font.cxx','OpenGl_Text.cxx','OpenGl_TextBuilder.cxx',
               'Graphic3d_MediaTexture.cxx','Graphic3d_MediaTextureSet.cxx',
               'AIS_MediaPlayer.cxx')
$stubFont = "$root\native\RoboSimNative\Font_FTFontStub.cxx"
$stubText = "$root\native\RoboSimNative\OpenGl_TextStub.cxx"
$stubStdPrs = "$root\native\RoboSimNative\StdPrs_FontStub.cxx"
$stubMediaTimer = "$root\native\RoboSimNative\Media_TimerStub.cxx"

$cxxFlags = "/nologo /c /O2 /EHsc /MT /std:c++17 /utf-8 /D_CRT_SECURE_NO_WARNINGS /I`"$outInc`""

function Compile-Batch([object[]]$jobs, [string]$module) {
  $running = @()
  foreach ($j in $jobs) {
    while (@($running).Count -ge 8) {
      $done = @($running | Where-Object { $_.HasExited })
      if ($done.Count -eq 0) { Start-Sleep -Milliseconds 200; continue }
      $running = @($running | Where-Object { $_.Id -notin $done.Id })
    }
    $p = Start-Process -FilePath $cl -ArgumentList $j.Args -WorkingDirectory $j.WorkDir `
         -RedirectStandardError $j.Log -NoNewWindow -PassThru
    $running += $p
  }
  foreach ($p in $running) { $p.WaitForExit() }
  # validate: every unit must produce its expected number of .obj files
  $failed = @()
  foreach ($j in $jobs) {
    $got = @(Get-ChildItem -LiteralPath $j.WorkDir -Filter *.obj).Count
    if ($got -lt $j.Expected) { $failed += $j.Tag }
  }
  if ($failed.Count -gt 0) {
    foreach ($t in ($failed | Select-Object -Unique)) {
      Write-Host "--- compile failed: $t"
      Get-Content "$objRoot\$module\$t\compile.log" -Tail 15 -ErrorAction SilentlyContinue
    }
    throw "module $module compile failed"
  }
}

New-Item -ItemType Directory -Force -Path $outLib, $outBin | Out-Null

foreach ($m in $modules) {
  $name = $m.N
  if (Test-Path "$outBin\$name.dll") { Write-Host "[$name] already built, skip"; continue }
  Remove-Item "$objRoot\$name" -Recurse -Force -ErrorAction SilentlyContinue
  Write-Host "[$name] collecting sources"
  $pkgs = Get-Content -LiteralPath "$src\$name\PACKAGES" | ForEach-Object { $_.Trim() } |
          Where-Object { $_ -and ($skipPackages -notcontains $_) }
  $unitJobs = @()
  foreach ($pkg in $pkgs) {
    $pkgDir = "$src\$pkg"
    if (-not (Test-Path $pkgDir)) { continue }
    $files = Get-ChildItem -LiteralPath $pkgDir | Where-Object { $_.Extension -in '.cxx', '.c', '.cpp' -and ($skipFiles -notcontains $_.Name) }
    if ($files.Count -eq 0) { continue }
    $workDir = "$objRoot\$name\$pkg"
    New-Item -ItemType Directory -Force -Path $workDir | Out-Null
    $args = $cxxFlags + " /Fo$workDir\"
    foreach ($f in $files) {
      $args += " `"$($f.FullName)`""
    }
    $unitJobs += @{ Args=$args; WorkDir=$workDir; Log="$workDir\compile.log"; Tag=$pkg; Expected=$files.Count }
  }
  $stubDir = "$objRoot\$name\stubs"
  New-Item -ItemType Directory -Force -Path $stubDir | Out-Null
  if ($name -eq 'TKService') {
    $unitJobs += @{ Args="$cxxFlags `"$stubFont`" /Fo`"$stubDir\Font_FTFontStub.obj`""; WorkDir=$stubDir; Log="$stubDir\compile.log"; Tag='stubs'; Expected=1 }
  }
  if ($name -eq 'TKV3d') {
    $unitJobs += @{ Args="$cxxFlags `"$stubStdPrs`" `"$stubMediaTimer`" /Fo$stubDir\"; WorkDir=$stubDir; Log="$stubDir\compile.log"; Tag='stubs'; Expected=2 }
  }
  if ($name -eq 'TKOpenGl') {
    $unitJobs += @{ Args="$cxxFlags `"$stubText`" /Fo`"$stubDir\OpenGl_TextStub.obj`""; WorkDir=$stubDir; Log="$stubDir\compile.log"; Tag='stubs'; Expected=1 }
  }

  Write-Host "[$name] compiling $($unitJobs.Count) units"
  Compile-Batch $unitJobs $name

  Write-Host "[$name] linking"
  $objs = Get-ChildItem -LiteralPath "$objRoot\$name" -Recurse -Filter *.obj | ForEach-Object { $_.FullName }
  $depLibs = Get-ChildItem -LiteralPath $outLib -Filter *.lib | Where-Object { $_.BaseName -ne $name } | ForEach-Object { $_.FullName }
  $rsp = "$objRoot\$name\link.rsp"
  $lines = @('/nologo', '/DLL', "/OUT:$outBin\$name.dll", "/IMPLIB:$outLib\$name.lib", "/LIBPATH:$outLib")
  $lines += 'kernel32.lib', 'user32.lib', 'gdi32.lib', 'winspool.lib', 'comdlg32.lib',
            'advapi32.lib', 'shell32.lib', 'ole32.lib', 'oleaut32.lib', 'uuid.lib',
            'odbc32.lib', 'odbccp32.lib'
  $lines += $depLibs
  if ($name -eq 'TKOpenGl') { $lines += 'opengl32.lib' }
  $lines += $objs
  Set-Content -LiteralPath $rsp -Value $lines -Encoding Ascii
  $res = cmd /c "link @`"$rsp`"" 2>&1
  if ($LASTEXITCODE -ne 0) {
    Write-Host ($res | Select-Object -Last 20)
    throw "link $name failed"
  }
  Write-Host "[$name] OK"
}

Write-Host "[done] all modules built"
Get-ChildItem -LiteralPath $outBin -Filter *.dll | Select-Object Name, @{n='MB';e={[math]::Round($_.Length/1MB,2)}} | Format-Table -AutoSize
