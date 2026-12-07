<#
  setup_windows.ps1 - one-shot Windows setup for twin (grblHAL simulator + MuJoCo v14 machine)

  Run from PowerShell:
    powershell -ExecutionPolicy Bypass -File twin\windows\setup_windows.ps1

  Default folder layout (siblings of the CNC_WORKFLOW repo):
    <parent>\CNC_WORKFLOW\           this repo
    <parent>\CNC DESIGN\             CNC-DESIGN repo (v14 machine)
    <parent>\grblhal-sim\            grblHAL simulator source (cloned here)
    <parent>\tools\w64devkit\        MinGW-w64 GCC (portable, github.com/skeeto/w64devkit)

  Steps (each is skipped when already done):
    1. Python packages: mujoco numpy scipy pillow imageio imageio-ffmpeg glfw cmake (pip --user)
    2. Clone grblHAL/Simulator at the tested commit c788429 (core 20250518)
    3. Apply twin/patches/grblhal_sim_measure.patch and grblhal_sim_windows_stdin.patch (LF-normalised)
    4. Build grblHAL_sim.exe with w64devkit GCC (twin\windows\build_grblhal_sim.bat)
    5. Export v14 meshes with FreeCAD and build the MJCF (CNC DESIGN scripts)
    6. Print resolved paths (twin\twin_paths.py)
  Downloads: grblHAL source from GitHub, pip packages from PyPI. w64devkit must be extracted
  beforehand (see README_windows.md) - this script does not download executables.
  Keep this file ASCII (Windows PowerShell 5.1 reads non-BOM files as ANSI).
#>
param(
  [string]$Python = "C:\Python312\python.exe",
  [string]$FreeCADCmd = "C:\Program Files\FreeCAD 1.1\bin\freecadcmd.exe"
)
$ErrorActionPreference = "Stop"
$Twin   = Split-Path -Parent $PSScriptRoot
$Repo   = Split-Path -Parent $Twin
$Parent = Split-Path -Parent $Repo
$Sim    = Join-Path $Parent "grblhal-sim"
$W64    = Join-Path $Parent "tools\w64devkit"
$Design = if ($env:CNC_DESIGN_ROOT) { $env:CNC_DESIGN_ROOT } else { Join-Path $Parent "CNC DESIGN" }

function Step($m) { Write-Host "==> $m" -ForegroundColor Cyan }

Step "1/6 Python packages"
& $Python -m pip install --user --quiet mujoco numpy scipy pillow imageio imageio-ffmpeg glfw cmake

Step "2/6 grblHAL simulator source"
if (-not (Test-Path (Join-Path $Sim ".git"))) {
  git clone --recursive https://github.com/grblHAL/Simulator.git $Sim
  git -C $Sim checkout -q c788429
  git -C $Sim submodule update --init --recursive
}

Step "3/6 patches"
foreach ($p in "grblhal_sim_measure.patch", "grblhal_sim_windows_stdin.patch") {
  $src = Join-Path $Twin "patches\$p"
  $lf  = Join-Path $env:TEMP "lf_$p"
  [IO.File]::WriteAllText($lf, ([IO.File]::ReadAllText($src) -replace "`r`n", "`n"))
  # git writes to stderr when a check fails; run it through cmd so PowerShell 5.1 does not turn that into an error
  cmd /c "git -C `"$Sim`" apply --check `"$lf`" 2>nul"
  if ($LASTEXITCODE -eq 0) { git -C $Sim apply $lf; "  applied $p" }
  else {
    cmd /c "git -C `"$Sim`" apply --reverse --check `"$lf`" 2>nul"
    if ($LASTEXITCODE -eq 0) { "  already applied $p" } else { throw "patch $p does not apply" }
  }
}

Step "4/6 build grblHAL_sim.exe"
if (-not (Test-Path (Join-Path $W64 "bin\gcc.exe"))) { throw "w64devkit not found at $W64 (see twin\windows\README_windows.md)" }
cmd /c "`"$PSScriptRoot\build_grblhal_sim.bat`" `"$Sim`" `"$W64`""
if ($LASTEXITCODE -ne 0) { throw "build failed" }

Step "5/6 v14 meshes + MJCF"
$meshes = Join-Path $Design "output\v14\mujoco\meshes"
if (-not (Test-Path $meshes) -or -not (Get-ChildItem $meshes -Filter *.stl -ErrorAction SilentlyContinue)) {
  $env:CNC_ROOT = $Design
  Push-Location $Design
  & $FreeCADCmd "freecad/v14/26_export_mujoco_v14.py" | Out-Null
  # the export also rewrites two tracked files with a platform-dependent triangle count only
  cmd /c "git checkout -- output/v14/mujoco/manifest.json output/v14/logs/v14_mujoco_export.txt 2>nul"
  & $Python "sandbox/build_mjcf.py"
  Pop-Location
}
# CAD edges for the viewers' outline mode (E key); view_common also regenerates them when missing or older than the FCStd
if (-not (Test-Path (Join-Path $Twin "out\edges\v14_edges.npz"))) {
  $env:PYTHONIOENCODING = "utf-8"
  & $FreeCADCmd (Join-Path $Twin "fc_edges.py") | Out-Null
}

Step "6/6 check"
& $Python (Join-Path $Twin "twin_paths.py")
& $Python -c "import mujoco,sys; m=mujoco.MjModel.from_xml_path(r'$Design\output\v14\mujoco\cnc_v14.xml'); print('MuJoCo v14 model OK: bodies', m.nbody, 'meshes', m.nmesh)"
