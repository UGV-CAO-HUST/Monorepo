# Alternative Windows-native build with PyInstaller (the main build is build_portable.sh,
# which cross-builds the same portable folder on Linux or WSL).
# Run on a Windows 10/11 x64 PC that has Python 3.12 (only the BUILD machine needs Python;
# the resulting folder runs on PCs without Python or ROS 2).
#
#   powershell -ExecutionPolicy Bypass -File packaging\windows\build_windows.ps1
#
# Output: dist\UGV_Ground_Station\  and  dist\UGV_Ground_Station_win64.zip
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$repo = Resolve-Path (Join-Path $here "..\..")
$pkg  = Join-Path $repo "ugv_ros2_ws\src\ugv_ground_station"
Set-Location $repo

$python = if ($env:PYTHON) { $env:PYTHON } else { "py -3.12" }
if (-not (Test-Path ".venv-win")) { Invoke-Expression "$python -m venv .venv-win" }
$py = Join-Path $repo ".venv-win\Scripts\python.exe"
& $py -m pip install --upgrade pip
& $py -m pip install "PySide6-Essentials>=6.5,<7" "pyqtgraph>=0.13,<0.15" "matplotlib>=3.6,<4" numpy cyclonedds pyinstaller

& $py -m PyInstaller --noconfirm --clean --windowed `
    --name "UGV Ground Station" `
    --icon (Join-Path $here "icon.ico") `
    --paths $pkg `
    --collect-submodules ugv_ground_station `
    --collect-all cyclonedds `
    --exclude-module tkinter --exclude-module PySide6.QtQml --exclude-module PySide6.QtQuick `
    --distpath dist\pyinstaller --workpath build\pyinstaller `
    (Join-Path $here "..\portable\run.py")
if ($LASTEXITCODE) { throw "PyInstaller failed" }

$out = "dist\UGV_Ground_Station"
if (Test-Path $out) { Remove-Item -Recurse -Force $out }
Move-Item "dist\pyinstaller\UGV Ground Station" $out
Copy-Item (Join-Path $here "..\portable\ground_station.ini") $out
Copy-Item (Join-Path $here "..\portable\HUONG_DAN.txt") $out

# Smoke test: open all windows offscreen, run DDS for 3 s.
$env:QT_QPA_PLATFORM = "offscreen"
$p = Start-Process -FilePath "$out\UGV Ground Station.exe" -ArgumentList "--self-test","--log-dir","build\selftest" -Wait -PassThru
Remove-Item Env:QT_QPA_PLATFORM
if ($p.ExitCode -ne 0) { throw "Self-test failed (exit $($p.ExitCode)); see $env:USERPROFILE\ugv_ground_station\error.log" }

Compress-Archive -Path $out -DestinationPath "dist\UGV_Ground_Station_win64.zip" -Force
Write-Host "Done: $out  and dist\UGV_Ground_Station_win64.zip"
