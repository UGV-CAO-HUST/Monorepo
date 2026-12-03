#!/usr/bin/env bash
# Cross-build the portable Windows x64 ground station on Linux (no Windows machine needed).
# Result: dist/UGV_Ground_Station_win64.zip -> unzip anywhere on Windows 10/11 and run
# "UGV Ground Station.exe"; no Python or ROS 2 installation required.
#
# Build host needs: curl, python3 with pip (and optionally pefile), x86_64-w64-mingw32-gcc /
# -windres (Ubuntu: apt install gcc-mingw-w64-x86-64), zip.
#   bash packaging/windows/build_portable.sh
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
work=${WORK:-"$repo/build/windows"}
out=${OUT:-"$repo/dist"}
PBS_TAG=${PBS_TAG:-20261201}
PY_VERSION=${PY_VERSION:-3.12.16}
PY_ABI=${PY_VERSION%.*}
python_url="https://github.com/astral-sh/python-build-standalone/releases/download/$PBS_TAG/cpython-$PY_VERSION+$PBS_TAG-x86_64-pc-windows-msvc-install_only_stripped.tar.gz"
dest="$work/UGV_Ground_Station"
runtime="$dest/runtime"

mkdir -p "$work/cache" "$out"
[[ -s "$work/cache/python-win.tar.gz" ]] || curl -fL --retry 3 -o "$work/cache/python-win.tar.gz" "$python_url"

echo "== Windows CPython $PY_VERSION"
rm -rf "$dest" && mkdir -p "$dest/app"
tar -xzf "$work/cache/python-win.tar.gz" -C "$work"
mv "$work/python" "$runtime"

echo "== Windows wheels"
python3 -m pip install --quiet --target "$runtime/Lib/site-packages" --platform win_amd64 \
    --python-version "$PY_ABI" --implementation cp --only-binary=:all: --upgrade \
    "PySide6-Essentials>=6.5,<7" "pyqtgraph>=0.13,<0.15" "matplotlib>=3.6,<4" numpy cyclonedds

echo "== Trim"
site="$runtime/Lib/site-packages"
p6="$site/PySide6"
rm -rf "$site/bin" "$site/share" "$runtime"/{Scripts,include,libs,tcl} \
       "$runtime/Lib"/{test,idlelib,tkinter,turtledemo,ensurepip,lib2to3} \
       "$runtime/DLLs"/{_tkinter.pyd,tcl*.dll,tk*.dll} \
       "$p6"/{qml,translations,metatypes,typesystems,include,glue,doc,resources,scripts} \
       "$p6/plugins"/{designer,qmltooling,sqldrivers,vectorimageformats} \
       "$p6/plugins/imageformats/qpdf.dll" "$p6/plugins/platforminputcontexts/qtvirtualkeyboardplugin.dll"
rm -f "$p6"/*.exe "$p6"/*.pyi "$p6"/*.lib "$p6"/pyside6qml*.dll \
      "$p6"/Qt6{Quick,Qml,Designer,Labs,UiTools,Help,Sql,Lottie,VirtualKeyboard,Pdf}*.dll \
      "$p6"/Qt{Quick,Qml,Designer,LabsStyleKit,UiTools,Help,Sql}*.pyd
find "$dest" -name __pycache__ -prune -exec rm -rf {} +

echo "== Application"
cp "$here/../portable/run.py" "$dest/app/"
cp -r "$repo/ugv_ros2_ws/src/ugv_ground_station/ugv_ground_station" "$dest/app/"
find "$dest/app" -name __pycache__ -prune -exec rm -rf {} +
cp "$here/../portable/ground_station.ini" "$here/../portable/HUONG_DAN.txt" "$dest/"

echo "== Launchers"
x86_64-w64-mingw32-windres "$here/res.rc" -O coff -o "$work/res.o" --include-dir "$here"
x86_64-w64-mingw32-gcc -O2 -s -municode -mwindows "$here/launcher.c" "$work/res.o" -o "$dest/UGV Ground Station.exe"
x86_64-w64-mingw32-gcc -O2 -s -municode -DCONSOLE "$here/launcher.c" "$work/res.o" -o "$dest/UGV Ground Station (debug console).exe"

echo "== DLL dependency check"
if python3 -c "import pefile" 2>/dev/null; then python3 "$here/check_dlls.py" "$runtime"; else echo "(pefile not installed, skipped)"; fi

echo "== Zip"
rm -f "$out/UGV_Ground_Station_win64.zip"
(cd "$work" && zip -qr -9 "$out/UGV_Ground_Station_win64.zip" UGV_Ground_Station)
echo "Done: $out/UGV_Ground_Station_win64.zip"
