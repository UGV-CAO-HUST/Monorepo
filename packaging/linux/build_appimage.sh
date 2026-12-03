#!/usr/bin/env bash
# Build UGV_Ground_Station-x86_64.AppImage: a single file that runs on Linux x86_64
# (glibc >= 2.34: Ubuntu 22.04+, Debian 12+, Fedora 35+) without ROS 2 or Python installed.
#
# Build host: Ubuntu/Debian x86_64 with curl, apt-get (for `apt-get download`), dpkg-deb, file.
#   bash packaging/linux/build_appimage.sh            -> dist/UGV_Ground_Station-x86_64.AppImage
# Environment overrides: PBS_TAG, PY_VERSION, WORK (scratch dir), OUT (output dir).
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
work=${WORK:-"$repo/build/appimage"}
out=${OUT:-"$repo/dist"}
PBS_TAG=${PBS_TAG:-20261201}
PY_VERSION=${PY_VERSION:-3.12.16}
appdir="$work/AppDir"
python_url="https://github.com/astral-sh/python-build-standalone/releases/download/$PBS_TAG/cpython-$PY_VERSION+$PBS_TAG-x86_64-unknown-linux-gnu-install_only_stripped.tar.gz"
tool_url="https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-x86_64.AppImage"
runtime_url="https://github.com/AppImage/type2-runtime/releases/download/continuous/runtime-x86_64"

mkdir -p "$work/cache" "$out"
fetch() { [[ -s "$work/cache/$2" ]] || curl -fL --retry 3 -o "$work/cache/$2" "$1"; }
fetch "$python_url" python.tar.gz
fetch "$tool_url" appimagetool
fetch "$runtime_url" runtime-x86_64
chmod +x "$work/cache/appimagetool"

echo "== Python runtime"
rm -rf "$appdir"
mkdir -p "$appdir/usr/lib" "$appdir/usr/app"
tar -xzf "$work/cache/python.tar.gz" -C "$appdir/usr"          # -> usr/python
py="$appdir/usr/python/bin/python3"
"$py" -m pip install --quiet --no-warn-script-location --only-binary=:all: \
    "PySide6-Essentials>=6.5,<7" "pyqtgraph>=0.13,<0.15" "matplotlib>=3.6,<4" numpy cyclonedds

echo "== Trim"
site=$("$py" -c "import sysconfig; print(sysconfig.get_paths()['purelib'])")
qt="$site/PySide6/Qt"
rm -rf "$appdir/usr/python/lib/python3."*/{test,idlelib,tkinter,turtledemo,ensurepip,lib2to3} \
       "$appdir/usr/python/lib/"{tcl*,tk*,itcl*,thread*,libtcl*,libtk*} "$appdir/usr/python/include" \
       "$site"/{pip,pip-*} "$appdir/usr/python/bin/pip"* \
       "$qt"/{qml,translations,metatypes} "$site/PySide6"/{include,typesystems,glue,doc,scripts,*.pyi} \
       "$qt/plugins"/{designer,qmltooling,sqldrivers,qmllint,qmlls,vectorimageformats,virtualkeyboard,wayland-graphics-integration-server} \
       "$qt/plugins/platforminputcontexts/libqtvirtualkeyboardplugin.so" \
       "$qt/plugins/imageformats/libqpdf.so"
rm -f "$qt"/lib/libQt6{Quick,Qml,Designer,Labs,UiTools,Help,Sql,Lottie,VirtualKeyboard,Pdf,WaylandCompositor,WaylandEglCompositor}*.so* \
      "$site/PySide6"/Qt{Quick,Qml,Designer,LabsStyleKit,UiTools,Help,Sql}*.so \
      "$site/PySide6"/libpyside6qml*.so* "$site/PySide6"/{assistant,designer,linguist,lrelease,lupdate,qmlls,qmllint,qmlformat,qmlcachegen,qmltyperegistrar,qmlimportscanner,balsam,balsamui,qsb,svgtoqml,uic,rcc}
find "$appdir" -name __pycache__ -prune -exec rm -rf {} +

echo "== Application"
cp "$here/../portable/run.py" "$here/../portable/ground_station.ini" "$appdir/usr/app/"
cp -r "$repo/ugv_ros2_ws/src/ugv_ground_station/ugv_ground_station" "$appdir/usr/app/"
find "$appdir/usr/app" -name __pycache__ -prune -exec rm -rf {} +

echo "== X11 helper libraries often missing on desktops (Qt xcb plugin)"
debs="$work/debs"
rm -rf "$debs" && mkdir -p "$debs/x"
# Taken from Ubuntu 22.04 so they need no newer glibc than the Qt wheels (2.34).
# Package signatures are verified with the Ubuntu archive keyring.
UBUNTU_MIRROR=${UBUNTU_MIRROR:-http://archive.ubuntu.com/ubuntu}
KEYRING=${KEYRING:-/usr/share/keyrings/ubuntu-archive-keyring.gpg}
mkdir -p "$debs/apt/lists/partial" "$debs/apt/cache/archives/partial"
: > "$debs/apt/status"                       # ignore the build host's installed packages
echo "deb [signed-by=$KEYRING] $UBUNTU_MIRROR jammy main universe" > "$debs/apt/sources.list"
aptopt=(-o Dir::Etc::SourceList="$debs/apt/sources.list" -o Dir::Etc::SourceParts=/dev/null
        -o Dir::State::Lists="$debs/apt/lists" -o Dir::Cache="$debs/apt/cache" -o Dir::State::status="$debs/apt/status"
        -o Dir::Etc::Preferences=/dev/null -o Dir::Etc::PreferencesParts=/dev/null -o APT::Architecture=amd64)
apt-get "${aptopt[@]}" update -qq
(cd "$debs" && apt-get "${aptopt[@]}" download libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 \
    libxcb-render-util0 libxcb-util1 libxkbcommon-x11-0 libxcb-xkb1 libxcb-xinerama0 libxcb-shape0 \
    libxcb-randr0 libxcb-sync1 libxcb-xfixes0)
for d in "$debs"/*.deb; do dpkg-deb -x "$d" "$debs/x"; done
find "$debs/x" -name '*.so.*' -exec cp -P {} "$appdir/usr/lib/" \;

echo "== Desktop integration"
cp "$here/AppRun" "$appdir/AppRun"
chmod +x "$appdir/AppRun"
cp "$here/ugv-ground-station.desktop" "$appdir/"
cp "$here/ugv-ground-station.png" "$appdir/ugv-ground-station.png"
ln -sf ugv-ground-station.png "$appdir/.DirIcon"

echo "== Precompile and self-test"
QT_QPA_PLATFORM=offscreen "$py" -m compileall -q "$appdir/usr/app" "$site" || true
QT_QPA_PLATFORM=offscreen "$appdir/AppRun" --self-test --domain-id 199 --log-dir "$work/selftest-logs"

echo "== Check that every bundled library resolves (system libs from the AppImage exclude list aside)"
missing=$(for f in $(find "$site/PySide6" "$site/shiboken6" "$appdir/usr/lib" -name '*.so*' -type f); do
    LD_LIBRARY_PATH="$appdir/usr/lib:$qt/lib" ldd "$f" 2>/dev/null | grep "not found" | sed "s#^#$(basename "$f"): #" || true; done | sort -u)
if [[ -n "$missing" ]]; then echo "$missing"; echo "WARNING: unresolved libraries above"; fi

newest=$(find "$appdir" -name '*.so*' -type f -exec objdump -T {} + 2>/dev/null | grep -o 'GLIBC_2\.[0-9]*' | sort -t. -k2 -n -u | tail -1)
echo "Newest glibc symbol required: $newest"

echo "== Pack"
target="$out/UGV_Ground_Station-x86_64.AppImage"
ARCH=x86_64 APPIMAGE_EXTRACT_AND_RUN=1 "$work/cache/appimagetool" --no-appstream \
    --runtime-file "$work/cache/runtime-x86_64" "$appdir" "$target"
echo "Done: $target"
