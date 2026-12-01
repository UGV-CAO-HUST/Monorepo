#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
ros_setup=${UGV_ROS_SETUP:-/opt/ros/jazzy/setup.bash}
if [[ ! -r "$ros_setup" ]]; then
    echo "ROS setup not found: $ros_setup" >&2
    echo "Install ROS 2 Jazzy first, or set UGV_ROS_SETUP to its setup.bash." >&2
    exit 1
fi

# Install the desktop build/runtime dependencies, including generators needed by
# ugv_interfaces. Set UGV_SKIP_APT=1 only when managing dependencies elsewhere.
if [[ ${UGV_SKIP_APT:-0} != 1 ]]; then
    if ! command -v apt-get >/dev/null; then
        echo "apt-get is required for dependency installation; set UGV_SKIP_APT=1 to skip." >&2
        exit 1
    fi
    sudo apt-get update
    sudo apt-get install -y \
        python3-venv python3-colcon-common-extensions python3-scipy \
        ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
        ros-jazzy-std-msgs ros-jazzy-sensor-msgs
fi

source "$ros_setup"
if [[ ! -x "$root/.venv/bin/python" ]]; then
    /usr/bin/python3 -m venv --system-site-packages "$root/.venv"
fi
source "$root/.venv/bin/activate"
python -m pip install 'PySide6>=6.5,<7' 'pyqtgraph>=0.13,<0.15' 'matplotlib>=3.6,<4'
cd "$root/ugv_ros2_ws"
python -m colcon build --packages-up-to ugv_ground_station
data=${XDG_DATA_HOME:-$HOME/.local/share}
settings=${XDG_CONFIG_HOME:-$HOME/.config}/ugv-ground-station
mkdir -p "$settings" "$data/applications" "$data/icons/hicolor/scalable/apps"
if [[ ! -e "$settings/environment" ]]; then
    printf '%s\n' '# Bash environment for the desktop launcher' 'export ROS_DOMAIN_ID=0' > "$settings/environment"
fi
chmod +x "$root/launch_ground_station.sh"
install -m 644 "$root/packaging/ugv-ground-station.svg" "$data/icons/hicolor/scalable/apps/"
python - "$root/launch_ground_station.sh" "$data/applications/ugv-ground-station.desktop" <<'PY'
from pathlib import Path
import sys
# Escape the Exec field's quoted argument followed by desktop string escaping.
path = "".join("\\" + c if c in '\\"$`' else c for c in sys.argv[1])
path = path.replace("\\", "\\\\").replace("%", "%%")
Path(sys.argv[2]).write_text(f"""[Desktop Entry]
Type=Application
Name=UGV Ground Station
Exec="{path}"
Icon=ugv-ground-station
Terminal=false
Categories=Science;Engineering;
""")
PY
desktop=$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")
if [[ "$desktop" != "$HOME" ]]; then
    mkdir -p "$desktop"
    install -m 755 "$data/applications/ugv-ground-station.desktop" "$desktop/"
    if command -v gio >/dev/null; then
        gio set "$desktop/ugv-ground-station.desktop" metadata::trusted true 2>/dev/null || true
    fi
fi
