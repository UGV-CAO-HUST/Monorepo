"""Portable bootstrap (Windows .exe, Linux AppImage): reads ground_station.ini, then starts the GUI."""
import configparser
import os
import shutil
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
if getattr(sys, "frozen", False):          # PyInstaller build: settings live beside the .exe
    ROOT = Path(sys.executable).resolve().parent
else:                                      # portable runtime layout: <root>/app/run.py
    ROOT = HERE.parent
    sys.path.insert(0, str(HERE))
    repo_pkg = HERE.parents[1] / "ugv_ros2_ws" / "src" / "ugv_ground_station"   # packaging/portable
    if repo_pkg.is_dir():                  # running straight from the repository
        sys.path.insert(0, str(repo_pkg))
        ROOT = HERE


def ini_arguments(path):
    if not path.is_file():
        return []
    config = configparser.ConfigParser()
    config.read(path, encoding="utf-8-sig")
    if not config.has_section("station"):
        return []
    s = config["station"]
    args = []
    for key, flag in (("domain_id", "--domain-id"), ("interface", "--interface"), ("log_dir", "--log-dir"),
                      ("refresh_hz", "--refresh-hz"), ("command_hz", "--command-hz"), ("imu_topic", "--imu-topic"),
                      ("gamepad_throttle", "--gamepad-throttle")):
        value = s.get(key, "").strip()
        if value:
            args += [flag, value]
    for peer in s.get("peers", "").replace(";", ",").split(","):
        if peer.strip():
            args += ["--peer", peer.strip()]
    if not s.getboolean("gamepad", fallback=True):
        args.append("--no-gamepad")
    if s.getboolean("clocks_synchronized", fallback=False):
        args.append("--clocks-synchronized")
    return args


def config_path():
    """Windows: beside the .exe. AppImage (read-only): beside the .AppImage file if a
    ground_station.ini is there, otherwise ~/.config/ugv-ground-station/ (seeded on first run)."""
    appimage = os.environ.get("APPIMAGE")
    if not appimage:
        return ROOT / "ground_station.ini"
    beside = Path(appimage).resolve().parent / "ground_station.ini"
    if beside.is_file():
        return beside
    base = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    user = base / "ugv-ground-station" / "ground_station.ini"
    if not user.is_file():
        try:
            user.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(HERE / "ground_station.ini", user)
        except OSError:
            return HERE / "ground_station.ini"
    return user


if __name__ == "__main__":
    from ugv_ground_station.standalone import main
    main(ini_arguments(config_path()) + sys.argv[1:])
