"""Fetch release sources into the ignored PlatformIO cache. Requires Git."""
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parent / ".pio" / "telemetry-deps"
root.mkdir(parents=True, exist_ok=True)
for name, repo, tag in (
    ("microros", "micro-ROS/micro_ros_arduino", "v2.0.8-jazzy"),
    ("tinyusb", "hathach/tinyusb", "0.18.0"),
):
    dest = root / name
    if not dest.exists():
        subprocess.run(["git", "clone", "--depth", "1", "--branch", tag,
                        "https://github.com/" + repo + ".git", str(dest)], check=True)
    subprocess.run(["git", "-C", str(dest), "describe", "--exact-match",
                    "--tags", "--match", tag, "HEAD"], check=True)
