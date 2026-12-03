"""Linux smoke test for an installed desktop entry. Run in a sourced Jazzy shell."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def main(entry):
    with tempfile.TemporaryDirectory() as temp:
        config = Path(temp) / "environment"
        pidfile = Path(temp) / "launcher.pid"
        node = f"desktop_test_{os.getpid()}"
        config.write_text(f'echo $$ > "{pidfile}"\nset -- --ros-args -r __node:={node}\n')
        env = dict(os.environ, ROS_DOMAIN_ID="43", UGV_STATION_CONFIG=str(config),
                   QT_QPA_PLATFORM="offscreen", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
        env.pop("ROS_STATIC_PEERS", None)
        subprocess.run(["gio", "launch", entry], env=env, check=True)
        try:
            for _ in range(15):
                names = subprocess.check_output(["ros2", "node", "list", "--no-daemon"],
                                                env=env, text=True, timeout=10)
                if "/" + node in names.splitlines():
                    print("Desktop entry started the ground station ROS node")
                    return
                time.sleep(.25)
            raise RuntimeError("Ground station node did not appear")
        finally:
            if pidfile.exists():
                launcher = int(pidfile.read_text())
                children = Path(f"/proc/{launcher}/task/{launcher}/children")
                if children.exists():
                    for child in children.read_text().split():
                        os.kill(int(child), signal.SIGTERM)


if __name__ == "__main__":
    main(sys.argv[1])
