Import("env")

from pathlib import Path

deps = Path(env.subst("$PROJECT_DIR")) / ".pio" / "telemetry-deps"
usb = deps / "tinyusb" / "src"
ros = deps / "microros" / "src"
if env.subst("$PIOENV") == "rover":
    ros = deps / "actuator-microros" / "src"
    if not (ros / "ugv_interfaces/msg/actuator_command.h").is_file():
        raise RuntimeError("Run bash scripts/build_actuator_interfaces.sh from the repository root.")
archive = ros / "cortex-m7" / "fpv5-sp-d16-hardfp" / "libmicroros.a"
if not archive.is_file() or not usb.is_dir():
    raise RuntimeError("Run python fetch_dependencies.py from ugv_firmware first.")
env.Append(CPPPATH=[str(ros), str(usb), env.subst("$PROJECT_INCLUDE_DIR")])
env.Append(LIBPATH=[str(archive.parent)], LIBS=["microros"])
env.BuildSources(env.subst("$BUILD_DIR/TinyUSB"), str(usb), src_filter=[
    "+<tusb.c>", "+<common/tusb_fifo.c>", "+<device/usbd.c>",
    "+<device/usbd_control.c>", "+<class/cdc/cdc_device.c>",
    "+<portable/synopsys/dwc2/dcd_dwc2.c>", "+<portable/synopsys/dwc2/dwc2_common.c>",
])
