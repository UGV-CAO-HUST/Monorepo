Import("env")

from pathlib import Path

framework = Path(env.PioPlatform().get_package_dir("framework-stm32cubeh7"))
freertos = framework / "Middlewares" / "Third_Party" / "FreeRTOS" / "Source"
port = freertos / "portable" / "GCC" / "ARM_CM7" / "r0p1"

env.Append(CPPPATH=[str(freertos / "include"), str(port)])
env.Append(LINKFLAGS=["-mfpu=fpv5-d16", "-mfloat-abi=hard"])
env.BuildSources(
    str(Path(env.subst("$BUILD_DIR")) / "FreeRTOS"),
    str(freertos),
    src_filter=[
        "+<tasks.c>",
        "+<queue.c>",
        "+<list.c>",
        "+<timers.c>",
        "+<event_groups.c>",
        "+<stream_buffer.c>",
        "+<portable/GCC/ARM_CM7/r0p1/port.c>",
        "+<portable/MemMang/heap_4.c>",
    ],
)
