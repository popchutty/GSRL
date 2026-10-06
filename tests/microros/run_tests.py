"""Run host tests. ROS/RTOS boundaries are doubles; this is not hardware validation."""
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[2]
out = root / "build" / "microros-host-tests"
out.mkdir(parents=True, exist_ok=True)
compiler = sys.argv[1] if len(sys.argv) > 1 else "g++"
for name in ("callback_stream", "buffered_stream", "framed_stream", "worker", "lifecycle", "can_board"):
    binary = out / (f"test_{name}.exe" if sys.platform == "win32" else f"test_{name}")
    command = [compiler, "-std=c++17", "-pthread", "-Wall", "-Wextra", "-Werror",
               "-Itests/microros/fakes", "-IGSRL/Driver/inc", "-ITask/inc",
               "-IGSRL/Middleware/MicroROS/inc", "-IGSRL/Middleware/Transport/inc",
               f"tests/microros/test_{name}.cpp"]
    if name == "lifecycle":
        command.append("GSRL/Middleware/MicroROS/src/mid_microros.cpp")
    subprocess.run(command + ["-o", str(binary)], cwd=root, check=True)
    subprocess.run([str(binary)], cwd=root, check=True, timeout=15)
    print(f"PASS {name}", flush=True)

gimbal_binary = out / ("test_gimbal_command.exe" if sys.platform == "win32" else "test_gimbal_command")
subprocess.run([
    compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
    "-Itests/microros/fakes", "-IChariot/inc",
    "tests/microros/test_gimbal_command.cpp", "Chariot/src/gimbal_command.cpp",
    "-o", str(gimbal_binary),
], cwd=root, check=True)
subprocess.run([str(gimbal_binary)], cwd=root, check=True, timeout=15)
print("PASS gimbal_command", flush=True)

adapter_binary = out / ("test_gimbal_ros_adapter.exe" if sys.platform == "win32" else "test_gimbal_ros_adapter")
subprocess.run([
    compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
    "-Itests/microros/fakes", "-IChariot/inc",
    "tests/microros/test_gimbal_ros_adapter.cpp",
    "-o", str(adapter_binary),
], cwd=root, check=True)
subprocess.run([str(adapter_binary)], cwd=root, check=True, timeout=15)
print("PASS gimbal_ros_adapter", flush=True)

ludlc_transport_binary = out / (
    "test_ludlc_can_transport.exe" if sys.platform == "win32"
    else "test_ludlc_can_transport")
subprocess.run([
    compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
    "-IGSRL/Middleware/LuDLC/inc",
    "tests/ludlc/test_can_transport.cpp",
    "GSRL/Middleware/LuDLC/src/mid_ludlc_can_transport.cpp",
    "-o", str(ludlc_transport_binary),
], cwd=root, check=True)
subprocess.run([str(ludlc_transport_binary)], cwd=root, check=True, timeout=15)
print("PASS ludlc_can_transport", flush=True)

c_compiler = sys.argv[2] if len(sys.argv) > 2 else "gcc"
ludlc_port_binary = out / (
    "test_ludlc_freertos_port.exe" if sys.platform == "win32"
    else "test_ludlc_freertos_port")
subprocess.run([
    c_compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
    "-Wno-sign-compare", "-Wno-unused-parameter",
    "-DCONFIG_LUDLC_MAX_PAYLOAD_SIZE=32", "-DCONFIG_LUDLC_WINDOW=4",
    "-DCONFIG_LUDLC_CSUM_BITS=16", "-DCONFIG_LUDLC_CONN_CSUM_CONFIG=1",
    "-DCONFIG_LUDLC_MT=1", "-Itests/ludlc/fakes",
    "-IGSRL/Dependence/ludlc/src/include",
    "-IGSRL/Dependence/ludlc/src/lib/include",
    "-IGSRL/Middleware/LuDLC/port/freertos",
    "tests/ludlc/test_freertos_port.c",
    "GSRL/Dependence/ludlc/src/lib/ludlc.c",
    "GSRL/Middleware/LuDLC/port/freertos/ludlc_freertos_platform.c",
    "-o", str(ludlc_port_binary),
], cwd=root, check=True)
subprocess.run([str(ludlc_port_binary)], cwd=root, check=True, timeout=15)
print("PASS ludlc_freertos_port", flush=True)

ludlc_defines = [
    "-DCONFIG_LUDLC_MAX_PAYLOAD_SIZE=32", "-DCONFIG_LUDLC_WINDOW=4",
    "-DCONFIG_LUDLC_CSUM_BITS=16", "-DCONFIG_LUDLC_CONN_CSUM_CONFIG=1",
    "-DCONFIG_LUDLC_MT=1",
]
ludlc_includes = [
    "-Itests/ludlc/fakes", "-IGSRL/Dependence/ludlc/src/include",
    "-IGSRL/Dependence/ludlc/src/lib/include",
    "-IGSRL/Middleware/LuDLC/port/freertos",
    "-IGSRL/Middleware/LuDLC/inc",
]
ludlc_core_object = out / "ludlc_core.o"
ludlc_port_object = out / "ludlc_port.o"
subprocess.run([
    c_compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
    "-Wno-sign-compare", "-Wno-unused-parameter", *ludlc_defines,
    *ludlc_includes, "-c", "GSRL/Dependence/ludlc/src/lib/ludlc.c",
    "-o", str(ludlc_core_object),
], cwd=root, check=True)
subprocess.run([
    c_compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
    *ludlc_defines, *ludlc_includes, "-c",
    "GSRL/Middleware/LuDLC/port/freertos/ludlc_freertos_platform.c",
    "-o", str(ludlc_port_object),
], cwd=root, check=True)
ludlc_connection_binary = out / (
    "test_ludlc_connection.exe" if sys.platform == "win32"
    else "test_ludlc_connection")
subprocess.run([
    compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
    *ludlc_defines, *ludlc_includes,
    "tests/ludlc/test_connection.cpp",
    "GSRL/Middleware/LuDLC/src/mid_ludlc_can.cpp",
    "GSRL/Middleware/LuDLC/src/mid_ludlc_can_transport.cpp",
    str(ludlc_core_object), str(ludlc_port_object),
    "-o", str(ludlc_connection_binary),
], cwd=root, check=True)
subprocess.run([str(ludlc_connection_binary)], cwd=root, check=True, timeout=15)
print("PASS ludlc_connection", flush=True)

ludlc_board_binary = out / (
    "test_ludlc_board_app.exe" if sys.platform == "win32"
    else "test_ludlc_board_app")
subprocess.run([
    compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
    "-ITask/inc", "tests/ludlc/test_board_app.cpp",
    "-o", str(ludlc_board_binary),
], cwd=root, check=True)
subprocess.run([str(ludlc_board_binary)], cwd=root, check=True, timeout=15)
print("PASS ludlc_board_app", flush=True)

driver_binary = out / ("test_can_driver.exe" if sys.platform == "win32" else "test_can_driver")
subprocess.run([c_compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-Itests/can_driver/fakes", "-IGSRL/Driver/inc",
                "tests/can_driver/test_driver.c", "GSRL/Driver/src/drv_can.c",
                "-o", str(driver_binary)], cwd=root, check=True)
subprocess.run([str(driver_binary)], cwd=root, check=True, timeout=15)
print("PASS can_driver", flush=True)

usb_binary = out / ("test_usb_cdc.exe" if sys.platform == "win32" else "test_usb_cdc")
subprocess.run([c_compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-Wno-unused-parameter", "-DGSRL_ENABLE_MICROROS=1",
                "-Itests/usb_cdc/fakes", "-ICubeMX_BSP/Inc", "-ITask/inc",
                "tests/usb_cdc/test_cdc_if.c", "CubeMX_BSP/Src/usbd_cdc_if.c",
                "-o", str(usb_binary)], cwd=root, check=True)
subprocess.run([str(usb_binary)], cwd=root, check=True, timeout=15)
print("PASS usb_cdc", flush=True)
