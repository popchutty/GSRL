# Repository Guidelines

## Project Structure & Module Organization

This repository builds `GMStdRobotLib`, STM32F4 firmware using FreeRTOS, C11, and C++17.

- `Task/inc/` and `Task/src/`: application tasks and board communication examples.
- `GSRL/Algorithm/`, `GSRL/Device/`, and `GSRL/Driver/`: reusable algorithms, devices, and drivers, organized into `inc/` and `src/`.
- `GSRL/Middleware/`: transport, micro-ROS, and LuDLC integration. Shared headers, documentation, and templates live in `GSRL/Include/`, `GSRL/Documentation/`, and `GSRL/Template/`.
- `CubeMX_BSP/`: generated board support, HAL/CMSIS, USB, and RTOS integration. `GSRL/Dependence/` holds third-party libraries.
- `tests/`: host tests and hardware/ROS/RTOS doubles. `docs/` holds development plans; `build/` contains ignored build artifacts.

## Build, Test, and Development Commands

Run commands from this repository root. Install CMake 3.22+, Ninja, and GNU Arm Embedded tools; host tests require Python and native GCC/G++.

```sh
git submodule update --init --recursive
cmake --preset Debug
cmake --build --preset Debug
python tests/microros/run_tests.py
```

These initialize dependencies, configure firmware, build it, and run the micro-ROS, LuDLC, CAN, and USB CDC host suites.

`Debug` enables micro-ROS: generate compatible headers and `libmicroros.a` with `scripts/build_microros.ps1`, or provide them through `MICROROS_INCLUDE_DIR` and `MICROROS_LIBRARY`. Use `Release` for optimized firmware. Two-board CAN tests are configured with `GSRL_CAN_TEST_ROLE=TX` or `RX` and `GSRL_ENABLE_MICROROS=OFF`.

For hardware execution, verify the probe, target, and ELF path in `flash.cfg`, then run `openocd -f flash.cfg`.

## Coding Style & Naming Conventions

Follow `.clang-format`: four spaces, no tabs, Linux braces, preserved include order, and no column limit. Run `clang-format -i <file>` on changed sources; `.clang-tidy` defines static-analysis settings.

Use existing prefixes: `tsk_*`, `drv_*`, `dvc_*`, and `mid_*`. Preserve CubeMX user-code blocks and avoid unrelated vendor edits.

## Testing Guidelines

Host tests use C/C++ assertions and treat compiler warnings as errors. Add `test_<behavior>.cpp` or `.c` in the relevant `tests/` directory and register it in the runner. No coverage threshold is configured.

Add regression cases for behavior changes. Report firmware builds separately from physical CAN, USB, motor, and timing validation.

## Commit & Pull Request Guidelines

History uses descriptive Chinese and English subjects without mandatory Conventional Commit prefixes. Keep commits focused on one component or behavior.

PRs should describe the problem, changes, related issues, and validation commands/results. Include board/probe details and observations for hardware changes. Exclude generated binaries and unrelated formatting.
