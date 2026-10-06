# LuDLC FreeRTOS/CAN Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add an official-protocol-compatible LuDLC link over classic CAN for two STM32F407 FreeRTOS boards, including a transmitter/receiver buzzer demonstration.

**Architecture:** Vendor the official LuDLC core at a fixed commit, supply a FreeRTOS platform port, and carry the official serial framing byte stream in ordered 8-byte CAN frames. A single connection worker owns protocol encode/decode and CAN transmission; the CAN ISR only validates and queues received bytes.

**Tech Stack:** C11, C++17, STM32F4 HAL CAN, FreeRTOS tasks/timers/stream buffers, CMake/Ninja, native GCC/G++ host tests.

**Spec:** `docs/superpowers/specs/2026-09-23-ludlc-freertos-can-design.md`

## Global Constraints

- Preserve all pre-existing workspace changes and avoid formatting vendor or CubeMX trees.
- Use official LuDLC commit `5c8c12f2f5cfdf5160422e896631c7b4f1711f75` under Apache-2.0.
- Use classic CAN standard data frames with A to B ID `0x620` and B to A ID `0x621`.
- Keep LuDLC channel 0 reserved; the board test uses channel 1 and a maximum user payload of 32 bytes.
- Never invoke LuDLC callbacks, blocking CAN sends, PWM operations, or delays from an ISR.
- Build the direct board test with `GSRL_ENABLE_MICROROS=OFF`.
- Report host tests, ARM builds, and physical board validation as separate evidence.

## Review Focus

- A dropped middle CAN frame must invalidate only the current serialized LuDLC packet and permit synchronization at the next SOF; Task 2 tests this recovery.
- An RX stream-buffer overflow must be counted and recovered without partial application delivery; Task 2 tests overflow recovery.
- Timer callbacks racing with connection cleanup must not access a freed connection; Task 1 tests timer stop/delete ordering.
- A full LuDLC transmit window must make `send()` fail cleanly without losing ownership of the caller buffer; Task 3 tests backpressure and confirmation.
- Rebooting either peer must cause disconnect followed by a new three-way handshake and resumed delivery; Task 3 tests reset and reconnect.

---

### Task 1: Vendor LuDLC and add the FreeRTOS platform port

**Files:**
- Create: `GSRL/Dependence/ludlc/` from upstream commit `5c8c12f2f5cfdf5160422e896631c7b4f1711f75`
- Create: `GSRL/Middleware/LuDLC/port/freertos/ludlc_platform.h`
- Create: `GSRL/Middleware/LuDLC/port/freertos/ludlc_platform_args.h`
- Create: `GSRL/Middleware/LuDLC/port/freertos/ludlc_logger.h`
- Create: `GSRL/Middleware/LuDLC/port/freertos/ludlc_freertos_platform.c`
- Create: `tests/ludlc/fakes/FreeRTOS.h`
- Create: `tests/ludlc/fakes/semphr.h`
- Create: `tests/ludlc/fakes/timers.h`
- Create: `tests/ludlc/fakes/task.h`
- Create: `tests/ludlc/test_freertos_port.c`
- Modify: `GSRL/CMakeLists.txt`

**Interfaces:**
- Consumes: official `ludlc_platform_api.h` platform hooks.
- Produces: `ludlc` CMake target and implementations of `ludlc_platform_init_timer`, `ludlc_platform_start_timer`, `ludlc_platform_stop_timer`, `ludlc_platform_destroy_timer`, `ludlc_platform_request_tx`, `ludlc_platform_conn_timeout`, `ludlc_platform_conn_init`, and `ludlc_platform_conn_destroy`.

- [ ] **Step 1: Copy the fixed upstream source and record provenance**

Copy the checked-out files while excluding `.git`, then add `GSRL/Dependence/ludlc/UPSTREAM.md`:

```markdown
# Upstream provenance

- Repository: https://github.com/avolkov-1221/ludlc
- Commit: 5c8c12f2f5cfdf5160422e896631c7b4f1711f75
- Version: 0.99.0
- License selected by GSRL: Apache-2.0
```

- [ ] **Step 2: Write the failing FreeRTOS port lifecycle test**

Create a host fake that records mutex/timer creation, start, stop, deletion, and task notifications. The test must assert:

```c
assert(ludlc_platform_conn_init(&connection) == 0);
assert(ludlc_platform_init_timer(&connection, &timer, timer_callback) == 0);
assert(ludlc_platform_start_timer(&timer, 1000000U, 0U) == 0);
ludlc_platform_request_tx(&connection);
assert(fake_task_notification_count == 1U);
ludlc_platform_destroy_timer(&timer);
assert(fake_timer_stop_count == 1U);
assert(fake_timer_delete_count == 1U);
```

- [ ] **Step 3: Run the port test and verify RED**

Run:

```powershell
gcc -std=c11 -Wall -Wextra -Werror -Itests/ludlc/fakes -IGSRL/Dependence/ludlc/src/include -IGSRL/Dependence/ludlc/src/lib/include -IGSRL/Middleware/LuDLC/port/freertos tests/ludlc/test_freertos_port.c GSRL/Middleware/LuDLC/port/freertos/ludlc_freertos_platform.c -o build/ludlc-port-test.exe
```

Expected: compilation fails because the FreeRTOS platform files do not exist yet.

- [ ] **Step 4: Implement the minimal FreeRTOS platform**

Define the connection and timer storage as static FreeRTOS objects:

```c
struct ludlc_platform_connection {
    TaskHandle_t worker;
};

typedef struct {
    StaticTimer_t storage;
    TimerHandle_t handle;
    struct ludlc_connection *connection;
    ludlc_timer_cb_t callback;
} ludlc_platform_timer_t;
```

Use a static mutex for `LUDLC_DECLARE_LOCK`, task notifications for TX wakeups, `pvPortMalloc`/`vPortFree` only during connection construction/destruction, and 64-bit microsecond conversions before narrowing to FreeRTOS ticks.

- [ ] **Step 5: Add the LuDLC target and run GREEN**

Compile upstream `src/lib/ludlc.c` with the public, private, and FreeRTOS port include directories. Define `CONFIG_LUDLC_MAX_PAYLOAD_SIZE=32`, `CONFIG_LUDLC_WINDOW=4`, `CONFIG_LUDLC_CSUM_BITS=16`, and `CONFIG_LUDLC_CONN_CSUM_CONFIG=1` on the target. Re-run the command from Step 3.

Expected: `test_freertos_port` exits 0 with no warnings.

- [ ] **Step 6: Commit the dependency and platform port**

```bash
git add GSRL/Dependence/ludlc GSRL/Middleware/LuDLC/port tests/ludlc GSRL/CMakeLists.txt
git commit -m "add LuDLC FreeRTOS platform port"
```

### Task 2: Add official serial framing over classic CAN

**Files:**
- Create: `GSRL/Middleware/LuDLC/inc/mid_ludlc_can_transport.hpp`
- Create: `GSRL/Middleware/LuDLC/src/mid_ludlc_can_transport.cpp`
- Create: `tests/ludlc/test_can_transport.cpp`
- Create: `tests/ludlc/fakes/can.h`
- Modify: `tests/microros/run_tests.py`
- Modify: `GSRL/CMakeLists.txt`

**Interfaces:**
- Consumes: official `ludlc_serial_encode`, `ludlc_serial_decode`, `ludlc_get_packet_to_send`, `ludlc_receive`, `CAN_Parse_Standard_Data_Frame`, and an injected frame writer.
- Produces: `LuDLCCANTransport::receiveFrameFromISR`, `processReceivedBytes`, and `transmitPendingPackets`.

- [ ] **Step 1: Write failing CRC and escaping tests**

The test uses bytes containing both reserved values and asserts the exact official stream behavior:

```cpp
const uint8_t payload[] = {0x10, 0x55, 0xaa, 0x20};
const auto encoded = encodeForTest(payload, sizeof(payload));
assert(encoded.front() == 0x55);
assert(contains(encoded, {0xaa, 0x75}));
assert(contains(encoded, {0xaa, 0x8a}));
assert(decodeForTest(encoded) == bytes(payload));
```

Add a CRC-16/KERMIT vector for ASCII `123456789`, expecting `0x2189`.

- [ ] **Step 2: Run the transport test and verify RED**

Run the new `test_ludlc_can_transport` build through `python tests/microros/run_tests.py`.

Expected: build fails because `mid_ludlc_can_transport.hpp` is missing.

- [ ] **Step 3: Implement CRC, encoder/decoder ownership, and CAN slicing**

`transmitPendingPackets()` repeatedly calls the official packet getter, serializes one complete packet including EOF, and calls the injected writer with chunks of 1 to 8 bytes. `receiveFrameFromISR()` accepts only the configured standard data-frame ID and copies bytes into its static RX buffer.

- [ ] **Step 4: Add failing recovery and validation tests**

Cover all of these cases individually:

```cpp
assert(!transport.receiveFrameFromISR(extendedFrame));
assert(!transport.receiveFrameFromISR(remoteFrame));
assert(!transport.receiveFrameFromISR(wrongIdFrame));
assert(!transport.receiveFrameFromISR(dlcNineFrame));
assert(transport.receiveFrameFromISR(validEightByteFrame));
assert(transport.stats().rxOverflow == 0U);
```

Feed an encoded packet with one middle CAN frame removed, then a valid packet. Assert the damaged packet is never delivered and the following packet is delivered once. Fill the RX buffer, assert `rxOverflow` increments, then feed SOF plus a valid packet and assert recovery.

- [ ] **Step 5: Run RED, implement validation/recovery, then run GREEN**

Run `python tests/microros/run_tests.py` before and after implementation.

Expected RED: at least the missing-frame and overflow assertions fail.

Expected GREEN: all LuDLC transport and pre-existing host tests pass without warnings.

- [ ] **Step 6: Commit the CAN transport**

```bash
git add GSRL/Middleware/LuDLC tests/ludlc tests/microros/run_tests.py GSRL/CMakeLists.txt
git commit -m "add LuDLC serial framing over CAN"
```

### Task 3: Add the public connection wrapper and protocol loopback tests

**Files:**
- Create: `GSRL/Middleware/LuDLC/inc/mid_ludlc_can.hpp`
- Create: `GSRL/Middleware/LuDLC/src/mid_ludlc_can.cpp`
- Create: `tests/ludlc/test_connection.cpp`
- Modify: `tests/microros/run_tests.py`

**Interfaces:**
- Consumes: `LuDLCCANTransport`, the FreeRTOS port, and the official LuDLC connection API.
- Produces: the `LuDLCCAN` API specified in `docs/superpowers/specs/2026-09-23-ludlc-freertos-can-design.md`.

- [ ] **Step 1: Write a failing two-peer handshake and delivery test**

Create two in-memory CAN endpoints with IDs reversed, start both connections, pump their workers, and assert:

```cpp
assert(peerA.connect());
assert(peerB.connect());
pumpUntil([&] { return peerA.isConnected() && peerB.isConnected(); });
const uint32_t counter = 42U;
assert(peerA.send(1U, &counter, sizeof(counter)));
pumpUntil([&] { return received.size() == 1U; });
assert(received[0].channel == 1U);
assert(loadU32(received[0].data) == 42U);
```

- [ ] **Step 2: Run the connection test and verify RED**

Run `python tests/microros/run_tests.py`.

Expected: compilation fails because `mid_ludlc_can.hpp` is missing.

- [ ] **Step 3: Implement `LuDLCCAN` minimally**

Use a private implementation allocated once from the FreeRTOS heap. Forward upstream callbacks to the configured C++ callback. `send()` rejects channel 0, null payloads with nonzero size, sizes above 32, disconnected state, and a full transmit window. `run()` owns all receive decode and transmit work.

- [ ] **Step 4: Add failing reliability tests**

Add separate tests that drop one frame, corrupt one encoded byte, fill the four-packet window, and reset one peer. Assertions must show exactly-once in-order delivery, a clean `send()` failure under backpressure, confirm callbacks releasing the window, disconnect notification, and successful reconnection before the next payload is delivered.

- [ ] **Step 5: Run RED, implement recovery, then run GREEN**

Run the full host suite before and after implementation.

Expected RED: reliability assertions fail against the minimal wrapper.

Expected GREEN: all host tests pass with `-Wall -Wextra -Werror`.

- [ ] **Step 6: Commit the wrapper and integration tests**

```bash
git add GSRL/Middleware/LuDLC tests/ludlc tests/microros/run_tests.py
git commit -m "add LuDLC CAN connection wrapper"
```

### Task 4: Add the two-board counter and buzzer demonstration

**Files:**
- Create: `Task/inc/tsk_ludlc_can_test.hpp`
- Create: `Task/src/tsk_ludlc_can_test.cpp`
- Create: `tests/ludlc/test_board_app.cpp`
- Create: `GSRL/Documentation/Middleware/LuDLC.md`
- Modify: `CMakeLists.txt`
- Modify: `CMakePresets.json`
- Modify: `tests/microros/run_tests.py`

**Interfaces:**
- Consumes: `LuDLCCAN`, CAN1, TIM4 channel 3, and the existing driver callback boundary.
- Produces: `LudlcTx` and `LudlcRx` configure/build presets and debugger-visible connection, TX, RX, rejection, and beep counters.

- [ ] **Step 1: Write the failing board-message test**

Define the application payload as a little-endian `uint32_t`. Assert channel 1 and length 4 are required, repeated application sequence values are rejected, and every newly accepted value increments one pending beep event.

- [ ] **Step 2: Run the board test and verify RED**

Run `python tests/microros/run_tests.py`.

Expected: compilation fails because `tsk_ludlc_can_test.hpp` is missing.

- [ ] **Step 3: Implement the TX/RX task and presets**

Add `GSRL_LUDLC_TEST_ROLE=OFF|TX|RX`. `TX` maps IDs `0x620/0x621`, sends a counter every second, and records accepted/error counts. `RX` reverses IDs, records valid messages in the LuDLC task callback, and performs the existing TIM4 channel 3 2 kHz, 50% duty-cycle, 100 ms beep in task context.

Add presets:

```json
"LudlcTx": {
  "inherits": "Debug",
  "cacheVariables": {
    "GSRL_ENABLE_MICROROS": "OFF",
    "GSRL_ENABLE_LUDLC": "ON",
    "GSRL_LUDLC_TEST_ROLE": "TX"
  }
}
```

Create the matching RX preset with role `RX`.

- [ ] **Step 4: Run GREEN host tests**

Run:

```powershell
python tests/microros/run_tests.py
```

Expected: every existing and new host test prints PASS and exits 0.

- [ ] **Step 5: Build all affected firmware configurations**

Run:

```powershell
cmake --preset Debug --fresh
cmake --build --preset Debug
cmake --preset LudlcTx --fresh
cmake --build --preset LudlcTx
cmake --preset LudlcRx --fresh
cmake --build --preset LudlcRx
```

Expected: all three configurations link `GMStdRobotLib.elf` successfully.

- [ ] **Step 6: Document wiring and physical acceptance**

Document CANH-to-CANH, CANL-to-CANL, shared ground, one 120 ohm terminator at each physical end, matching CAN bitrate, the two flash commands, expected debugger counters, and one beep for each newly delivered counter. State that the build does not prove hardware behavior.

- [ ] **Step 7: Check scope and commit**

Run:

```powershell
git diff --check
git status --short
```

Inspect the complete diff and ensure no pre-existing vendor/CubeMX changes were incorporated into this feature.

```bash
git add CMakeLists.txt CMakePresets.json Task/inc/tsk_ludlc_can_test.hpp Task/src/tsk_ludlc_can_test.cpp tests/ludlc/test_board_app.cpp tests/microros/run_tests.py GSRL/Documentation/Middleware/LuDLC.md docs/superpowers
git commit -m "add LuDLC two-board CAN demo"
```
