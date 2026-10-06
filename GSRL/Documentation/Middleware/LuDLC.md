# LuDLC over CAN

This project vendors the official LuDLC 0.99.0 core and runs its serial
framing over classic CAN on FreeRTOS. The link provides connection setup,
ordered delivery, ACK/NAK, flow control, retransmission, keepalive, and logical
channels.

## Two-board test

Both boards use CAN1 and must use the same bit rate. Connect the bus as follows:

- Board A CANH to board B CANH.
- Board A CANL to board B CANL.
- Connect the grounds of both boards.
- Put one 120 ohm termination resistor at each physical end of the bus. With
  power removed, the resistance between CANH and CANL should be about 60 ohms.

Build the two firmware images separately:

```powershell
cmake -S . -B build/LudlcTx -G Ninja -DCMAKE_TOOLCHAIN_FILE=CubeMX_BSP/cmake/gcc-arm-none-eabi.cmake -DGSRL_ENABLE_MICROROS=OFF -DGSRL_ENABLE_LUDLC=ON -DGSRL_LUDLC_TEST_ROLE=TX
cmake --build build/LudlcTx
cmake -S . -B build/LudlcRx -G Ninja -DCMAKE_TOOLCHAIN_FILE=CubeMX_BSP/cmake/gcc-arm-none-eabi.cmake -DGSRL_ENABLE_MICROROS=OFF -DGSRL_ENABLE_LUDLC=ON -DGSRL_LUDLC_TEST_ROLE=RX
cmake --build build/LudlcRx
```

Flash `build/LudlcTx/GMStdRobotLib.elf` to the transmitting board and
`build/LudlcRx/GMStdRobotLib.elf` to the receiving board. The A-to-B standard
CAN identifier is `0x620`; acknowledgements and control traffic use `0x621` in
the B-to-A direction. The counter message uses LuDLC channel 1.

The debugger can observe these counters:

- `g_ludlcConnected`: becomes 1 after the handshake.
- `g_ludlcTxOk` and `g_ludlcTxError`: application enqueue results on the TX
  board.
- `g_ludlcRxOk` and `g_ludlcRxRejected`: application message results on the RX
  board.
- `g_ludlcBeeps`: completed 100 ms buzzer pulses.
- `g_ludlcConnects` and `g_ludlcDisconnects`: link connection events.

The transmitter sends one incrementing counter each second. The receiver
beeps once for every new complete counter. Duplicate packets caused by
retransmission do not produce duplicate beeps.

Host tests and firmware builds do not prove the physical CAN wiring,
termination, actual bit rate, transceivers, or buzzer hardware. Validate those
items on both boards.

This mode provides point-to-point STM32 application communication. It does not
form a ROS graph between two micro-ROS clients; standard micro-ROS communication
still requires an Agent.
