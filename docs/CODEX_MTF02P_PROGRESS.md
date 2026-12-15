# MTF-02P migration progress (2026-12-08)

## Current stage

The decoder is connected to the existing USART3 receive ring and the 50 Hz optical flow task. The task now converts Micolink velocity to m/s and integrates XY position using the sensor timestamp. Hardware wiring, status semantics, and axis orientation still require bench verification.

## Audit and existing data path

- The working tree already contained many uncommitted changes, including `Module/src/wOpticFlow.c`, `User/wSystem.c`, `Middle/BSP/BSP.c`, and estimator code. They were preserved.
- `Middle/BSP/BSP.c` originally called `xLC306_Config_Init()`, which initialized USART3 PB10/PB11 at 19200 baud. Its RX interrupt writes to `OpticalFlow_Ringbuf`.
- `User/main.c` creates `vOF_Task`; `User/wSystem.c` originally called `Optflow_Prase()` and converted legacy pixel displacement to `EstData.Est_Vel[X/Y]` and `EstData.Est_Pos[X/Y]`. That conversion is unsuitable for MTF-02P velocity output.
- `Application/src/wEstimation.c` sets the Z state from SPL06 with `UWB_FLAG` disabled; UWB remains in the source tree, and its USART3 definition conflicts with optical flow if enabled.
- No schematic PDF was found in the workspace. README describes optical flow on USART2, while current active optical flow code uses USART3. Physical wiring is therefore unresolved.

## Changes

- `Module/inc/wMTF02P.h` and `Module/src/wMTF02P.c`: bounded, byte-at-a-time Micolink decoder for message 0x51 with explicit little endian field reads, checksum, length checking, resynchronization, and sequence-gap diagnostics. No packed struct or dynamic memory.
- `Module/src/wOpticFlow.c` and `Module/inc/wOpticFlow.h`: use USART3 at 115200 and decode queued UART bytes as Micolink; expose the latest sample and counters. The old pixel frame parser is removed. The former initializer names remain as compatibility wrappers.
- `User/wSystem.c`: uses validated range and velocity, applies the official height scale, integrates position with sensor time, and clears velocity and sensor availability on invalid or stale data. The existing Y sign is retained pending mounting verification.
- `Middle/BSP/BSP.c`: initializes the receiver through `xMTF02P_UART_Init()`; sensor availability starts false and becomes true only after a valid frame.
- `Project/Temple.uvprojx`: adds the decoder to the Keil build. `.gitignore` now exposes this project file to Git while keeping generated build output ignored.
- `tests/test_mtf02p.c`: host tests for segmented frames, noise, positive and negative velocity, bad checksum and length, unknown ID, sequence gap, zero distance, conversion scaling, invalid status, and recovery.

## Sources

- Official protocol: https://micoair.com/zh/docs/sensors/micolink : 0xEF header, additive 8-bit checksum, 0x51 payload fields, 20-byte payload, mm distance, cm/s@1m optical flow velocity.
- Official product: https://micoair.com/optical_range_sensor_mtf-02p/ : 5 V supply, UART 115200 LVTTL, 50 Hz output, 40 mA typical listed, Micolink support and jumper precedence.

## Verification

- Before changes: Keil Rebuild, 0 errors, 11 warnings; Code=52708, RO=4152, RW=684, ZI=18748.
- Final integrated Keil Rebuild: 0 errors, 11 warnings; Code=52212, RO=4152, RW=684, ZI=18852. HEX generated. Logs: `Project/baseline_mtf02p.log`, `Project/mtf02p_final.log`.
- Host test: `gcc -std=c99 -Wall -Wextra -Werror -IModule/inc Module/src/wMTF02P.c tests/test_mtf02p.c -o tests/test_mtf02p.exe`, then run; passed.

## Next work and risks

1. Confirm which physical UART connector the MTF-02P is wired to, the 5 V source capacity and signal levels, and the sensor mounting orientation. Confirm its actual protocol selection using MicoAssistant; hardware jumper takes precedence.
2. Bench test status fields: the code conservatively treats `tof_status == 0`, `flow_status == 0`, and `flow_quality > 0` as valid, but the official protocol page does not define status bit meanings. If the real module reports different values, verify and adjust the gate before flight.
3. Bench test with propellers removed. Check frame/error counters, distance, velocity axes/signs, `EstData.Est_Vel[X/Y]`, and `EstData.Est_Pos[X/Y]`. Flight behavior is unverified. The XY output currently follows the existing controller axis convention; no yaw/world-frame transform was introduced.

## Hardware information needed

Exact connector/pins carrying MTF-02P TX/RX/GND, its 5 V supply source, and the module's physical forward/X-axis orientation relative to the aircraft.
