# Whole project source audit (2026-12-09)

## Scope and baseline

- Inspected the Keil source list in `Project/Temple.uvprojx`, current startup and task creation, compiled warnings, and repository-wide call sites for memory allocation, printing, Flash access, interrupt handlers, radio loss, sensor validity, and path planning.
- The working tree already contained extensive user changes. None were discarded or reset.
- Baseline before this pass: Keil full Rebuild, 0 errors, 10 warnings; Code=52236, RO=4152, RW=684, ZI=18852.

## Confirmed defects fixed in this pass

1. `Algrithm/src/cMatrix.c`: allocation failure cleanup passed FreeRTOS `pvPortMalloc()` blocks to C `free()`. It now uses `vPortFree()` and clears the pointer. `MatDet()` now also uses the FreeRTOS allocator consistently for its temporary list.
2. `Middle/cInterface/cInterface.c`: `PRINT_INFO()` formatted unbounded text with `vsprintf()` into a 128-byte stack buffer. It now uses bounded `vsnprintf()` and transmits no more than the bytes that fit. ARMCC5 compiled this call successfully.
3. `Algrithm/src/cPath_planning.c`: `0 < i < 3` is always true in C, so all four Y path points were assigned the same offset. It now tests `i > 0 && i < 3`. This path loader is not called by the current task list, but its behavior was unambiguously wrong.

## Additional active-path fixes (2026-12-09)

- Commented UWB initialization in `User/wSystem.c`, disabled its estimator branch explicitly in `Application/src/wEstimation.c`, and commented its mode-selection condition in `Application/src/cRemote.c`. UWB source files remain preserved and compiled as legacy modules, but no UWB runtime task is created.
- `Application/src/cSensor.c` now counts only successful MPU6050 accelerometer and gyro reads during startup calibration. A failed I2C read no longer contributes stale samples to the calibration mean.
- `Application/src/cNrf_mode.c` publishes all remote channels and the receive counter in one short critical section. `User/wSystem.c` reads and resets that counter atomically in the 1 Hz loss check.
- `User/wSystem.c` now publishes MTF-02P XY velocity, position and availability together in short critical sections, preventing the 200 Hz control task from reading a half-updated sample.
- `HARDWARE/src/cFlash.c` no longer erases a main Flash page and tries to program it with the option-byte API in `xFlashWriteByte()`. It returns `FLASH_ERROR` without touching Flash. STM32F1 main Flash is halfword-programmed; see the official [RM0008 reference manual](https://www.st.com/resource/en/reference_manual/rm0008-.pdf).
- `Application/inc/cFlash_Cal.h` byte-size macros now use their matching PID and sensor element counts. These macros currently have no runtime call sites.
- Main Flash halfword/word/float writers now stop if page erase fails, instead of continuing to program an unerased page.
- `HARDWARE/src/wQmc5883l.c` calibration readback now iterates over nine entries, matching both nine-element arrays; the old ten-iteration loop read past their ends. The QMC initialization path is currently disabled.
- `HARDWARE/src/cSPL06.c` now compares the actual oversampling field when setting pressure and temperature shift bits. SPL06 ID, calibration and pressure/temperature reads report I2C failures; callers skip failed samples and do not reset the altitude baseline from them. Initialization also checks its configuration writes.
- `Bus/src/wI2C.c` now returns failure for write NACKs and sends STOP on early read NACKs. This makes SPL06 configuration failure detectable and releases the software I2C bus after rejected reads.
- `HARDWARE/src/wMPU6050.c` now rejects a failed WHO_AM_I read during initialization instead of comparing an uninitialized ID byte. `Application/src/cSensor.c` skips attitude and acceleration updates when either runtime IMU read fails, avoiding a mixed fresh/stale six-axis sample.
- MPU6050 initialization now checks its reset and configuration writes. Its sample-rate setter propagates a failed sample-rate register write rather than reporting only the later filter write result.
- `Algrithm/src/cMatrix.c` now checks temporary allocations in matrix adjugate and inverse operations, avoids allocating the adjugate for a singular input, and clears a deleted matrix handle. This closes the singular-matrix leak and prevents dereferencing failed allocations in these operations.
- Path planning is deferred per user request. Its `vOF_Track()` call and `TRACKING` controller branch are commented out; the 200 Hz XY PID call now applies only to `HEIGHT`. The path planner source, header, enum and Keil project entry remain available for later integration. The 50 Hz task containing the commented entry was already not created by the active startup path.
- Takeoff PID review: `Algrithm/src/wCommonAlg.c` now clamps the stored integral state as well as the integral output and rejects a nonpositive PID sample interval. `User/wSystem.c` resets PID runtime state once on transition from flight to ground. `Application/src/cRemote.c` requires SPL06 initialization before arming because the current takeoff loop always invokes altitude control.
- `Algrithm/src/wEuler.c` now runs Mahony error integration when any attitude-error axis is nonzero. The prior three-axis AND skipped integral correction for single-axis error. Existing gains remain unchanged.
- Startup now returns an error when BSP initialization fails instead of retrying all hardware forever. IMU offset calibration aborts after five seconds of consecutive I2C read failures instead of hanging startup indefinitely. `Algrithm/src/wCommonAlg.c` now uses a signed FIFO balance counter, avoiding unsigned underflow in its near-zero check.
- Critical RC interface mismatch fixed: the active MAVLink receiver had published sticks as 0–4095 and buttons as 0/1, while `cRemote.c` expects 1000–2000. Active MAVLink stick/button fields now use the expected range; otherwise button edges could never trigger and throttle/pitch were misinterpreted.

## Build verification

- Final Keil full Rebuild: see `Project/full_audit_build.log`; 0 errors, 10 warnings, HEX generated; Code=52440, RO=4148, RW=684, ZI=18852. PID/FIFO host regression and MTF-02P parser host regression passed.
- No new compiler warnings after these changes. Micolink host test was rerun with GCC (`-Wall -Wextra -Werror`) and passed.
- `git diff --check` still reports whitespace in pre-existing, unrelated user edits. No bulk formatting was performed.

## Findings left for separate validation

- `FLIGHT/src/cPower_control.c` intentionally defines `RC_INTEGRATION_BENCH=1`, so motor PWM is forced to zero. Do not treat this binary as flight-ready.
- The 8520 brushed motors use AO4466 low-side MOSFETs per the project background. The timer configuration gives about 18 kHz duty-cycle PWM, not an ESC pulse protocol. Motor numbering, physical direction, sensor axis signs, and feedback direction still require propellers-off bench measurements before changing the bench gate.
- The Flash writer and its test call are inactive in startup. Flash addresses and actual device capacity must be confirmed before changing persistence layout.
- `HARDWARE/src/cFlash.c` byte writes are now explicitly unsupported until a safe halfword-preserving design is implemented and tested. No call site was found.
- The radio failsafe checks `RC_Cnt` once per second; flight behavior under packet loss has not been bench-tested.
- UWB is not used. Its runtime entry points are commented or disabled, while its source remains for reference. A duplicate `UWB_EKF.B` allocation and incomplete allocation-failure propagation remain in the preserved module; they are outside the active path.
- Battery voltage is measured but the active task does not enforce a verified low-voltage policy.
- Runtime IMU reads now reject failed samples. The control loop retains the last valid state after a failed read; a flight-tested timeout and disarm policy is still needed for sustained IMU failure.
- MTF-02P UART wiring, 5 V supply margin, status values, and axis orientation remain unverified on hardware.
