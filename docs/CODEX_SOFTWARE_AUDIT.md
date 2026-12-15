# Flight controller software audit (2026-12-08)

## Verified fixes

1. `FLIGHT/inc/cPID.h` declared `vResetAllPID()` and `vSet_PID_Param()`, while `FLIGHT/src/cPID.c` defines `ResetAllPID()` and `Set_PID_Param()`. `User/wSystem.c` calls `Set_PID_Param()`, so ARMCC compiled that call without a prototype. The declarations now match the definitions and caller. The related compiler warning disappeared.
2. The 1 Hz task called `vReset_SPL06()` on the software I2C bus while the 200 Hz task reads MPU6050 and SPL06 on the same bus. Both routines bit-bang shared GPIO without a bus lock. The periodic reset now runs inside the 200 Hz task at the same nominal 1 Hz cadence, and only if SPL06 initialized. Boot calibration still calls it before the scheduler starts.
3. In the MTF-02P task, an invalid sample set `have_sensor_time = 0` but the end of the branch immediately set it back to 1. That could integrate position over an invalid gap on recovery. Timestamp state is now updated only after a valid sample; invalid and stale data reset it.

## Verified build

The complete Keil Rebuild generated `Project/Objects/Temple.hex` with zero errors. Before this audit the build had 11 warnings, including the implicit `Set_PID_Param()` declaration; after the changes it has 10 warnings. See `Project/audit_build.log` for the final program size and warnings. The existing Micolink host test passed before this audit; no protocol parser changes were made here.

## Findings requiring a separate decision or hardware evidence

- `FLIGHT/src/cPower_control.c` sets `RC_INTEGRATION_BENCH` to 1. `vMotor_Power()` therefore sends zero to all four PWM outputs and returns. This is a deliberate bench configuration in the current code; it was left enabled. The firmware cannot drive motors while this flag is 1.
- `User/wSystem.c` checks radio loss once per second through `RC_Cnt`. There may be up to roughly one second between the last valid packet and a lock. Reducing the timeout changes flight behavior and should be based on a bench test of the radio link and intended failsafe response.
- `User/wSystem.c` samples battery voltage, but the active task does not compare it against a low-voltage threshold. The battery cell count, divider calibration and safe threshold need confirmation before adding a cut-off or landing policy.
- `FreeRTOSConfig.h` disables stack overflow and allocation-failure hooks. Task stack margins have not been measured on hardware. These hooks should be enabled only with appropriate handlers and a measured memory budget.
- MTF-02P physical UART connection, optical-flow axis direction, and status field meanings still need bench confirmation before XY position control can be trusted.
