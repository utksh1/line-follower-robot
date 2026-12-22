# IMU Normal / Smooth Mode Switching Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Use filtered MPU6050 yaw rate (`Gz`) to switch between a fast, calm Normal straight-line profile and a lowered-speed Smooth curve-carving profile with signed gyro curve hold.

**Architecture:** Add an EMA-filtered `Gz` hysteresis classifier (`curve_mode_update`) and dual Normal/Smooth parameter profiles with signed `gyro_bias` to pure-C11 `Core/Inc/curve_control.h` / `Core/Src/curve_control.c`, keeping zero HAL dependencies so all logic is host-tested in `Tests/test_curve_control.c`. Wire `curve_mode_update` on the `10 ms` tick, mode-gated encoder trim, and `N`/`M` mode telemetry into `Core/Src/main.c`.

**Tech Stack:** C11/GNU11, STM32G474RE HAL (`I2C1` MPU6050, `TIM2/3` PWM, `USART1` telemetry), host `cc` unit tests, Arm GNU Toolchain `14.3.Rel1`.

**Spec:** [2026-12-22-imu-mode-switching-design.md](file:///Users/Utksh/Downloads/line-follower-robot/docs/superpowers/specs/2026-12-22-imu-mode-switching-design.md)

## Global Constraints

- `CONTROL_PERIOD_MS = 10U` and `IMU_UPDATE_PERIOD_MS = 10U`; `TELEMETRY_PERIOD_MS = 100U`; `DEBUG_TX_SIZE = 128U`.
- `Core/Src/curve_control.c` must have **zero HAL/CMSIS includes** so host `cc -std=c11 -Wall -Wextra -Werror` compiles and tests it directly.
- Hardware polarity verified from logs: left turns have `Gz > 0` (`steering < 0`, `R > L`); right turns have `Gz < 0` (`steering > 0`, `L > R`).
- `junction.c` remains responsible for 90° corners, T-junctions, and crossings; IMU mode switching never blocks or alters `JUNCTION_TURN_*` / `JUNCTION_CROSSING` triggers.
- Encoder RPM target scaling stays anchored to `CURVE_BASE_DUTY = 85.0f`, and encoder trim is disabled/reset whenever in `CURVE_MODE_SMOOTH` or when `|line_error| > 1.0f`.

## Review Focus

- **Single-tick straight-line spike (`Straight` log `Gz = 22.1 dps` or `Az = 289 dps²`):** `10 ms` EMA (`alpha = 0.18f`) + `3`-tick `>= 25.0 dps` entry must stay in `CURVE_MODE_NORMAL` (`0` switches).
- **S-curve zero-crossing (`Curve 1` / `Curve 2`, `Gz` flipping sign through `0`):** `15`-tick (`150 ms`) `<= 15.0 dps` exit debounce must avoid premature Normal chatter during rapid direction reversal.
- **Mid-loop centered sensor (`Curve 3`, `e = 0.0` while `Gz = +90 dps`):** Smooth mode must keep `base_duty = 70.0f` and apply negative `gyro_bias` (`R > L`), while opposing exit error (`e = +1.0`) must suppress `gyro_bias` to `0.0f`.
- **IMU disconnect / read error (`imu_ready == false`):** `curve_mode_update(&state, false, ...)` must immediately return `CURVE_MODE_NORMAL` and reset `gz_filtered` and debounce counters.
- **Encoder trim across mode switch (Normal `trim > 0` → Smooth):** `curve_encoder_trim_update()` and `curve_encoder_trim_allowed()` under `CURVE_MODE_SMOOTH` must immediately clear `correction` and `integral` to `0.0f` even when `|line_error| <= 1.0f`.

---

### Task 1: IMU Mode Classifier, Dual PID Profiles & Gyro Curve Hold (`curve_control`)

**Files:**
- Modify: `Core/Inc/curve_control.h`
- Modify: `Core/Src/curve_control.c`
- Modify: `Tests/test_curve_control.c`

**Interfaces:**
- Consumes: `sensors[8]`, `line_position`, `dt_s`, `imu_ready`, `gyro_z_dps`
- Produces (`Core/Inc/curve_control.h`):
  - `typedef enum { CURVE_MODE_NORMAL = 0, CURVE_MODE_SMOOTH } curve_mode_t;`
  - `typedef struct { curve_mode_t mode; float gz_filtered; uint8_t enter_samples; uint8_t exit_samples; } curve_mode_state_t;`
  - Constants:
    - `CURVE_BASE_DUTY = 85.0f`, `CURVE_MAX_DUTY = 100.0f`
    - Normal profile: `CURVE_NORMAL_BASE_DUTY = 88.0f`, `CURVE_NORMAL_SPEED_DROP = 10.0f`, `CURVE_NORMAL_CORRECTION_LIMIT = 22.0f`, `CURVE_NORMAL_KP = 3.5f`, `CURVE_NORMAL_CURVE_KP = 1.0f`, `CURVE_NORMAL_KI = 0.04f`, `CURVE_NORMAL_KD = 0.60f`, `CURVE_NORMAL_D_FILTER = 0.10f`
    - Smooth profile: `CURVE_SMOOTH_BASE_DUTY = 70.0f`, `CURVE_SMOOTH_SPEED_DROP = 12.0f`, `CURVE_SMOOTH_CORRECTION_LIMIT = 45.0f`, `CURVE_SMOOTH_KP = 5.0f`, `CURVE_SMOOTH_CURVE_KP = 2.5f`, `CURVE_SMOOTH_KI = 0.04f`, `CURVE_SMOOTH_KD = 1.20f`, `CURVE_SMOOTH_D_FILTER = 0.25f`
    - IMU filter/hysteresis/FF: `CURVE_IMU_EMA_ALPHA = 0.18f`, `CURVE_IMU_ENTER_DPS = 25.0f`, `CURVE_IMU_EXIT_DPS = 15.0f`, `CURVE_IMU_ENTER_SAMPLES = 3U`, `CURVE_IMU_EXIT_SAMPLES = 15U`, `CURVE_IMU_FF_GAIN = 0.07f`, `CURVE_IMU_FF_LIMIT = 8.0f`, `CURVE_IMU_FF_OPPOSE_ERROR = 0.5f`
  - `void curve_mode_reset(curve_mode_state_t *state);`
  - `curve_mode_t curve_mode_update(curve_mode_state_t *state, bool imu_ready, float gyro_z_dps);`
  - `curve_output_t curve_pid_step(curve_pid_state_t *state, float line_position, float dt_s, curve_mode_t mode, float gz_filtered);`
  - `bool curve_encoder_trim_allowed(curve_mode_t mode, float line_error);`
  - `void curve_encoder_trim_update(curve_encoder_state_t *state, float *correction, curve_mode_t mode, float line_error, float target_duty, float base_duty, float target_rpm, float feedback_rpm, float dt_s, float kp, float ki, float kd, float output_limit);`

- [ ] **Step 1: Write failing tests in `Tests/test_curve_control.c` for IMU mode classification, Normal vs Smooth profiles, signed gyro hold, and mode-gated encoder trim**

Update existing calls in `Tests/test_curve_control.c` to the mode-aware signatures and add test cases verifying:
1. Straight-line snap (`22.1 dps` repeated or 1-tick `45.0 dps` spike) keeps `curve_mode_update(&mstate, true, ...)` in `CURVE_MODE_NORMAL`.
2. Sustained curve (`35.0 dps` for `>= 10` ticks so EMA crosses `25.0 dps` for `3` ticks) enters `CURVE_MODE_SMOOTH`; brief `< 15.0 dps` dip (`5` ticks) stays in `CURVE_MODE_SMOOTH`; `15` ticks of `<= 15.0 dps` returns to `CURVE_MODE_NORMAL`.
3. `curve_mode_update(&mstate, false, 80.0f)` while in `CURVE_MODE_SMOOTH` immediately resets to `CURVE_MODE_NORMAL` and zeroes `gz_filtered`.
4. `curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_NORMAL, 0.0f)` -> `base_duty == 88.0f`, `left_target == 88.0f`, `right_target == 88.0f`; `e = -0.5f` in Normal mode produces calmer differential (`fabsf(out.steering) < 3.0f`, `base_duty > 86.0f`).
5. `curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_SMOOTH, 90.0f)` (left loop at `e = 0.0`) -> `base_duty == 70.0f`, negative `steering` (`-6.3f`), `left_target < right_target` (`63.7f < 76.3f`).
6. `curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_SMOOTH, -80.0f)` (right loop at `e = 0.0`) -> positive `steering` (`+5.6f`), `left_target > right_target` (`75.6f > 64.4f`).
7. Opposing exit error (`line_position = 4.5f`, `error = +1.0f` while `gz_filtered = +90.0f` in `CURVE_MODE_SMOOTH`) suppresses `gyro_bias` (steering equals pure PID without negative bias).
8. Far-left edge in `CURVE_MODE_SMOOTH` (`line_position = 0.0f`, `gz_filtered = 0.0f`) -> `base_duty == 58.0f` (`70 - 12`), `steering == -45.0f`, `left_target == 13.0f`, `right_target == 100.0f`.
9. `curve_encoder_trim_allowed(CURVE_MODE_SMOOTH, 0.0f)` returns `false`, and `curve_encoder_trim_update` clears existing positive `trim` / `integral` when `mode == CURVE_MODE_SMOOTH`.

- [ ] **Step 2: Run host compiler to verify test failure against old `curve_control.h` / `curve_control.c`**

Run: `cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_curve_control.c Core/Src/curve_control.c -lm -o /tmp/test_curve_control`
Expected: FAIL with compile errors for missing `curve_mode_t`, `curve_mode_update`, and extra parameters on `curve_pid_step` / `curve_encoder_trim_allowed`.

- [ ] **Step 3: Implement IMU mode classifier, Normal/Smooth profiles, signed gyro hold, and mode-gated encoder trim in `Core/Inc/curve_control.h` and `Core/Src/curve_control.c`**

Implement exact declarations in `Core/Inc/curve_control.h` and bodies in `Core/Src/curve_control.c`:
- `curve_mode_reset`: sets `mode = CURVE_MODE_NORMAL`, `gz_filtered = 0.0f`, `enter_samples = 0U`, `exit_samples = 0U`.
- `curve_mode_update`: if `!imu_ready`, calls `curve_mode_reset(state)` and returns `CURVE_MODE_NORMAL`; otherwise updates `gz_filtered += CURVE_IMU_EMA_ALPHA * (gyro_z_dps - gz_filtered)` and runs hysteresis with `enter_samples >= CURVE_IMU_ENTER_SAMPLES` (`25.0f` / `3U`) and `exit_samples >= CURVE_IMU_EXIT_SAMPLES` (`15.0f` / `15U`).
- `curve_pid_step`: selects Normal vs Smooth gains/limits/base/drop from `mode`; adds `gyro_bias = clamp(-CURVE_IMU_FF_GAIN * gz_filtered, -CURVE_IMU_FF_LIMIT, CURVE_IMU_FF_LIMIT)` in `CURVE_MODE_SMOOTH` unless `(error * raw_bias < 0.0f) && (abs_error > CURVE_IMU_FF_OPPOSE_ERROR)`; clamps final steering to `[-limit, limit]` and targets to `[0.0f, CURVE_MAX_DUTY]`.
- `curve_encoder_trim_allowed` & `curve_encoder_trim_update`: allow trim only when `(mode == CURVE_MODE_NORMAL) && (abs_error <= CURVE_ENCODER_TRIM_MAX_ERROR)`.

- [ ] **Step 4: Run both host test suites to verify GREEN**

Run:
```bash
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc Tests/test_curve_control.c Core/Src/curve_control.c -lm -o /tmp/test_curve_control && /tmp/test_curve_control && \
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc Tests/test_junction.c Core/Src/junction.c -o /tmp/test_junction && /tmp/test_junction && \
rm -f /tmp/test_curve_control /tmp/test_junction
```
Expected: `0 failure(s)` in both suites and exit code `0`.

- [ ] **Step 5: Commit Task 1**

```bash
git add Core/Inc/curve_control.h Core/Src/curve_control.c Tests/test_curve_control.c
git commit -m "feat: add IMU Normal/Smooth mode classifier and dual PID profiles"
```

---

### Task 2: Integrate IMU Mode Switching & Mode Telemetry into `Core/Src/main.c`

**Files:**
- Modify: `Core/Src/main.c`

**Interfaces:**
- Consumes: `curve_mode_t`, `curve_mode_state_t`, `curve_mode_reset()`, `curve_mode_update()`, `curve_pid_step(..., active_mode, gz_filtered)`, `curve_encoder_trim_allowed(active_mode, line_error)`, `curve_encoder_trim_update(..., active_mode, ...)` from Task 1 (`Core/Inc/curve_control.h`).

- [ ] **Step 1: Update `Core/Src/main.c` state, mode update, PID call, encoder trim gating, and telemetry**

In `Core/Src/main.c`:
1. Add `static curve_mode_state_t curve_mode = {0};` alongside `line_pid` in `main()`.
2. On every `CONTROL_PERIOD_MS` tick right after `mpu6050_read_z(...)` (and if `!imu_ready` or `mpu6050_read_z` fails), compute:
   `curve_mode_t active_mode = curve_mode_update(&curve_mode, imu_ready, gyro_z_dps);`
3. In the `!line_valid || (junction.state == JUNCTION_STOPPED)` branch: reset `&curve_mode` when `junction.state == JUNCTION_STOPPED`.
4. In the normal/single-arm curve branch (`else`):
   - Call `curve_pid_step(&line_pid, line_position, (float)CONTROL_PERIOD_MS / 1000.0f, active_mode, curve_mode.gz_filtered);`
   - Update `curve_encoder_trim_allowed(active_mode, line_error)` and `curve_encoder_trim_update(..., active_mode, line_error, ...)`.
5. Update `telemetry_task(...)` signature and format string to append `N` (`CURVE_MODE_NORMAL`) or `M` (`CURVE_MODE_SMOOTH`) after the validity character (e.g., `FVN` / `FVM` / `LVN`), passing `active_mode` at both `telemetry_task` call sites.

- [ ] **Step 2: Run all host tests and compile/link full STM32 firmware with Arm GNU Toolchain `14.3.Rel1`**

Run:
```bash
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc Tests/test_junction.c Core/Src/junction.c -o /tmp/test_junction && /tmp/test_junction && \
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc Tests/test_curve_control.c Core/Src/curve_control.c -lm -o /tmp/test_curve_control && /tmp/test_curve_control && \
rm -f /tmp/test_junction /tmp/test_curve_control
```
And compile/link the full STM32 ELF into `/tmp/stm_build_imu/` using `/Users/Utksh/toolchains/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin/arm-none-eabi-gcc` (with `-Wall` checking `Core/Src/main.c` and `Core/Src/curve_control.c` have zero warnings).
Expected: Host suites `0 failure(s)`, `arm-none-eabi-gcc` build + `arm-none-eabi-size` exit `0`.

- [ ] **Step 3: Commit Task 2**

```bash
git add Core/Src/main.c
git commit -m "feat: switch Normal/Smooth modes from IMU yaw rate in main loop"
```
