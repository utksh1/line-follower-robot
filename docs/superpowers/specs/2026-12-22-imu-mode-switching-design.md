# IMU Normal / Smooth Mode Switching Design

**Date:** 2026-12-22  
**Branch:** `main` (starting from `0bdb960`)  
**Scope:** Small behavioral feature across `Core/Inc/curve_control.h`, `Core/Src/curve_control.c`, `Core/Src/main.c`, and `Tests/test_curve_control.c`

## 1. Intent & Why

Analysis of the 5 logged runs (Straight, Curves 1–3, Curve 4 90°) shows two issues with the single-profile controller:
1. On straights (`|Gz| < 22.1 dps`, median `2.3 dps`), `0.5`-sensor flickers trigger sharp D-kicks (`L70 R100` → `L96 R83`), shaking the robot sideways (`Gz` spikes to `22.1 dps`, `Az` to `248 dps²`).
2. Inside sustained loops (`Curve 3`, `Gz = +70..+112 dps`), brief `e = 0.0` crossings reset `base_duty` back to `85%`, surging straight outward (`L92 R88`) until `e = -1.0` returns.

Switching between **Normal** (straight-line) and **Smooth** (curve-carving) profiles using filtered MPU6050 `Gz` (while keeping `Az` telemetry-only due to `10 ms` differentiation noise) eliminates both behaviors without interfering with 90° junction detection.

## 2. Goals, Non-Goals & Constraints

- **Goals:**
  - Zero false switches on straight lines (`Straight` log: `0` ticks `>= 25 dps`).
  - Calm, fast straight tracking in Normal mode; steady lowered speed (`~70%`) and signed-`Gz` curve hold in Smooth mode across Curves 1–3.
  - Safe fallback to Normal mode if `imu_ready == false` or `JUNCTION_STOPPED`.
- **Non-Goals:**
  - Replacing IR-based 90° corner/crossing detection (`junction.c`), since `|Gz|` in 90° pivots (`60–90 dps`) overlaps with tight curves (`60–112 dps`).
  - Using raw `Az` in closed-loop control.
- **Constraints:**
  - Existing `10 ms` `CONTROL_PERIOD_MS` / `IMU_UPDATE_PERIOD_MS`, `100 ms` telemetry/encoder sampling, `128`-byte `debug_uart` buffer, zero HAL includes in `curve_control.c`.

## 3. Approaches Considered

1. **Approach 1: Discrete Hysteresis Switch (Two Profiles Only).** Simpler, but leaves `e = 0.0` inside sustained loops relying solely on IR error after entering Smooth mode.
2. **Approach 2 (Selected): Discrete Hysteresis Switch + Gyro Curve Hold (`|Gz|` + signed `Gz_filt`).** Switches cleanly at `>= 25 dps` / `<= 15 dps`, uses calm gains on straights, lowers curve base duty to `70%` throughout Smooth mode, and applies a bounded signed-`Gz` curve bias (`-k_ff * gz_filt`) when line error does not oppose the turn.
3. **Approach 3: Continuous `|Gz|` Gain Blending.** Avoids step transitions, but reacts slower on sudden curves (`Curve 1`) and lacks a distinct `N` vs `M` telemetry state.

## 4. Proposed Design

### A. IMU Mode Classifier & Filter (`curve_control.h` / `curve_control.c`)
- Run a `10 ms` EMA filter on `gz_dps`: `gz_filt += 0.18f * (gz_dps - gz_filt)` (~45 ms time constant).
- Hysteresis with debounce:
  - **Enter Smooth (`CURVE_MODE_SMOOTH`):** `|gz_filt| >= 25.0f` for `3` consecutive `10 ms` samples (`30 ms`).
  - **Exit to Normal (`CURVE_MODE_NORMAL`):** `|gz_filt| <= 15.0f` for `15` consecutive `10 ms` samples (`150 ms`).
  - Reset to `CURVE_MODE_NORMAL` and zero filter/counters if `!imu_ready` or on `curve_mode_reset()`.

### B. Dual PID Profiles + Curve Bias (`curve_control.c`)
- **Normal Mode (`CURVE_MODE_NORMAL`):**
  - `base_duty = 88.0f` (with small edge slowdown `10.0f` if `|e|` grows before Smooth triggers), `correction_limit = 22.0f`, `Kp = 3.5f`, `curve_kp = 1.0f`, `Ki = 0.04f`, `Kd = 0.60f`, `D_FILTER = 0.10f` — stops `e = ±0.5` straight-line D-kick wobble.
- **Smooth Mode (`CURVE_MODE_SMOOTH`):**
  - `base_duty = 70.0f` (with `12.0f` additional drop toward outer edge `|e| = 3.5`, floor `58.0f`), `correction_limit = 45.0f`, `Kp = 5.0f`, `curve_kp = 2.5f`, `Ki = 0.04f`, `Kd = 1.20f`, `D_FILTER = 0.25f`.
  - **Signed gyro curve hold:** In hardware logs, left turns have `Gz > 0` (requiring `steering < 0`, `R > L`) and right turns have `Gz < 0` (`steering > 0`, `L > R`). Add `gyro_bias = clamp(-0.07f * gz_filt, -8.0f, 8.0f)` **unless** line error opposes the turn by `> 0.5` sensors (`(error * (-gz_filt) < 0.0f) && (|error| > 0.5f)`), so steady loops (`Curve 3`) hold their arc through `e = 0.0` while exiting back onto a straight never lags.
- **Encoder Trim Gating:** Allow encoder trim only in `CURVE_MODE_NORMAL` (when `|line_error| <= 1.0f`); reset encoder trim/integrals in `CURVE_MODE_SMOOTH`.

### C. Integration & Telemetry (`Core/Src/main.c`)
- Update `imu_mode` on every `10 ms` tick using `imu_ready ? gyro_z_dps : 0.0f`, reset on `JUNCTION_STOPPED`.
- Pass mode into `curve_pid_step` and `curve_encoder_trim_update`.
- Append ` N` or ` M` (`Normal` / `Smooth`) to `telemetry_task()` output so mode transitions appear directly in terminal logs.

## 5. Verification Plan

- Add host unit tests in `Tests/test_curve_control.c` verifying:
  - `10 ms` EMA + hysteresis (`25 / 15 dps`, `3`-tick enter / `15`-tick exit, no switch on `< 22 dps` straight snaps, `!imu_ready` resets to Normal).
  - Normal mode calmer gains on `e = ±0.5` vs Smooth mode `70%` base + signed `gyro_bias` sign matching `Curve 1`/`Curve 3` polarity (`Gz > 0` → `R > L`, `Gz < 0` → `L > R`), and opposing-error suppression.
  - Encoder trim disabled/reset in Smooth mode.
- Replay all 5 logged telemetry traces against the classifier logic in host verification, plus compile/link full STM32 firmware (`Arm GNU Toolchain 14.3.Rel1`).
