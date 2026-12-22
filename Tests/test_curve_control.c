/* PC tests for IMU mode switching and dual-profile steering math. Run:
 *   cc -std=c11 -Wall -Wextra -ICore/Inc Tests/test_curve_control.c \
 *      Core/Src/curve_control.c -lm -o /tmp/test_curve_control && /tmp/test_curve_control
 */
#include "curve_control.h"

#include <math.h>
#include <stdio.h>

static int failures = 0;

static void check(const char *name, bool ok)
{
  if (!ok) failures++;
  printf("%s %s\n", ok ? "ok  " : "FAIL", name);
}

static bool near(float a, float b)
{
  return fabsf(a - b) < 0.001f;
}

static void pattern_to_sensors(const char *pattern, uint8_t sensors[8])
{
  for (int i = 0; i < 8; i++) sensors[i] = (uint8_t)(pattern[i] == '1');
}

int main(void)
{
  uint8_t sensors[8];
  float pos = -1.0f;

  pattern_to_sensors("00011000", sensors);
  check("centered 2-sensor line valid", curve_line_position(sensors, &pos) && near(pos, 3.5f));

  pattern_to_sensors("11111100", sensors);
  check("steep 6-sensor bend valid", curve_line_position(sensors, &pos) && near(pos, 2.5f));

  pattern_to_sensors("11111110", sensors);
  pos = 42.0f;
  check("7-sensor bar rejected without overwriting pos",
        !curve_line_position(sensors, &pos) && near(pos, 42.0f));

  pattern_to_sensors("10000001", sensors);
  check("split group rejected", !curve_line_position(sensors, &pos));

  pattern_to_sensors("11000110", sensors);
  check("split 4-sensor pattern rejected", !curve_line_position(sensors, &pos));

  pattern_to_sensors("00000000", sensors);
  check("all white rejected", !curve_line_position(sensors, &pos));

  /* IMU mode classifier: straight snaps stay Normal, sustained curve or abrupt IR error enters Smooth. */
  curve_mode_state_t mstate = {0};
  curve_mode_t mode = CURVE_MODE_NORMAL;
  for (int i = 0; i < 20; i++) {
    mode = curve_mode_update(&mstate, true, 0.5f, 22.1f);
  }
  check("repeated 22.1 dps straight jitter stays Normal", mode == CURVE_MODE_NORMAL);

  curve_mode_reset(&mstate);
  mode = curve_mode_update(&mstate, true, 0.0f, 45.0f);
  mode = curve_mode_update(&mstate, true, 0.0f, 0.0f);
  check("single 45 dps spike stays Normal", mode == CURVE_MODE_NORMAL);

  curve_mode_reset(&mstate);
  mode = curve_mode_update(&mstate, true, 2.0f, -2.7f);
  check("abrupt curve IR error >= 1.5 enters Smooth immediately",
        mode == CURVE_MODE_SMOOTH);

  curve_mode_reset(&mstate);
  for (int i = 0; i < 12; i++) {
    mode = curve_mode_update(&mstate, true, 0.0f, 35.0f);
  }
  check("sustained 35 dps enters Smooth", mode == CURVE_MODE_SMOOTH);

  for (int i = 0; i < 5; i++) {
    mode = curve_mode_update(&mstate, true, 0.0f, 0.0f);
  }
  check("brief S-curve zero-crossing keeps Smooth", mode == CURVE_MODE_SMOOTH);

  for (int i = 0; i < 25; i++) {
    mode = curve_mode_update(&mstate, true, 0.0f, 0.0f);
  }
  check("sustained straight returns to Normal", mode == CURVE_MODE_NORMAL);

  for (int i = 0; i < 12; i++) {
    mode = curve_mode_update(&mstate, true, 0.0f, -60.0f);
  }
  check("sustained negative rate enters Smooth", mode == CURVE_MODE_SMOOTH);
  mode = curve_mode_update(&mstate, false, 2.0f, -60.0f);
  check("pivot or IMU disable resets to Normal and clears filter",
        (mode == CURVE_MODE_NORMAL) && near(mstate.gz_filtered, 0.0f) &&
        (mstate.enter_samples == 0U) && (mstate.exit_samples == 0U));

  /* Normal vs Smooth PID profiles. */
  curve_pid_state_t state = {0};
  curve_output_t out = curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_NORMAL, 0.0f);
  check("Normal centered base duty is 88",
        near(out.error, 0.0f) && near(out.base_duty, 88.0f) &&
        near(out.left_target, 88.0f) && near(out.right_target, 88.0f));

  curve_pid_reset(&state);
  (void)curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_NORMAL, 0.0f);
  out = curve_pid_step(&state, 3.0f, 0.01f, CURVE_MODE_NORMAL, 0.0f);
  check("Normal near-center step with D-term stays controlled",
        near(out.error, -0.5f) && (-6.0f < out.steering) &&
        (out.steering < -4.0f) && (out.base_duty > 86.0f) &&
        (out.left_target < out.right_target));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 0.0f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  check("Smooth far-left edge slows to 58 and carves at 13/100",
        near(out.base_duty, 58.0f) && near(out.steering, -45.0f) &&
        near(out.left_target, 13.0f) && near(out.right_target, 100.0f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 7.0f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  check("Smooth far-right edge slows to 58 and carves at 100/13",
        near(out.base_duty, 58.0f) && near(out.steering, 45.0f) &&
        near(out.left_target, 100.0f) && near(out.right_target, 13.0f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 1.5f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  check("Smooth medium bend lowers base and widens wheel differential",
        (out.base_duty > 62.0f) && (out.base_duty < 65.0f) &&
        (out.left_target < 46.0f) && (out.right_target > 80.0f));

  /* Signed gyro curve hold at e = 0.0 matches hardware Gz polarity. */
  curve_pid_reset(&state);
  out = curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_SMOOTH, 90.0f);
  check("Smooth left loop (Gz +90) holds 70 base and steers left (R > L)",
        near(out.base_duty, 70.0f) && near(out.steering, -6.3f) &&
        near(out.left_target, 63.7f) && near(out.right_target, 76.3f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_SMOOTH, -80.0f);
  check("Smooth right loop (Gz -80) holds 70 base and steers right (L > R)",
        near(out.base_duty, 70.0f) && near(out.steering, 5.6f) &&
        near(out.left_target, 75.6f) && near(out.right_target, 64.4f));

  /* Opposing line error suppresses gyro hold so curve exits cleanly. */
  curve_pid_reset(&state);
  curve_output_t pure = curve_pid_step(&state, 4.5f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  curve_pid_reset(&state);
  curve_output_t opp = curve_pid_step(&state, 4.5f, 0.01f, CURVE_MODE_SMOOTH, 90.0f);
  check("opposing error > 0.5 suppresses gyro hold", near(opp.steering, pure.steering));

  /* Integral clamp and non-positive dt guard stay finite and bounded. */
  for (int i = 0; i < 1000; i++) {
    out = curve_pid_step(&state, 7.0f, 0.05f, CURVE_MODE_SMOOTH, -120.0f);
  }
  out = curve_pid_step(&state, 7.0f, 0.0f, CURVE_MODE_SMOOTH, -120.0f);
  check("integral clamped and outputs stay within [0, 100]",
        (state.integral <= 10.001f) && (state.integral >= -10.001f) &&
        (out.left_target >= 0.0f) && (out.left_target <= 100.0f) &&
        (out.right_target >= 0.0f) && (out.right_target <= 100.0f));

  curve_pid_reset(&state);
  check("reset clears all PID state",
        near(state.integral, 0.0f) && near(state.previous_error, 0.0f) &&
        near(state.derivative_filtered, 0.0f) && !state.previous_error_valid);

  /* Encoder trim is active only in Normal mode and within 1 sensor of center. */
  check("encoder trim allowed only in Normal mode within 1 sensor",
        curve_encoder_trim_allowed(CURVE_MODE_NORMAL, 0.0f) &&
        curve_encoder_trim_allowed(CURVE_MODE_NORMAL, -1.0f) &&
        curve_encoder_trim_allowed(CURVE_MODE_NORMAL, 1.0f) &&
        !curve_encoder_trim_allowed(CURVE_MODE_NORMAL, -1.5f) &&
        !curve_encoder_trim_allowed(CURVE_MODE_SMOOTH, 0.0f));

  curve_encoder_state_t enc = {0};
  float trim = 0.0f;
  curve_encoder_trim_update(&enc, &trim, CURVE_MODE_NORMAL, 0.5f, 88.0f, 85.0f,
                            120.0f, 100.0f, 0.1f, 0.020f, 0.010f, 0.0f, 35.0f);
  check("Normal straight mismatch produces positive encoder trim and integral",
        (trim > 0.0f) && (enc.integral > 0.0f));

  curve_encoder_trim_update(&enc, &trim, CURVE_MODE_SMOOTH, 0.0f, 70.0f, 85.0f,
                            120.0f, 100.0f, 0.1f, 0.020f, 0.010f, 0.0f, 35.0f);
  check("Smooth mode clears encoder trim and integral even when centered",
        near(trim, 0.0f) && near(enc.integral, 0.0f) &&
        near(enc.previous_error, 0.0f));

  printf("%d failure(s)\n", failures);
  return failures == 0 ? 0 : 1;
}
