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

  /* IR + IMU fused mode classifier: straight wobble stays Normal; matching curve enters Smooth. */
  curve_mode_state_t mstate = {0};
  curve_mode_t mode = CURVE_MODE_NORMAL;
  for (int i = 0; i < 20; i++) {
    mode = curve_mode_update(&mstate, true, true, 0.5f, 22.1f);
  }
  check("repeated 22.1 dps straight jitter stays Normal", mode == CURVE_MODE_NORMAL);

  curve_mode_reset(&mstate);
  for (int i = 0; i < 15; i++) {
    mode = curve_mode_update(&mstate, true, true, 0.0f, 32.0f);
  }
  check("moderate 32 dps gyro without IR line offset stays Normal",
        mode == CURVE_MODE_NORMAL);

  curve_mode_reset(&mstate);
  for (int i = 0; i < 15; i++) {
    mode = curve_mode_update(&mstate, true, true, 0.5f, 34.0f);
  }
  check("opposing-sign straight wobble stays Normal",
        mode == CURVE_MODE_NORMAL);

  curve_mode_reset(&mstate);
  mode = curve_mode_update(&mstate, true, true, 2.0f, 0.0f);
  check("single-sample IR spike with zero gyro stays Normal",
        mode == CURVE_MODE_NORMAL);

  curve_mode_reset(&mstate);
  mode = curve_mode_update(&mstate, true, true, 2.0f, -50.0f);
  mode = curve_mode_update(&mstate, true, true, 2.0f, -60.0f);
  check("abrupt curve IR >= 1.5 with matching IMU enters Smooth in 20ms",
        mode == CURVE_MODE_SMOOTH);

  curve_mode_reset(&mstate);
  for (int i = 0; i < 12; i++) {
    mode = curve_mode_update(&mstate, true, true, -1.0f, 35.0f);
  }
  check("sustained matching IR + 35 dps curve enters Smooth",
        mode == CURVE_MODE_SMOOTH);

  for (int i = 0; i < 8; i++) {
    mode = curve_mode_update(&mstate, true, true, 0.0f, 0.0f);
  }
  check("brief S-curve zero-crossing keeps Smooth", mode == CURVE_MODE_SMOOTH);

  for (int i = 0; i < 30; i++) {
    mode = curve_mode_update(&mstate, true, true, 0.0f, 0.0f);
  }
  check("sustained straight returns to Normal", mode == CURVE_MODE_NORMAL);

  curve_mode_reset(&mstate);
  for (int i = 0; i < 16; i++) {
    mode = curve_mode_update(&mstate, true, true, 0.0f, -60.0f);
  }
  check("sustained tight -60 dps loop enters Smooth", mode == CURVE_MODE_SMOOTH);

  curve_mode_reset(&mstate);
  mode = curve_mode_update(&mstate, true, false, 2.0f, 0.0f);
  check("IMU offline ignores 1-sample IR glitch", mode == CURVE_MODE_NORMAL);
  mode = curve_mode_update(&mstate, true, false, 2.0f, 0.0f);
  mode = curve_mode_update(&mstate, true, false, 2.0f, 0.0f);
  check("IMU offline falls back to IR-only Smooth on sustained curve",
        mode == CURVE_MODE_SMOOTH);
  for (int i = 0; i < 25; i++) {
    mode = curve_mode_update(&mstate, true, false, 0.0f, 0.0f);
  }
  check("IMU offline returns to Normal on sustained straight",
        mode == CURVE_MODE_NORMAL);

  mode = curve_mode_update(&mstate, false, true, 2.0f, -60.0f);
  check("corner pivot or disable resets to Normal and clears filter",
        (mode == CURVE_MODE_NORMAL) && near(mstate.gz_filtered, 0.0f) &&
        (mstate.enter_samples == 0U) && (mstate.ir_enter_samples == 0U) &&
        (mstate.high_enter_samples == 0U) && (mstate.exit_samples == 0U));

  /* Normal vs Smooth PID profiles (above 80% friction floor + blended transitions). */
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

  /* Switching Normal -> Smooth slows crisply into bends without sudden stall drop. */
  curve_pid_reset(&state);
  (void)curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_NORMAL, 0.0f);
  out = curve_pid_step(&state, 1.5f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  check("Normal to Smooth entry slows smoothly in time for 45-degree bend",
        (out.base_duty > 81.5f) && (out.base_duty < 84.5f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 0.0f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  check("Smooth far-left edge tames outer wheel to 95 while inside rolls at 50",
        near(out.base_duty, 64.0f) && near(out.steering, -31.0f) &&
        near(out.left_target, 50.0f) && near(out.right_target, 95.0f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 7.0f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  check("Smooth far-right edge tames outer wheel to 95 while inside rolls at 50",
        near(out.base_duty, 64.0f) && near(out.steering, 31.0f) &&
        near(out.left_target, 95.0f) && near(out.right_target, 50.0f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 1.5f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  check("Smooth 45-degree bend slows outside wheel below 90 to prevent overshoot",
        (out.base_duty > 70.0f) && (out.base_duty < 71.8f) &&
        (out.left_target > 53.0f) && (out.left_target < 56.5f) &&
        (out.right_target > 85.0f) && (out.right_target < 89.0f));

  curve_pid_reset(&state);
  (void)curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  out = curve_pid_step(&state, 4.0f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  check("Smooth 1-sensor step suppresses D-kick jitter",
        (out.steering > 0.0f) && (out.steering < 11.0f));

  /* Signed gyro curve hold at e = 0.0 holds 80% base in Smooth curves. */
  curve_pid_reset(&state);
  out = curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_SMOOTH, 90.0f);
  check("Smooth left loop (Gz +90) holds 80 base and steers left (R > L)",
        near(out.base_duty, 80.0f) && near(out.steering, -3.6f) &&
        near(out.left_target, 76.4f) && near(out.right_target, 83.6f));

  curve_pid_reset(&state);
  out = curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_SMOOTH, -80.0f);
  check("Smooth right loop (Gz -80) holds 80 base and steers right (L > R)",
        near(out.base_duty, 80.0f) && near(out.steering, 3.2f) &&
        near(out.left_target, 83.2f) && near(out.right_target, 76.8f));

  /* Coordinated wheel slew ramping prevents sudden steps and single-wheel stall. */
  float l = curve_slew_duty(0.0f, 70.0f, 3.5f, 78.0f);
  float r = curve_slew_duty(0.0f, 96.0f, 3.5f, 78.0f);
  check("startup from stop breaks friction on both wheels together",
        near(l, 70.0f) && near(r, 78.0f));

  float stepped = curve_slew_duty(88.0f, 64.0f, 3.5f, 78.0f);
  check("deceleration changes gradually by max_step", near(stepped, 84.5f));
  stepped = curve_slew_duty(76.0f, 0.0f, 5.0f, 78.0f);
  check("stopping cuts off cleanly below deadband", near(stepped, 0.0f));

  float rev = curve_slew_duty(80.0f, -92.0f, 14.0f, 86.0f);
  check("corner polarity flip pauses through zero before reverse kick",
        near(rev, 0.0f));
  rev = curve_slew_duty(rev, -92.0f, 14.0f, 86.0f);
  check("corner reverse breakaway kicks to -86 before full -92",
        near(rev, -86.0f));
  rev = curve_slew_duty(rev, -92.0f, 14.0f, 86.0f);
  check("corner reverse ramps smoothly to -92", near(rev, -92.0f));

  check("follow slew scales progressively from Normal to outer edge",
        near(curve_follow_slew_step(0.5f), 6.0f) &&
        near(curve_follow_slew_step(1.0f), 6.0f) &&
        near(curve_follow_slew_step(-2.0f), 6.8f) &&
        near(curve_follow_slew_step(-3.5f), 8.0f));

  curve_pid_seed_base(&state, 72.0f);
  out = curve_pid_step(&state, 3.5f, 0.01f, CURVE_MODE_NORMAL, 0.0f);
  check("seeding PID base duty blends smoothly instead of cold-jumping",
        near(out.base_duty, 74.24f));

  /* Opposing line error tapers gyro hold smoothly down to 0 by |e| >= 0.6. */
  curve_pid_reset(&state);
  curve_output_t pure = curve_pid_step(&state, 4.5f, 0.01f, CURVE_MODE_SMOOTH, 0.0f);
  curve_pid_reset(&state);
  curve_output_t opp = curve_pid_step(&state, 4.5f, 0.01f, CURVE_MODE_SMOOTH, 90.0f);
  check("opposing error >= 0.6 suppresses gyro hold", near(opp.steering, pure.steering));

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
