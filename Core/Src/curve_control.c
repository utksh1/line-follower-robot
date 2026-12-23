#include "curve_control.h"

#define CURVE_CENTER_POSITION  3.5f
#define CURVE_MAX_ACTIVE       6U

typedef struct {
  float base_duty;
  float speed_drop;
  float correction_limit;
  float kp;
  float curve_kp;
  float ki;
  float kd;
  float d_filter;
} curve_profile_t;

static const curve_profile_t curve_profiles[2] = {
  [CURVE_MODE_NORMAL] = {
    .base_duty = CURVE_NORMAL_BASE_DUTY,
    .speed_drop = CURVE_NORMAL_SPEED_DROP,
    .correction_limit = CURVE_NORMAL_CORRECTION_LIMIT,
    .kp = CURVE_NORMAL_KP,
    .curve_kp = CURVE_NORMAL_CURVE_KP,
    .ki = CURVE_NORMAL_KI,
    .kd = CURVE_NORMAL_KD,
    .d_filter = CURVE_NORMAL_D_FILTER
  },
  [CURVE_MODE_SMOOTH] = {
    .base_duty = CURVE_SMOOTH_BASE_DUTY,
    .speed_drop = CURVE_SMOOTH_SPEED_DROP,
    .correction_limit = CURVE_SMOOTH_CORRECTION_LIMIT,
    .kp = CURVE_SMOOTH_KP,
    .curve_kp = CURVE_SMOOTH_CURVE_KP,
    .ki = CURVE_SMOOTH_KI,
    .kd = CURVE_SMOOTH_KD,
    .d_filter = CURVE_SMOOTH_D_FILTER
  }
};

static float abs_float(float value)
{
  return (value < 0.0f) ? -value : value;
}

float curve_clamp_float(float value, float minimum, float maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

float curve_slew_duty(float current, float target, float max_step,
                      float kick_floor)
{
  if (max_step <= 0.0f) {
    return target;
  }
  if (abs_float(target) < 1.0f) {
    if (abs_float(current) <= kick_floor) {
      return 0.0f;
    }
    float delta = -current;
    return (delta > max_step) ? (current + max_step) :
           ((delta < -max_step) ? (current - max_step) : 0.0f);
  }
  if ((current * target < 0.0f) && (abs_float(current) <= kick_floor)) {
    return 0.0f;
  }
  if (abs_float(current) < 1.0f) {
    float start = (abs_float(target) < kick_floor) ?
                  abs_float(target) : kick_floor;
    return (target > 0.0f) ? start : -start;
  }
  float delta = target - current;
  if (delta > max_step) {
    return current + max_step;
  }
  if (delta < -max_step) {
    return current - max_step;
  }
  return target;
}

float curve_follow_slew_step(float line_error)
{
  float ratio = curve_clamp_float(
      (abs_float(line_error) - 1.0f) / (CURVE_CENTER_POSITION - 1.0f),
      0.0f, 1.0f);
  return CURVE_AUTO_SLEW_STEP +
         (ratio * (CURVE_EDGE_SLEW_STEP - CURVE_AUTO_SLEW_STEP));
}

bool curve_line_position(const uint8_t sensors[8], float *position)
{
  uint8_t count = 0U;
  uint8_t groups = 0U;
  uint16_t sum = 0U;

  for (uint8_t i = 0U; i < 8U; i++) {
    if (sensors[i] == 0U) continue;
    count++;
    sum += i;
    if ((i == 0U) || (sensors[i - 1U] == 0U)) groups++;
  }

  if ((count == 0U) || (count > CURVE_MAX_ACTIVE) || (groups != 1U)) {
    return false;
  }
  *position = (float)sum / (float)count;
  return true;
}

void curve_mode_reset(curve_mode_state_t *state)
{
  state->mode = CURVE_MODE_NORMAL;
  state->gz_filtered = 0.0f;
  state->enter_samples = 0U;
  state->ir_enter_samples = 0U;
  state->high_enter_samples = 0U;
  state->exit_samples = 0U;
}

curve_mode_t curve_mode_update(curve_mode_state_t *state, bool enabled,
                               bool imu_valid, float line_error,
                               float gyro_z_dps)
{
  if (!enabled) {
    curve_mode_reset(state);
    return CURVE_MODE_NORMAL;
  }

  float abs_err = abs_float(line_error);

  if (!imu_valid) {
    state->gz_filtered = 0.0f;
    state->enter_samples = 0U;
    state->high_enter_samples = 0U;

    if (state->mode == CURVE_MODE_NORMAL) {
      state->ir_enter_samples = (abs_err >= CURVE_IMU_IR_ENTER_ERROR) ?
          (uint8_t)(state->ir_enter_samples + 1U) : 0U;
      state->exit_samples = 0U;
      if (state->ir_enter_samples >= CURVE_IMU_IR_FALLBACK_SAMPLES) {
        state->mode = CURVE_MODE_SMOOTH;
        state->ir_enter_samples = 0U;
      }
    } else {
      state->exit_samples = (abs_err <= CURVE_IMU_IR_EXIT_ERROR) ?
          (uint8_t)(state->exit_samples + 1U) : 0U;
      state->ir_enter_samples = 0U;
      if (state->exit_samples >= CURVE_IMU_EXIT_SAMPLES) {
        state->mode = CURVE_MODE_NORMAL;
        state->exit_samples = 0U;
      }
    }
    return state->mode;
  }

  state->gz_filtered += CURVE_IMU_EMA_ALPHA * (gyro_z_dps - state->gz_filtered);
  float abs_gz = abs_float(state->gz_filtered);
  bool dir_agree = (line_error * state->gz_filtered) <= 0.0f;

  if (state->mode == CURVE_MODE_NORMAL) {
    bool both_bend = (abs_gz >= CURVE_IMU_ENTER_DPS) &&
                     (abs_err >= CURVE_IMU_IR_CONFIRM_ERROR) && dir_agree;
    bool abrupt_bend = (abs_err >= CURVE_IMU_IR_ENTER_ERROR) &&
                       (abs_gz >= CURVE_IMU_IR_MIN_GZ) && dir_agree;
    bool high_yaw = (abs_gz >= CURVE_IMU_HIGH_ENTER_DPS);

    state->enter_samples = both_bend ? (uint8_t)(state->enter_samples + 1U) : 0U;
    state->ir_enter_samples =
        abrupt_bend ? (uint8_t)(state->ir_enter_samples + 1U) : 0U;
    state->high_enter_samples =
        high_yaw ? (uint8_t)(state->high_enter_samples + 1U) : 0U;
    state->exit_samples = 0U;

    if ((state->enter_samples >= CURVE_IMU_ENTER_SAMPLES) ||
        (state->ir_enter_samples >= CURVE_IMU_IR_ENTER_SAMPLES) ||
        (state->high_enter_samples >= CURVE_IMU_HIGH_ENTER_SAMPLES)) {
      state->mode = CURVE_MODE_SMOOTH;
      state->enter_samples = 0U;
      state->ir_enter_samples = 0U;
      state->high_enter_samples = 0U;
    }
  } else {
    bool straight_quiet = (abs_gz <= CURVE_IMU_EXIT_DPS) &&
                          (abs_err <= CURVE_IMU_IR_EXIT_ERROR);
    state->exit_samples =
        straight_quiet ? (uint8_t)(state->exit_samples + 1U) : 0U;
    state->enter_samples = 0U;
    state->ir_enter_samples = 0U;
    state->high_enter_samples = 0U;
    if (state->exit_samples >= CURVE_IMU_EXIT_SAMPLES) {
      state->mode = CURVE_MODE_NORMAL;
      state->exit_samples = 0U;
    }
  }

  return state->mode;
}

void curve_pid_reset(curve_pid_state_t *state)
{
  state->integral = 0.0f;
  state->previous_error = 0.0f;
  state->derivative_filtered = 0.0f;
  state->base_duty_filtered = 0.0f;
  state->previous_error_valid = false;
  state->base_duty_valid = false;
}

void curve_pid_seed_base(curve_pid_state_t *state, float base_duty)
{
  curve_pid_reset(state);
  state->base_duty_filtered = curve_clamp_float(
      base_duty, CURVE_FOLLOW_MIN_WHEEL_DUTY, CURVE_MAX_DUTY);
  state->base_duty_valid = true;
}

curve_output_t curve_pid_step(curve_pid_state_t *state, float line_position,
                              float dt_s, curve_mode_t mode, float gz_filtered)
{
  const curve_profile_t *p = &curve_profiles[(mode == CURVE_MODE_SMOOTH) ? 1 : 0];
  float error = line_position - CURVE_CENTER_POSITION;
  float derivative = 0.0f;

  if (dt_s > 0.0f) {
    state->integral = curve_clamp_float(state->integral + error * dt_s,
                                        -CURVE_PID_INTEGRAL_LIMIT,
                                        CURVE_PID_INTEGRAL_LIMIT);
    if (state->previous_error_valid) {
      derivative = (error - state->previous_error) / dt_s;
    }
  }
  state->derivative_filtered +=
      p->d_filter * (derivative - state->derivative_filtered);

  float abs_error = abs_float(error);
  float pid_steering =
      (p->kp * error) +
      (p->curve_kp * error * abs_error) +
      (p->ki * state->integral) +
      (p->kd * state->derivative_filtered);

  float gyro_bias = 0.0f;
  if (mode == CURVE_MODE_SMOOTH) {
    float raw_bias = curve_clamp_float(-CURVE_IMU_FF_GAIN * gz_filtered,
                                       -CURVE_IMU_FF_LIMIT,
                                       CURVE_IMU_FF_LIMIT);
    float bias_scale = 1.0f;
    if ((error * raw_bias) < 0.0f) {
      if (abs_error >= CURVE_IMU_FF_OPPOSE_END) {
        bias_scale = 0.0f;
      } else if (abs_error > CURVE_IMU_FF_OPPOSE_START) {
        bias_scale = (CURVE_IMU_FF_OPPOSE_END - abs_error) /
                     (CURVE_IMU_FF_OPPOSE_END - CURVE_IMU_FF_OPPOSE_START);
      }
    }
    gyro_bias = raw_bias * bias_scale;
  }

  float steering = curve_clamp_float(pid_steering + gyro_bias,
                                     -p->correction_limit,
                                     p->correction_limit);
  float edge_ratio = curve_clamp_float(abs_error / CURVE_CENTER_POSITION,
                                       0.0f, 1.0f);
  float raw_base_duty = p->base_duty - (p->speed_drop * edge_ratio);

  if (!state->base_duty_valid) {
    state->base_duty_filtered = raw_base_duty;
    state->base_duty_valid = true;
  } else {
    float alpha = (raw_base_duty < state->base_duty_filtered) ?
                  CURVE_BASE_DECEL_ALPHA : CURVE_BASE_BLEND_ALPHA;
    state->base_duty_filtered +=
        alpha * (raw_base_duty - state->base_duty_filtered);
  }
  float base_duty = state->base_duty_filtered;

  state->previous_error = error;
  state->previous_error_valid = true;

  return (curve_output_t){
    .error = error,
    .base_duty = base_duty,
    .steering = steering,
    .left_target = curve_clamp_float(base_duty + steering,
                                     CURVE_FOLLOW_MIN_WHEEL_DUTY,
                                     CURVE_MAX_DUTY),
    .right_target = curve_clamp_float(base_duty - steering,
                                      CURVE_FOLLOW_MIN_WHEEL_DUTY,
                                      CURVE_MAX_DUTY)
  };
}

bool curve_encoder_trim_allowed(curve_mode_t mode, float line_error)
{
  return (mode == CURVE_MODE_NORMAL) &&
         (abs_float(line_error) <= CURVE_ENCODER_TRIM_MAX_ERROR);
}

void curve_encoder_trim_reset(curve_encoder_state_t *state, float *correction)
{
  state->integral = 0.0f;
  state->previous_error = 0.0f;
  if (correction != 0) *correction = 0.0f;
}

void curve_encoder_trim_update(curve_encoder_state_t *state,
                               float *correction, curve_mode_t mode,
                               float line_error, float target_duty,
                               float base_duty, float target_rpm,
                               float feedback_rpm, float dt_s,
                               float kp, float ki, float kd,
                               float output_limit)
{
  if (!curve_encoder_trim_allowed(mode, line_error)) {
    curve_encoder_trim_reset(state, correction);
    return;
  }

  if ((dt_s <= 0.0f) || (dt_s > 0.2f)) dt_s = 0.01f;

  float target = (base_duty > 0.0f) ? (target_rpm * target_duty / base_duty) : 0.0f;
  float error = target - feedback_rpm;
  state->integral = curve_clamp_float(state->integral + error * dt_s,
                                      -CURVE_ENCODER_INTEGRAL_LIMIT,
                                      CURVE_ENCODER_INTEGRAL_LIMIT);
  float derivative = (error - state->previous_error) / dt_s;
  state->previous_error = error;

  *correction = curve_clamp_float((kp * error) +
                                  (ki * state->integral) +
                                  (kd * derivative),
                                  -output_limit, output_limit);
}
