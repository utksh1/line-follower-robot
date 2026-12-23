#ifndef CURVE_CONTROL_H_
#define CURVE_CONTROL_H_

#include <stdbool.h>
#include <stdint.h>

/* Shared limits & encoder-trim rules (zero HAL dependencies). */
#define CURVE_BASE_DUTY                 85.0f
#define CURVE_MAX_DUTY                  100.0f
#define CURVE_FOLLOW_MIN_WHEEL_DUTY     50.0f
#define CURVE_START_KICK_DUTY           78.0f
#define CURVE_CORNER_KICK_DUTY          86.0f
#define CURVE_AUTO_SLEW_STEP            6.0f
#define CURVE_EDGE_SLEW_STEP            8.0f
#define CURVE_CORNER_SLEW_STEP          14.0f
#define CURVE_MANUAL_SLEW_STEP          5.0f
#define CURVE_PID_INTEGRAL_LIMIT        10.0f
#define CURVE_BASE_BLEND_ALPHA          0.14f
#define CURVE_BASE_DECEL_ALPHA          0.28f
#define CURVE_ENCODER_TRIM_MAX_ERROR    1.0f
#define CURVE_ENCODER_INTEGRAL_LIMIT    1000.0f

/* Normal mode (straights): high speed >= 80% floor, crisp light-turn response. */
#define CURVE_NORMAL_BASE_DUTY          88.0f
#define CURVE_NORMAL_SPEED_DROP         9.0f
#define CURVE_NORMAL_CORRECTION_LIMIT   28.0f
#define CURVE_NORMAL_KP                 4.2f
#define CURVE_NORMAL_CURVE_KP           1.8f
#define CURVE_NORMAL_KI                 0.04f
#define CURVE_NORMAL_KD                 0.65f
#define CURVE_NORMAL_D_FILTER           0.10f

/* Smooth mode (curves): slows on steep 45° bends so the outer side stays inside. */
#define CURVE_SMOOTH_BASE_DUTY          80.0f
#define CURVE_SMOOTH_SPEED_DROP         16.0f
#define CURVE_SMOOTH_CORRECTION_LIMIT   31.0f
#define CURVE_SMOOTH_KP                 4.5f
#define CURVE_SMOOTH_CURVE_KP           1.8f
#define CURVE_SMOOTH_KI                 0.04f
#define CURVE_SMOOTH_KD                 0.95f
#define CURVE_SMOOTH_D_FILTER           0.14f

/* 10 ms EMA filter + IR-IMU fused hysteresis for Normal <-> Smooth switching. */
#define CURVE_IMU_EMA_ALPHA             0.18f
#define CURVE_IMU_ENTER_DPS             20.0f
#define CURVE_IMU_EXIT_DPS              15.0f
#define CURVE_IMU_IR_CONFIRM_ERROR      0.5f
#define CURVE_IMU_IR_ENTER_ERROR        1.5f
#define CURVE_IMU_IR_MIN_GZ             3.0f
#define CURVE_IMU_IR_EXIT_ERROR         0.5f
#define CURVE_IMU_HIGH_ENTER_DPS        44.0f
#define CURVE_IMU_ENTER_SAMPLES         3U
#define CURVE_IMU_IR_ENTER_SAMPLES      2U
#define CURVE_IMU_IR_FALLBACK_SAMPLES   3U
#define CURVE_IMU_HIGH_ENTER_SAMPLES    7U
#define CURVE_IMU_EXIT_SAMPLES          25U

/* Gentle signed Gz curve hold in Smooth mode with smooth oppose taper. */
#define CURVE_IMU_FF_GAIN               0.04f
#define CURVE_IMU_FF_LIMIT              4.5f
#define CURVE_IMU_FF_OPPOSE_START       0.2f
#define CURVE_IMU_FF_OPPOSE_END         0.6f

typedef enum {
  CURVE_MODE_NORMAL = 0,
  CURVE_MODE_SMOOTH
} curve_mode_t;

typedef struct {
  curve_mode_t mode;
  float gz_filtered;
  uint8_t enter_samples;
  uint8_t ir_enter_samples;
  uint8_t high_enter_samples;
  uint8_t exit_samples;
} curve_mode_state_t;

typedef struct {
  float integral;
  float previous_error;
  float derivative_filtered;
  float base_duty_filtered;
  bool previous_error_valid;
  bool base_duty_valid;
} curve_pid_state_t;

typedef struct {
  float integral;
  float previous_error;
} curve_encoder_state_t;

typedef struct {
  float error;
  float base_duty;
  float steering;
  float left_target;
  float right_target;
} curve_output_t;

float curve_clamp_float(float value, float minimum, float maximum);
float curve_slew_duty(float current, float target, float max_step,
                      float kick_floor);
float curve_follow_slew_step(float line_error);
bool curve_line_position(const uint8_t sensors[8], float *position);
void curve_mode_reset(curve_mode_state_t *state);
curve_mode_t curve_mode_update(curve_mode_state_t *state, bool enabled,
                               bool imu_valid, float line_error,
                               float gyro_z_dps);
void curve_pid_reset(curve_pid_state_t *state);
void curve_pid_seed_base(curve_pid_state_t *state, float base_duty);
curve_output_t curve_pid_step(curve_pid_state_t *state, float line_position,
                              float dt_s, curve_mode_t mode, float gz_filtered);
bool curve_encoder_trim_allowed(curve_mode_t mode, float line_error);
void curve_encoder_trim_reset(curve_encoder_state_t *state, float *correction);
void curve_encoder_trim_update(curve_encoder_state_t *state,
                               float *correction, curve_mode_t mode,
                               float line_error, float target_duty,
                               float base_duty, float target_rpm,
                               float feedback_rpm, float dt_s,
                               float kp, float ki, float kd,
                               float output_limit);

#endif /* CURVE_CONTROL_H_ */
