#ifndef CURVE_CONTROL_H_
#define CURVE_CONTROL_H_

#include <stdbool.h>
#include <stdint.h>

/* Shared limits & encoder-trim rules (zero HAL dependencies). */
#define CURVE_BASE_DUTY                 85.0f
#define CURVE_MAX_DUTY                  100.0f
#define CURVE_PID_INTEGRAL_LIMIT        10.0f
#define CURVE_ENCODER_TRIM_MAX_ERROR    1.0f
#define CURVE_ENCODER_INTEGRAL_LIMIT    1000.0f

/* Normal mode (straights): higher speed and calm D-term to prevent wobble. */
#define CURVE_NORMAL_BASE_DUTY          88.0f
#define CURVE_NORMAL_SPEED_DROP         10.0f
#define CURVE_NORMAL_CORRECTION_LIMIT   22.0f
#define CURVE_NORMAL_KP                 3.5f
#define CURVE_NORMAL_CURVE_KP           1.0f
#define CURVE_NORMAL_KI                 0.04f
#define CURVE_NORMAL_KD                 0.60f
#define CURVE_NORMAL_D_FILTER           0.10f

/* Smooth mode (curves): lower holding speed + full curve-carving authority. */
#define CURVE_SMOOTH_BASE_DUTY          70.0f
#define CURVE_SMOOTH_SPEED_DROP         12.0f
#define CURVE_SMOOTH_CORRECTION_LIMIT   45.0f
#define CURVE_SMOOTH_KP                 5.0f
#define CURVE_SMOOTH_CURVE_KP           2.5f
#define CURVE_SMOOTH_KI                 0.04f
#define CURVE_SMOOTH_KD                 1.20f
#define CURVE_SMOOTH_D_FILTER           0.25f

/* 10 ms EMA filter + hysteresis thresholds for Normal <-> Smooth switching. */
#define CURVE_IMU_EMA_ALPHA             0.18f
#define CURVE_IMU_ENTER_DPS             25.0f
#define CURVE_IMU_EXIT_DPS              15.0f
#define CURVE_IMU_ENTER_SAMPLES         3U
#define CURVE_IMU_EXIT_SAMPLES          15U
#define CURVE_IMU_IR_ENTER_ERROR        1.5f

/* Signed Gz curve hold in Smooth mode (left turn: Gz > 0 -> L < R). */
#define CURVE_IMU_FF_GAIN               0.07f
#define CURVE_IMU_FF_LIMIT              8.0f
#define CURVE_IMU_FF_OPPOSE_ERROR       0.5f

typedef enum {
  CURVE_MODE_NORMAL = 0,
  CURVE_MODE_SMOOTH
} curve_mode_t;

typedef struct {
  curve_mode_t mode;
  float gz_filtered;
  uint8_t enter_samples;
  uint8_t exit_samples;
} curve_mode_state_t;

typedef struct {
  float integral;
  float previous_error;
  float derivative_filtered;
  bool previous_error_valid;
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
bool curve_line_position(const uint8_t sensors[8], float *position);
void curve_mode_reset(curve_mode_state_t *state);
curve_mode_t curve_mode_update(curve_mode_state_t *state, bool enabled,
                               float line_error, float gyro_z_dps);
void curve_pid_reset(curve_pid_state_t *state);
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
