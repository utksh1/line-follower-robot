#ifndef REMOTE_CONTROL_H_
#define REMOTE_CONTROL_H_

#include <stdbool.h>
#include <stdint.h>

#include "curve_control.h"

/* Stop manual motors if joystick heartbeat stops for this duration. */
#define REMOTE_MANUAL_TIMEOUT_MS    500U
#define REMOTE_MIN_SPEED_SCALE      0.20f
#define REMOTE_MAX_SPEED_SCALE      1.00f

typedef enum {
  REMOTE_DRIVE_AUTO = 0,
  REMOTE_DRIVE_MANUAL,
  REMOTE_DRIVE_STOP
} remote_drive_mode_t;

typedef enum {
  REMOTE_PROFILE_AUTO = 0,
  REMOTE_PROFILE_NORMAL,
  REMOTE_PROFILE_SMOOTH
} remote_profile_override_t;

typedef struct {
  remote_drive_mode_t drive_mode;
  remote_profile_override_t profile_override;
  float speed_scale;
  float manual_left;
  float manual_right;
  uint32_t last_cmd_ms;
  bool calibrate_requested;
  bool manual_timed_out;
} remote_control_state_t;

void remote_control_init(remote_control_state_t *state);
bool remote_control_handle_line(remote_control_state_t *state, const char *line,
                                uint32_t now_ms);
void remote_control_tick(remote_control_state_t *state, uint32_t now_ms);
curve_mode_t remote_effective_curve_mode(const remote_control_state_t *state,
                                         curve_mode_t classifier_mode);

#endif /* REMOTE_CONTROL_H_ */
