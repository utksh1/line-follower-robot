#include "remote_control.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static const char *skip_ws(const char *p)
{
  while ((*p != '\0') && ((*p == ' ') || (*p == '\t') || (*p == '\r') || (*p == '\n'))) {
    p++;
  }
  return p;
}

static bool parse_float_arg(const char *p, float *out, const char **next)
{
  p = skip_ws(p);
  if (*p == ',') {
    p = skip_ws(p + 1);
  }
  if (*p == '\0') {
    return false;
  }
  char *end = NULL;
  float val = strtof(p, &end);
  if ((end == p) || !isfinite(val)) {
    return false;
  }
  *out = val;
  *next = end;
  return true;
}

static bool at_end(const char *p)
{
  return *skip_ws(p) == '\0';
}

static bool cmd_equals(const char *trimmed, const char *word)
{
  size_t len = strlen(word);
  for (size_t i = 0U; i < len; i++) {
    if (toupper((unsigned char)trimmed[i]) != (unsigned char)word[i]) {
      return false;
    }
  }
  return at_end(trimmed + len);
}

void remote_control_init(remote_control_state_t *state)
{
  state->drive_mode = REMOTE_DRIVE_AUTO;
  state->profile_override = REMOTE_PROFILE_AUTO;
  state->speed_scale = REMOTE_MAX_SPEED_SCALE;
  state->manual_left = 0.0f;
  state->manual_right = 0.0f;
  state->last_cmd_ms = 0U;
  state->calibrate_requested = false;
  state->manual_timed_out = false;
}

bool remote_control_handle_line(remote_control_state_t *state, const char *line,
                                uint32_t now_ms)
{
  if ((state == NULL) || (line == NULL)) {
    return false;
  }

  const char *p = skip_ws(line);
  if (*p == '\0') {
    return false;
  }

  if ((*p == '!') && at_end(p + 1)) {
    state->drive_mode = REMOTE_DRIVE_STOP;
    state->manual_left = 0.0f;
    state->manual_right = 0.0f;
    state->manual_timed_out = false;
    return true;
  }

  if (cmd_equals(p, "STOP")) {
    state->drive_mode = REMOTE_DRIVE_STOP;
    state->manual_left = 0.0f;
    state->manual_right = 0.0f;
    state->manual_timed_out = false;
    return true;
  }

  if (cmd_equals(p, "AUTO")) {
    state->drive_mode = REMOTE_DRIVE_AUTO;
    state->manual_left = 0.0f;
    state->manual_right = 0.0f;
    state->manual_timed_out = false;
    return true;
  }

  if (cmd_equals(p, "CAL")) {
    state->calibrate_requested = true;
    return true;
  }

  char tag = (char)toupper((unsigned char)*p);
  const char *rest = p + 1;

  if ((tag == 'J') || (tag == 'W')) {
    float a = 0.0f;
    float b = 0.0f;
    const char *after_a = NULL;
    const char *after_b = NULL;
    if (!parse_float_arg(rest, &a, &after_a) ||
        !parse_float_arg(after_a, &b, &after_b) ||
        !at_end(after_b)) {
      return false;
    }

    float raw_left = (tag == 'J') ? (a + b) : a;
    float raw_right = (tag == 'J') ? (a - b) : b;
    state->drive_mode = REMOTE_DRIVE_MANUAL;
    state->manual_left =
        curve_clamp_float(raw_left, -CURVE_MAX_DUTY, CURVE_MAX_DUTY) *
        state->speed_scale;
    state->manual_right =
        curve_clamp_float(raw_right, -CURVE_MAX_DUTY, CURVE_MAX_DUTY) *
        state->speed_scale;
    state->last_cmd_ms = now_ms;
    state->manual_timed_out = false;
    return true;
  }

  if (tag == 'V') {
    float pct = 0.0f;
    const char *after = NULL;
    if (!parse_float_arg(rest, &pct, &after) || !at_end(after)) {
      return false;
    }
    state->speed_scale = curve_clamp_float(
        pct / 100.0f, REMOTE_MIN_SPEED_SCALE, REMOTE_MAX_SPEED_SCALE);
    return true;
  }

  if (tag == 'P') {
    const char *arg = skip_ws(rest);
    if (*arg == ',') {
      arg = skip_ws(arg + 1);
    }
    char sub = (char)toupper((unsigned char)*arg);
    if (!at_end(arg + 1)) {
      return false;
    }
    if (sub == 'A') {
      state->profile_override = REMOTE_PROFILE_AUTO;
      return true;
    }
    if (sub == 'N') {
      state->profile_override = REMOTE_PROFILE_NORMAL;
      return true;
    }
    if (sub == 'S') {
      state->profile_override = REMOTE_PROFILE_SMOOTH;
      return true;
    }
    return false;
  }

  return false;
}

void remote_control_tick(remote_control_state_t *state, uint32_t now_ms)
{
  if ((state == NULL) || (state->drive_mode != REMOTE_DRIVE_MANUAL)) {
    return;
  }
  if ((uint32_t)(now_ms - state->last_cmd_ms) >= REMOTE_MANUAL_TIMEOUT_MS) {
    state->manual_left = 0.0f;
    state->manual_right = 0.0f;
    state->manual_timed_out = true;
  }
}

curve_mode_t remote_effective_curve_mode(const remote_control_state_t *state,
                                         curve_mode_t classifier_mode)
{
  if (state == NULL) {
    return classifier_mode;
  }
  if (state->profile_override == REMOTE_PROFILE_NORMAL) {
    return CURVE_MODE_NORMAL;
  }
  if (state->profile_override == REMOTE_PROFILE_SMOOTH) {
    return CURVE_MODE_SMOOTH;
  }
  return classifier_mode;
}
