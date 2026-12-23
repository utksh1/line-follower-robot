#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "remote_control.h"

static int failures = 0;

static bool near(float actual, float expected)
{
  return fabsf(actual - expected) < 0.01f;
}

static void check(const char *name, bool condition)
{
  if (condition) {
    printf("ok   %s\n", name);
  } else {
    printf("FAIL %s\n", name);
    failures++;
  }
}

int main(void)
{
  remote_control_state_t rc;
  remote_control_init(&rc);
  check("init defaults to AUTO mode at full speed",
        (rc.drive_mode == REMOTE_DRIVE_AUTO) &&
        (rc.profile_override == REMOTE_PROFILE_AUTO) &&
        near(rc.speed_scale, 1.0f) &&
        near(rc.manual_left, 0.0f) &&
        near(rc.manual_right, 0.0f) &&
        !rc.calibrate_requested && !rc.manual_timed_out);

  check("J forward enters MANUAL with equal wheel duty",
        remote_control_handle_line(&rc, "J,60,0\n", 100U) &&
        (rc.drive_mode == REMOTE_DRIVE_MANUAL) &&
        near(rc.manual_left, 60.0f) && near(rc.manual_right, 60.0f));

  check("J left turn lowers left and raises right",
        remote_control_handle_line(&rc, "J,50,-30\r\n", 200U) &&
        near(rc.manual_left, 20.0f) && near(rc.manual_right, 80.0f));

  check("J pure right turn pivots clockwise",
        remote_control_handle_line(&rc, "J,0,80", 300U) &&
        near(rc.manual_left, 80.0f) && near(rc.manual_right, -80.0f));

  check("J saturates differential mix within [-100, 100]",
        remote_control_handle_line(&rc, "J,80,60", 400U) &&
        near(rc.manual_left, 100.0f) && near(rc.manual_right, 20.0f));

  remote_control_tick(&rc, 400U + REMOTE_MANUAL_TIMEOUT_MS - 1U);
  check("watchdog keeps manual output before timeout",
        !rc.manual_timed_out && near(rc.manual_left, 100.0f));

  remote_control_tick(&rc, 400U + REMOTE_MANUAL_TIMEOUT_MS);
  check("watchdog zeros manual motors at timeout",
        rc.manual_timed_out && (rc.drive_mode == REMOTE_DRIVE_MANUAL) &&
        near(rc.manual_left, 0.0f) && near(rc.manual_right, 0.0f));

  check("W command sets direct wheel duties",
        remote_control_handle_line(&rc, "W,-40,65", 950U) &&
        !rc.manual_timed_out &&
        near(rc.manual_left, -40.0f) && near(rc.manual_right, 65.0f));

  check("V scales subsequent joystick commands and clamps bounds",
        remote_control_handle_line(&rc, "V,50", 960U) &&
        near(rc.speed_scale, 0.5f) &&
        remote_control_handle_line(&rc, "J,80,0", 970U) &&
        near(rc.manual_left, 40.0f) && near(rc.manual_right, 40.0f) &&
        remote_control_handle_line(&rc, "V,5", 980U) &&
        near(rc.speed_scale, 0.2f) &&
        remote_control_handle_line(&rc, "V,200", 990U) &&
        near(rc.speed_scale, 1.0f));

  check("profile override commands force or release curve mode",
        remote_control_handle_line(&rc, "P,N", 1000U) &&
        (remote_effective_curve_mode(&rc, CURVE_MODE_SMOOTH) == CURVE_MODE_NORMAL) &&
        remote_control_handle_line(&rc, "P,S", 1010U) &&
        (remote_effective_curve_mode(&rc, CURVE_MODE_NORMAL) == CURVE_MODE_SMOOTH) &&
        remote_control_handle_line(&rc, "P,A", 1020U) &&
        (remote_effective_curve_mode(&rc, CURVE_MODE_SMOOTH) == CURVE_MODE_SMOOTH));

  check("STOP and ! switch to STOP and zero motors",
        remote_control_handle_line(&rc, "STOP", 1030U) &&
        (rc.drive_mode == REMOTE_DRIVE_STOP) &&
        near(rc.manual_left, 0.0f) && near(rc.manual_right, 0.0f) &&
        remote_control_handle_line(&rc, "J,40,0", 1040U) &&
        remote_control_handle_line(&rc, "!", 1050U) &&
        (rc.drive_mode == REMOTE_DRIVE_STOP) &&
        near(rc.manual_left, 0.0f) && near(rc.manual_right, 0.0f));

  check("AUTO returns drive mode to line following",
        remote_control_handle_line(&rc, "AUTO", 1060U) &&
        (rc.drive_mode == REMOTE_DRIVE_AUTO));

  check("CAL flags IMU recalibration request",
        remote_control_handle_line(&rc, " CAL \r\n", 1070U) &&
        rc.calibrate_requested);

  check("malformed lines fail without corrupting state",
        !remote_control_handle_line(&rc, "", 1080U) &&
        !remote_control_handle_line(&rc, "UNKNOWN,1,2", 1090U) &&
        !remote_control_handle_line(&rc, "J,abc,10", 1100U) &&
        !remote_control_handle_line(&rc, "J,50", 1110U) &&
        (rc.drive_mode == REMOTE_DRIVE_AUTO) &&
        near(rc.speed_scale, 1.0f));

  printf("%d failure(s)\n", failures);
  return (failures == 0) ? 0 : 1;
}
