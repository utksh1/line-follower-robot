/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "curve_control.h"
#include "debug_uart.h"
#include "junction.h"
#include "remote_control.h"

#include <stdbool.h>
#include <stdint.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define LEFT_ENCODER_COUNTS_PER_REV   42.7f
#define RIGHT_ENCODER_COUNTS_PER_REV  40.2f

#define ENCODER_TARGET_RPM            120.0f
#define ENCODER_PID_KP                0.020f
#define ENCODER_PID_KI                0.010f
#define ENCODER_PID_KD                0.000f
#define ENCODER_PID_LIMIT              35.0f

#define CONTROL_PERIOD_MS              10U
#define ENCODER_SAMPLE_PERIOD_MS      100U
#define TELEMETRY_PERIOD_MS            50U

#define SENSOR_ACTIVE_LOW              0U

#define MPU6050_ADDR                    (0x68U << 1)
#define MPU6050_REG_SMPLRT_DIV         0x19U
#define MPU6050_REG_CONFIG             0x1AU
#define MPU6050_REG_GYRO_CONFIG        0x1BU
#define MPU6050_REG_PWR_MGMT_1         0x6BU
#define MPU6050_REG_WHO_AM_I           0x75U
#define MPU6050_REG_GYRO_ZOUT_H        0x47U
#define MPU6050_GYRO_SENSITIVITY       131.0f
#define IMU_UPDATE_PERIOD_MS            10U
#define IMU_BIAS_SAMPLES                200U

/* 90-degree corner / T-junction: outside wheel forward, inside wheel reverse. */
#define TURN_DUTY                     86.0f
#define TURN_REVERSE_DUTY             96.0f

/* Rolling-arc recovery when the line slips off the outer edge. */
#define RECOVERY_OUTSIDE_DUTY         86.0f
#define RECOVERY_INSIDE_DUTY          50.0f

/* Keep driving this long through a mixed sensor pattern before stopping. */
#define MIXED_PATTERN_HOLD_MS         80U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

UART_HandleTypeDef hlpuart1;
UART_HandleTypeDef huart1;
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

static volatile uint32_t left_encoder_count = 0U;
static volatile uint32_t right_encoder_count = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void read_ir_sensors(uint8_t sensors[8]);
static float sample_dt_seconds(uint32_t now, uint32_t *last_ms);
static void set_motor_duty(float left, float right);
static HAL_StatusTypeDef mpu6050_write(uint8_t reg, uint8_t value);
static HAL_StatusTypeDef mpu6050_read(uint8_t reg, uint8_t *data, uint16_t length);
static bool mpu6050_init_mode(bool wait_wake);
static bool mpu6050_init(void);
static bool mpu6050_calibrate(float *gyro_z_bias);
static bool mpu6050_read_z(float *gyro_z_dps, float *angular_accel_z_dps2,
                           float gyro_z_bias, uint32_t now_ms);
static bool any_black(const uint8_t sensors[8]);
static void set_wheel_direction(GPIO_TypeDef *forward_port, uint16_t forward_pin,
                                GPIO_TypeDef *reverse_port, uint16_t reverse_pin,
                                float duty);
static void telemetry_task(const uint8_t sensors[8], junction_state_t junction,
                           bool line_valid, curve_mode_t mode,
                           float position, float error, float left_feedback,
                           float right_feedback, float left_duty,
                           float right_duty, uint32_t left_count,
                           uint32_t right_count, bool imu_ready,
                           float gyro_z_dps, float gz_filtered,
                           float angular_accel_z_dps2,
                           const remote_control_state_t *remote);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_LPUART1_UART_Init();
  MX_USART1_UART_Init();
  debug_uart_rx_init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  set_motor_duty(0.0f, 0.0f);
  debug_uart_printf("Line follower with encoder PID starting.\r\n");
  debug_uart_printf("S1=left, S8=right; black-active=%u\r\n",
                    SENSOR_ACTIVE_LOW ? 1U : 0U);

  float gyro_z_bias = 0.0f;
  bool imu_ready = mpu6050_init();
  if (imu_ready && mpu6050_calibrate(&gyro_z_bias)) {
    debug_uart_printf("MPU6050 ready; gyro Z bias=%.2f dps\r\n", gyro_z_bias);
  } else {
    imu_ready = false;
    debug_uart_printf("MPU6050 not ready; Z telemetry disabled\r\n");
  }

  remote_control_state_t remote;
  remote_control_init(&remote);

  /* USER CODE END 2 */

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    static uint32_t last_control_ms = 0U;
    static uint32_t last_telemetry_ms = 0U;
    static uint32_t last_encoder_ms = 0U;
    static uint32_t previous_left_count = 0U;
    static uint32_t previous_right_count = 0U;
    static uint32_t left_pid_ms = 0U;
    static uint32_t right_pid_ms = 0U;
    static curve_encoder_state_t left_enc = {0};
    static curve_encoder_state_t right_enc = {0};
    static curve_pid_state_t line_pid = {0};
    static curve_mode_state_t curve_mode = {0};
    static float line_position = 3.5f;
    static float line_error = 0.0f;
    static float left_feedback = 0.0f;
    static float right_feedback = 0.0f;
    static float left_encoder_correction = 0.0f;
    static float right_encoder_correction = 0.0f;
    static float left_duty = 0.0f;
    static float right_duty = 0.0f;
    /* Start stopped: motors stay off until a line is under the sensors. */
    static junction_t junction = {.state = JUNCTION_STOPPED};
    static uint32_t last_drive_ms = 0U;
    static uint32_t last_imu_ms = 0U;
    static uint32_t last_imu_retry_ms = 0U;
    static uint8_t imu_fail_count = 0U;
    static float gyro_z_dps = 0.0f;
    static float angular_accel_z_dps2 = 0.0f;
    uint8_t sensors[8] = {0U};
    uint32_t now = HAL_GetTick();

    char cmd_line[64];
    while (debug_uart_read_line(cmd_line, sizeof(cmd_line))) {
      remote_control_handle_line(&remote, cmd_line, now);
      if (remote.drive_mode == REMOTE_DRIVE_STOP) {
        left_duty = 0.0f;
        right_duty = 0.0f;
        set_motor_duty(0.0f, 0.0f);
      }
    }

    if (remote.calibrate_requested) {
      remote.calibrate_requested = false;
      if ((remote.drive_mode == REMOTE_DRIVE_STOP) ||
          (junction.state == JUNCTION_STOPPED)) {
        set_motor_duty(0.0f, 0.0f);
        curve_mode_reset(&curve_mode);
        if (mpu6050_init() && mpu6050_calibrate(&gyro_z_bias)) {
          imu_ready = true;
          debug_uart_printf("MPU6050 ready; gyro Z bias=%.2f dps\r\n", gyro_z_bias);
        } else {
          imu_ready = false;
          debug_uart_printf("MPU6050 not ready; Z telemetry disabled\r\n");
        }
      }
    }

    if ((uint32_t)(now - last_control_ms) >= CONTROL_PERIOD_MS) {
      last_control_ms = now;
      read_ir_sensors(sensors);

      if (imu_ready && ((uint32_t)(now - last_imu_ms) >= IMU_UPDATE_PERIOD_MS)) {
        last_imu_ms = now;
        if (mpu6050_read_z(&gyro_z_dps, &angular_accel_z_dps2,
                           gyro_z_bias, now)) {
          imu_fail_count = 0U;
        } else {
          imu_fail_count++;
          if (imu_fail_count >= 5U) {
            imu_ready = false;
            imu_fail_count = 0U;
            last_imu_retry_ms = now;
            gyro_z_dps = 0.0f;
            angular_accel_z_dps2 = 0.0f;
          }
        }
      } else if (!imu_ready && ((uint32_t)(now - last_imu_retry_ms) >= 500U)) {
        last_imu_retry_ms = now;
        HAL_I2C_DeInit(&hi2c1);
        MX_I2C1_Init();
        if (mpu6050_init_mode(false)) {
          imu_ready = true;
          imu_fail_count = 0U;
          last_imu_ms = now;
        }
      }

      bool line_valid = curve_line_position(sensors, &line_position);
      remote_control_tick(&remote, now);
      curve_mode_t active_mode = CURVE_MODE_NORMAL;

      if (remote.drive_mode != REMOTE_DRIVE_AUTO) {
        junction = (junction_t){.state = JUNCTION_STOPPED};
        curve_encoder_trim_reset(&left_enc, &left_encoder_correction);
        curve_encoder_trim_reset(&right_enc, &right_encoder_correction);
        curve_pid_reset(&line_pid);
        curve_mode_reset(&curve_mode);
        line_error = line_valid ? (line_position - 3.5f) : 0.0f;

        uint32_t encoder_elapsed_ms = now - last_encoder_ms;
        if (encoder_elapsed_ms >= ENCODER_SAMPLE_PERIOD_MS) {
          uint32_t current_left_count = left_encoder_count;
          uint32_t current_right_count = right_encoder_count;
          uint32_t left_delta = current_left_count - previous_left_count;
          uint32_t right_delta = current_right_count - previous_right_count;
          previous_left_count = current_left_count;
          previous_right_count = current_right_count;
          last_encoder_ms = now;

          left_feedback = ((float)left_delta * 60000.0f) /
                          (LEFT_ENCODER_COUNTS_PER_REV *
                           (float)encoder_elapsed_ms);
          right_feedback = ((float)right_delta * 60000.0f) /
                           (RIGHT_ENCODER_COUNTS_PER_REV *
                            (float)encoder_elapsed_ms);
        }

        if (remote.drive_mode == REMOTE_DRIVE_MANUAL) {
          float desired_left = curve_clamp_float(remote.manual_left,
                                                 -CURVE_MAX_DUTY, CURVE_MAX_DUTY);
          float desired_right = curve_clamp_float(remote.manual_right,
                                                  -CURVE_MAX_DUTY, CURVE_MAX_DUTY);
          left_duty = curve_slew_duty(left_duty, desired_left,
                                      CURVE_MANUAL_SLEW_STEP,
                                      CURVE_START_KICK_DUTY);
          right_duty = curve_slew_duty(right_duty, desired_right,
                                       CURVE_MANUAL_SLEW_STEP,
                                       CURVE_START_KICK_DUTY);
        } else {
          left_duty = 0.0f;
          right_duty = 0.0f;
        }
        set_motor_duty(left_duty, right_duty);
      } else {
        junction = junction_step(junction, sensors, now,
                                 (left_encoder_count + right_encoder_count) / 2U);

        bool soft_recovery =
            ((junction.state == JUNCTION_TURN_LEFT) ||
             (junction.state == JUNCTION_TURN_RIGHT)) &&
            (junction.turn_min_counts == 0U);
        bool corner_pivot =
            ((junction.state == JUNCTION_TURN_LEFT) ||
             (junction.state == JUNCTION_TURN_RIGHT)) &&
            (junction.turn_min_counts > 0U);
        bool mode_enabled =
            !corner_pivot && (junction.state != JUNCTION_STOPPED);
        float mode_error = line_valid ? (line_position - 3.5f) :
            (soft_recovery ?
                ((junction.state == JUNCTION_TURN_LEFT) ?
                    -CURVE_IMU_IR_ENTER_ERROR : CURVE_IMU_IR_ENTER_ERROR) :
                0.0f);
        curve_mode_t classifier_mode = curve_mode_update(&curve_mode, mode_enabled,
                                                         imu_ready, mode_error,
                                                         gyro_z_dps);
        active_mode = remote_effective_curve_mode(&remote, classifier_mode);

        /* While confirming a single half-black arm on a valid line, keep carving
         * smoothly so ~60-degree bends do not pause straight before turning. */
        bool single_arm_curve = (junction.state == JUNCTION_CROSSING) &&
            ((junction.left_samples == 0U) || (junction.right_samples == 0U)) &&
            line_valid;

        bool pending_edge_recovery =
            (junction.state == JUNCTION_FOLLOW) &&
            (junction.lost_samples > 0U) &&
            (junction.lost_samples < JUNCTION_LOST_SAMPLES) &&
            (junction.last_side != JUNCTION_SIDE_NONE) &&
            ((uint32_t)(now - junction.last_side_ms) <= JUNCTION_SIDE_MEMORY_MS);

        if (((junction.state == JUNCTION_CROSSING) && !single_arm_curve) ||
            (junction.state == JUNCTION_TURN_LEFT) ||
            (junction.state == JUNCTION_TURN_RIGHT)) {
          if (junction.state == JUNCTION_CROSSING) {
            /* Straight on, keeping the last encoder trim for each wheel. */
            float desired_left = curve_clamp_float(
                (CURVE_BASE_DUTY + left_encoder_correction) * remote.speed_scale,
                0.0f, CURVE_MAX_DUTY);
            float desired_right = curve_clamp_float(
                (CURVE_BASE_DUTY + right_encoder_correction) * remote.speed_scale,
                0.0f, CURVE_MAX_DUTY);
            left_duty = curve_slew_duty(left_duty, desired_left,
                                        CURVE_AUTO_SLEW_STEP,
                                        CURVE_START_KICK_DUTY);
            right_duty = curve_slew_duty(right_duty, desired_right,
                                         CURVE_AUTO_SLEW_STEP,
                                         CURVE_START_KICK_DUTY);
            set_motor_duty(left_duty, right_duty);
          } else {
            bool turning_left = junction.state == JUNCTION_TURN_LEFT;
            bool corner = junction.turn_min_counts > 0U;
            float outside = (corner ? TURN_DUTY : RECOVERY_OUTSIDE_DUTY) *
                            remote.speed_scale;
            float inside = (corner ? -TURN_REVERSE_DUTY : RECOVERY_INSIDE_DUTY) *
                           remote.speed_scale;
            float desired_left = turning_left ? inside : outside;
            float desired_right = turning_left ? outside : inside;
            if (corner) {
              left_duty = curve_slew_duty(left_duty, desired_left,
                                          CURVE_CORNER_SLEW_STEP,
                                          CURVE_CORNER_KICK_DUTY);
              right_duty = curve_slew_duty(right_duty, desired_right,
                                           CURVE_CORNER_SLEW_STEP,
                                           CURVE_CORNER_KICK_DUTY);
            } else {
              left_duty = curve_slew_duty(left_duty, desired_left,
                                          CURVE_AUTO_SLEW_STEP,
                                          CURVE_START_KICK_DUTY);
              right_duty = curve_slew_duty(right_duty, desired_right,
                                           CURVE_AUTO_SLEW_STEP,
                                           CURVE_START_KICK_DUTY);
            }
            set_motor_duty(left_duty, right_duty);
          }
          last_drive_ms = now;

          /* Line PID and speed sampling hand off cleanly after corner/recovery. */
          line_error = 0.0f;
          float avg_duty = (left_duty + right_duty) * 0.5f;
          if (corner_pivot || (avg_duty < CURVE_FOLLOW_MIN_WHEEL_DUTY)) {
            curve_pid_reset(&line_pid);
          } else {
            curve_pid_seed_base(&line_pid, avg_duty);
          }
          previous_left_count = left_encoder_count;
          previous_right_count = right_encoder_count;
          last_encoder_ms = now;
        } else if (!line_valid && (junction.state == JUNCTION_FOLLOW) &&
                   (pending_edge_recovery ||
                    (any_black(sensors) &&
                     ((uint32_t)(now - last_drive_ms) < MIXED_PATTERN_HOLD_MS)))) {
          /* Part of a bar seen at an angle or 1-sample white edge slip:
           * keep the last drive for a moment instead of braking to zero. */
          line_pid.previous_error_valid = false;
        } else if (!line_valid || (junction.state == JUNCTION_STOPPED)) {
          /* Lost or ambiguous line: stop instead of driving blindly. */
          line_error = 0.0f;
          left_duty = 0.0f;
          right_duty = 0.0f;
          curve_encoder_trim_reset(&left_enc, &left_encoder_correction);
          curve_encoder_trim_reset(&right_enc, &right_encoder_correction);
          curve_pid_reset(&line_pid);
          set_motor_duty(0.0f, 0.0f);
        } else {
          last_drive_ms = now;
          curve_output_t curve = curve_pid_step(
              &line_pid, line_position, (float)CONTROL_PERIOD_MS / 1000.0f,
              active_mode, curve_mode.gz_filtered);
          line_error = curve.error;

          float left_target = curve.left_target;
          float right_target = curve.right_target;

          if (!curve_encoder_trim_allowed(active_mode, line_error)) {
            curve_encoder_trim_reset(&left_enc, &left_encoder_correction);
            curve_encoder_trim_reset(&right_enc, &right_encoder_correction);
          }

          uint32_t encoder_elapsed_ms = now - last_encoder_ms;
          if (encoder_elapsed_ms >= ENCODER_SAMPLE_PERIOD_MS) {
            uint32_t current_left_count = left_encoder_count;
            uint32_t current_right_count = right_encoder_count;
            uint32_t left_delta = current_left_count - previous_left_count;
            uint32_t right_delta = current_right_count - previous_right_count;

            previous_left_count = current_left_count;
            previous_right_count = current_right_count;
            last_encoder_ms = now;

            left_feedback = ((float)left_delta * 60000.0f) /
                            (LEFT_ENCODER_COUNTS_PER_REV *
                             (float)encoder_elapsed_ms);
            right_feedback = ((float)right_delta * 60000.0f) /
                             (RIGHT_ENCODER_COUNTS_PER_REV *
                              (float)encoder_elapsed_ms);

            /* Encoder targets follow IR-adjusted wheel duties in Normal straight mode. */
            curve_encoder_trim_update(
                &left_enc, &left_encoder_correction, active_mode, line_error,
                left_target, CURVE_BASE_DUTY, ENCODER_TARGET_RPM, left_feedback,
                sample_dt_seconds(now, &left_pid_ms),
                ENCODER_PID_KP, ENCODER_PID_KI, ENCODER_PID_KD,
                ENCODER_PID_LIMIT);
            curve_encoder_trim_update(
                &right_enc, &right_encoder_correction, active_mode, line_error,
                right_target, CURVE_BASE_DUTY, ENCODER_TARGET_RPM, right_feedback,
                sample_dt_seconds(now, &right_pid_ms),
                ENCODER_PID_KP, ENCODER_PID_KI, ENCODER_PID_KD,
                ENCODER_PID_LIMIT);
          }

          float desired_left = curve_clamp_float(
              (left_target + left_encoder_correction) * remote.speed_scale,
              0.0f, CURVE_MAX_DUTY);
          float desired_right = curve_clamp_float(
              (right_target + right_encoder_correction) * remote.speed_scale,
              0.0f, CURVE_MAX_DUTY);
          float follow_slew = curve_follow_slew_step(line_error);
          float left_step = ((left_duty * desired_left) < 0.0f) ?
                            CURVE_CORNER_SLEW_STEP : follow_slew;
          float right_step = ((right_duty * desired_right) < 0.0f) ?
                             CURVE_CORNER_SLEW_STEP : follow_slew;
          left_duty = curve_slew_duty(left_duty, desired_left,
                                      left_step, CURVE_START_KICK_DUTY);
          right_duty = curve_slew_duty(right_duty, desired_right,
                                       right_step, CURVE_START_KICK_DUTY);
          set_motor_duty(left_duty, right_duty);
        }
      }

      if ((uint32_t)(now - last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
        last_telemetry_ms = now;
        telemetry_task(sensors, junction.state, line_valid, active_mode,
                       line_position, line_error,
                       left_feedback, right_feedback, left_duty, right_duty,
                       left_encoder_count, right_encoder_count,
                       imu_ready, gyro_z_dps, curve_mode.gz_filtered,
                       angular_accel_z_dps2, &remote);
      }
    }

    debug_uart_task();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @retval None
  */
static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00D00E28;
  hi2c1.Init.OwnAddress1 = 0U;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0U;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0U) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 169;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 169;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 99;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, MOT_IN3_Pin|MOT_IN4_Pin|MOT_IN2_Pin|MOT_IN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : MOT_IN3_Pin MOT_IN4_Pin MOT_IN2_Pin MOT_IN1_Pin */
  GPIO_InitStruct.Pin = MOT_IN3_Pin|MOT_IN4_Pin|MOT_IN2_Pin|MOT_IN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  HAL_NVIC_SetPriority(EXTI4_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  /*Configure GPIO pin : IR_S7_Pin */
  GPIO_InitStruct.Pin = IR_S7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IR_S7_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : IR_S5_Pin IR_S6_Pin IR_S1_Pin */
  GPIO_InitStruct.Pin = IR_S5_Pin|IR_S6_Pin|IR_S1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : IR_S2_Pin IR_S4_Pin IR_S3_Pin IR_S8_Pin */
  GPIO_InitStruct.Pin = IR_S2_Pin|IR_S4_Pin|IR_S3_Pin|IR_S8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_4) {
    left_encoder_count++;
  } else if (GPIO_Pin == GPIO_PIN_0) {
    right_encoder_count++;
  }
}

static void read_ir_sensors(uint8_t sensors[8])
{
  GPIO_PinState raw[8] = {
    HAL_GPIO_ReadPin(IR_S1_GPIO_Port, IR_S1_Pin),
    HAL_GPIO_ReadPin(IR_S2_GPIO_Port, IR_S2_Pin),
    HAL_GPIO_ReadPin(IR_S3_GPIO_Port, IR_S3_Pin),
    HAL_GPIO_ReadPin(IR_S4_GPIO_Port, IR_S4_Pin),
    HAL_GPIO_ReadPin(IR_S5_GPIO_Port, IR_S5_Pin),
    HAL_GPIO_ReadPin(IR_S6_GPIO_Port, IR_S6_Pin),
    HAL_GPIO_ReadPin(IR_S7_GPIO_Port, IR_S7_Pin),
    HAL_GPIO_ReadPin(IR_S8_GPIO_Port, IR_S8_Pin)
  };

  for (uint8_t i = 0U; i < 8U; i++) {
    sensors[i] = SENSOR_ACTIVE_LOW ?
      (raw[i] == GPIO_PIN_RESET) : (raw[i] == GPIO_PIN_SET);
  }
}

static float sample_dt_seconds(uint32_t now, uint32_t *last_ms)
{
  float dt = (now == *last_ms) ? 0.01f : (float)(now - *last_ms) / 1000.0f;

  *last_ms = now;
  if ((dt <= 0.0f) || (dt > 0.2f)) dt = 0.01f;
  return dt;
}

/* Signed duty: positive is forward, negative is reverse, zero coasts. */
static void set_motor_duty(float left, float right)
{
  left = curve_clamp_float(left, -CURVE_MAX_DUTY, CURVE_MAX_DUTY);
  right = curve_clamp_float(right, -CURVE_MAX_DUTY, CURVE_MAX_DUTY);

  float left_pwm = (left < 0.0f) ? -left : left;
  float right_pwm = (right < 0.0f) ? -right : right;

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, (uint32_t)(left_pwm + 0.5f));
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (uint32_t)(right_pwm + 0.5f));

  /* IN1/IN2 = left motor (PWM PA7), IN3/IN4 = right motor (PWM PB10). */
  set_wheel_direction(MOT_IN1_GPIO_Port, MOT_IN1_Pin,
                      MOT_IN2_GPIO_Port, MOT_IN2_Pin, left);
  set_wheel_direction(MOT_IN3_GPIO_Port, MOT_IN3_Pin,
                      MOT_IN4_GPIO_Port, MOT_IN4_Pin, right);
}

static bool any_black(const uint8_t sensors[8])
{
  for (uint8_t i = 0U; i < 8U; i++) {
    if (sensors[i] != 0U) return true;
  }
  return false;
}

static void set_wheel_direction(GPIO_TypeDef *forward_port, uint16_t forward_pin,
                                GPIO_TypeDef *reverse_port, uint16_t reverse_pin,
                                float duty)
{
  HAL_GPIO_WritePin(forward_port, forward_pin,
                    (duty > 0.0f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(reverse_port, reverse_pin,
                    (duty < 0.0f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static HAL_StatusTypeDef mpu6050_write(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, reg,
                           I2C_MEMADD_SIZE_8BIT, &value, 1U, 10U);
}

static HAL_StatusTypeDef mpu6050_read(uint8_t reg, uint8_t *data, uint16_t length)
{
  return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg,
                          I2C_MEMADD_SIZE_8BIT, data, length, 10U);
}

static bool mpu6050_init_mode(bool wait_wake)
{
  uint8_t who_am_i = 0U;
  if (HAL_I2C_IsDeviceReady(&hi2c1, MPU6050_ADDR, 2U, 10U) != HAL_OK)
    return false;
  if (mpu6050_read(MPU6050_REG_WHO_AM_I, &who_am_i, 1U) != HAL_OK)
    return false;
  if ((who_am_i != 0x68U) && (who_am_i != 0x70U))
    return false;
  if (mpu6050_write(MPU6050_REG_PWR_MGMT_1, 0x00U) != HAL_OK)
    return false;
  if (wait_wake) {
    HAL_Delay(100U);
  }
  if (mpu6050_write(MPU6050_REG_SMPLRT_DIV, 0x09U) != HAL_OK)
    return false;
  if (mpu6050_write(MPU6050_REG_CONFIG, 0x03U) != HAL_OK)
    return false;
  if (mpu6050_write(MPU6050_REG_GYRO_CONFIG, 0x00U) != HAL_OK)
    return false;
  return true;
}

static bool mpu6050_init(void)
{
  return mpu6050_init_mode(true);
}

static bool mpu6050_calibrate(float *gyro_z_bias)
{
  int32_t sum = 0;
  uint8_t data[2];
  for (uint32_t i = 0U; i < IMU_BIAS_SAMPLES; i++) {
    if (mpu6050_read(MPU6050_REG_GYRO_ZOUT_H, data, 2U) != HAL_OK)
      return false;
    sum += (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    HAL_Delay(5U);
  }
  *gyro_z_bias = ((float)sum / (float)IMU_BIAS_SAMPLES) /
                 MPU6050_GYRO_SENSITIVITY;
  return true;
}

static bool mpu6050_read_z(float *gyro_z_dps, float *angular_accel_z_dps2,
                           float gyro_z_bias, uint32_t now_ms)
{
  static bool previous_valid = false;
  static uint32_t previous_ms = 0U;
  static float previous_rate = 0.0f;
  static float acceleration_filtered = 0.0f;
  uint8_t data[2];
  if (mpu6050_read(MPU6050_REG_GYRO_ZOUT_H, data, 2U) != HAL_OK)
    return false;
  int16_t raw = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  float rate = ((float)raw / MPU6050_GYRO_SENSITIVITY) - gyro_z_bias;
  float acceleration = 0.0f;
  if (previous_valid) {
    float dt = (float)(now_ms - previous_ms) / 1000.0f;
    if ((dt > 0.0f) && (dt <= 0.2f))
      acceleration = (rate - previous_rate) / dt;
  }
  acceleration_filtered += 0.20f * (acceleration - acceleration_filtered);
  *gyro_z_dps = rate;
  *angular_accel_z_dps2 = acceleration_filtered;
  previous_rate = rate;
  previous_ms = now_ms;
  previous_valid = true;
  return true;
}

static void telemetry_task(const uint8_t sensors[8], junction_state_t junction,
                           bool line_valid, curve_mode_t mode,
                           float position, float error, float left_feedback,
                           float right_feedback, float left_duty,
                           float right_duty, uint32_t left_count,
                           uint32_t right_count, bool imu_ready,
                           float gyro_z_dps, float gz_filtered,
                           float angular_accel_z_dps2,
                           const remote_control_state_t *remote)
{
  /* F=follow, C=crossing, L/R=turning, S=stopped; N=normal, M=smooth. */
  static const char state_letters[] = "FCLRS";
  static const char drive_letters[] = "AMX";
  static const char prof_letters[] = "ANS";
  char mode_letter = (mode == CURVE_MODE_SMOOTH) ? 'M' : 'N';
  unsigned drive_idx = (remote != NULL) ? (unsigned)remote->drive_mode : 0U;
  unsigned prof_idx = (remote != NULL) ? (unsigned)remote->profile_override : 0U;
  char drive_char = (drive_idx < 3U) ? drive_letters[drive_idx] : 'A';
  char prof_char = (prof_idx < 3U) ? prof_letters[prof_idx] : 'A';
  unsigned cap_pct = (remote != NULL) ?
                     (unsigned)(remote->speed_scale * 100.0f + 0.5f) : 100U;

  debug_uart_printf(
      "S:%u%u%u%u%u%u%u%u %c%c%c p%.1f e%.1f L%.0f R%.0f | "
      "EA%.0f EB%.0f CL%lu CR%lu Gz%.1f Gf%.1f Az%.1f R%c%c%u\r\n",
      sensors[0], sensors[1], sensors[2], sensors[3], sensors[4], sensors[5],
      sensors[6], sensors[7], state_letters[junction],
      line_valid ? 'V' : 'X', mode_letter, position, error,
      left_duty, right_duty, left_feedback, right_feedback,
      (unsigned long)left_count, (unsigned long)right_count,
      imu_ready ? gyro_z_dps : 0.0f,
      imu_ready ? gz_filtered : 0.0f,
      imu_ready ? angular_accel_z_dps2 : 0.0f,
      drive_char, prof_char, cap_pct);
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
