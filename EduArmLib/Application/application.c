#include "application.h"

#include "as5047.h"
#include "board_io.h"
#include "canfd_protocol.h"
#include "pid.h"
#include "tmc2209.h"

#define MOTOR_FULL_STEPS_PER_REVOLUTION 200U

uint8_t motor_add = 0U;

static AS5047_t encoder;
static TMC2209_t motor;
static PID pid;

static uint8_t motor_movement_active;
static uint8_t led_blink_enabled;
static uint32_t led_blink_tick;

/**
  * @brief  Apply a decoded movement command to the local motor.
  * @note   The signed angle is relative to the current position.
  * @param  command Decoded CAN movement command.
  * @retval None
  */
static void Application_HandleMoveCommand(const CAN_Command_t *command)
{
  const uint32_t gear_reduction = GEAR_REDUCER;
  int64_t angle_mdeg = command->angle_mdeg;
  uint32_t speed_steps_per_second = command->speed_steps_per_second;
  uint64_t angle_magnitude;
  uint64_t steps;

  if ((angle_mdeg == 0) || (speed_steps_per_second == 0U))
  {
    return;
  }

  angle_magnitude = (uint64_t)((angle_mdeg < 0) ? -angle_mdeg : angle_mdeg);
  steps = (angle_magnitude * gear_reduction *
           MOTOR_FULL_STEPS_PER_REVOLUTION * TMC2209_MICROSTEPS_PER_FULL_STEP +
           180000U) / 360000U;
  if ((steps == 0U) || (steps > UINT32_MAX))
  {
    return;
  }

  if (motor_movement_active != 0U)
  {
    TMC2209_Stop(&motor);
  }

  TMC2209_Set_Direction(&motor, (angle_mdeg < 0) ? -1 : 1);
  TMC2209_Set_Speed(&motor, speed_steps_per_second);
  TMC2209_Set_Step(&motor, (uint32_t)steps);
  motor_movement_active = 1U;
}

static void Application_HandleLedCommand(uint8_t command)
{
  switch (command)
  {
    case CAN_LED_GREEN:
      led_blink_enabled = 0U;
      LED_On(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
      LED_Off(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
      break;

    case CAN_LED_BLUE:
      led_blink_enabled = 0U;
      LED_Off(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
      LED_On(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
      break;

    case CAN_LED_BLINK:
      led_blink_enabled = 1U;
      led_blink_tick = HAL_GetTick();
      LED_Off(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
      LED_Off(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
      break;

    default:
      break;
  }
}

/**
  * @brief  Move the motor by 90 degrees and verify the measured angle.
  * @note   This test assumes the motor is connected directly, without a gearbox.
  * @retval APP_INIT_OK if the encoder measures the expected movement.
  */
static AppInitStatus_t Test_Move_90_Degrees(void)
{
  const uint32_t target_angle_degrees = 90U;
  const uint32_t steps_per_second = 20000U;
  const uint32_t timeout_ms = 15000U;
  const float angle_tolerance_degrees = 1.0f;
  const uint32_t steps =
      (target_angle_degrees * MOTOR_FULL_STEPS_PER_REVOLUTION *
       TMC2209_MICROSTEPS_PER_FULL_STEP) / 360U;
  uint32_t start_tick;
  float measured_angle_degrees;

  AS5047_Update_MultiTurn(&encoder);
  if (encoder.error_flag || !encoder.multiturn_initialized)
  {
    return APP_INIT_ENCODER_ERROR;
  }
  AS5047_Set_Zero(&encoder);

  TMC2209_Set_Direction(&motor, 1);
  TMC2209_Set_Speed(&motor, steps_per_second);
  TMC2209_Set_Step(&motor, steps);
  start_tick = HAL_GetTick();

  while (TMC2209_Is_Mooving(&motor))
  {
    AS5047_Update_MultiTurn(&encoder);
    if (encoder.error_flag)
    {
      TMC2209_Stop(&motor);
      return APP_INIT_ENCODER_ERROR;
    }

    if ((HAL_GetTick() - start_tick) >= timeout_ms)
    {
      TMC2209_Stop(&motor);
      return APP_INIT_MOTOR_ERROR;
    }

    HAL_Delay(1U);
  }

  AS5047_Update_MultiTurn(&encoder);
  if (encoder.error_flag)
  {
    return APP_INIT_ENCODER_ERROR;
  }

  measured_angle_degrees = encoder.total_angle_deg;
  if (measured_angle_degrees < 0.0f)
  {
    measured_angle_degrees = -measured_angle_degrees;
  }

  if ((measured_angle_degrees < (target_angle_degrees - angle_tolerance_degrees)) ||
      (measured_angle_degrees > (target_angle_degrees + angle_tolerance_degrees)))
  {
    return APP_INIT_MOTOR_ERROR;
  }

  return APP_INIT_OK;
}



AppInitStatus_t Application_Start(SPI_HandleTypeDef *hspi,
                                  UART_HandleTypeDef *huart,
                                  TIM_HandleTypeDef *step_timer)
{
  (void)hspi;
  (void)huart;
  (void)step_timer;
  (void)pid;

  AppInitStatus_t test_status;
  uint32_t timeout = HAL_GetTick() + 1000U;

  motor_add = Read_DIP_Switches();
  while ((motor_add == 0U) && ((int32_t)(timeout - HAL_GetTick()) > 0))
  {
    HAL_Delay(10U);
    motor_add = Read_DIP_Switches();
  }
  FDCAN_Init();
  if (motor_add == 0U)
  {
    return APP_INIT_ADDRESS_ERROR;
  }

  if (!TMC2209_Init(&motor,
                    huart,
                    MOTOR_EN_GPIO_Port,
                    MOTOR_EN_Pin,
                    MOTOR_DIR_GPIO_Port,
                    MOTOR_DIR_Pin,
                    step_timer,
                    TIM_CHANNEL_2))
  {
    return APP_INIT_MOTOR_ERROR;
  }

  if (!TMC2209_Check_UART(&motor))
  {
    return APP_INIT_MOTOR_ERROR;
  }

  AS5047_Init(&encoder, hspi, SPI_CS_GPIO_Port, SPI_CS_Pin);

  if (!AS5047_Diagnostic(&encoder))
  {
    return APP_INIT_ENCODER_ERROR;
  }

  //PID_Vitesse_Init(&pid, 1.0f, 0.0f, 0.0f);  

  //TMC2209_Set_Speed(&motor, 5000);
  //TMC2209_Set_Step(&motor, 50000);
  HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);
  //TMC2209_Set_Direction(&motor, 1);
  //TMC2209_Set_Speed(&motor, 5000);
  //TMC2209_Set_Step(&motor, 50000);

  test_status = Test_Move_90_Degrees();
  if (test_status != APP_INIT_OK)
  {
    return test_status;
  }




  return APP_INIT_OK;
}

void Application_Loop(void)
{
  CAN_Command_t command;

  if (FDCAN_GetCommand(&command))
  {
    switch (command.type)
    {
      case CAN_COMMAND_STOP:
        TMC2209_Stop(&motor);
        motor_movement_active = 0U;
        break;

      case CAN_COMMAND_DESACTIVE_MOTOR:
        TMC2209_Disable(&motor);
        motor_movement_active = 0U;
        break;

      case CAN_COMMAND_MOVE:
        Application_HandleMoveCommand(&command);
        break;

      case CAN_COMMAND_LED:
        Application_HandleLedCommand(command.led_command);
        break;

      default:
        break;
    }
  }

  if (motor_movement_active != 0U)
  {
    if (TMC2209_Is_Mooving(&motor))
    {
      AS5047_Update_MultiTurn(&encoder);
    }
    else
    {
      motor_movement_active = 0U;
    }
  }

  if ((led_blink_enabled != 0U) &&
      ((HAL_GetTick() - led_blink_tick) >= LED_BLINK_INTERVAL))
  {
    led_blink_tick = HAL_GetTick();
    HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
    HAL_GPIO_TogglePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
  }
}
