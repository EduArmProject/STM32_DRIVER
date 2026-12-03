#include "application.h"

#include "as5047.h"
#include "board_io.h"
#include "canfd_protocol.h"
#include "pid.h"
#include "tmc2209.h"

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
  const uint32_t full_steps_per_revolution = 200U;
  const uint32_t microsteps_per_full_step = 16U;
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
           full_steps_per_revolution * microsteps_per_full_step + 180000U) / 360000U;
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

static void Test_Move_20_Degrees(void)
{
  const uint32_t full_steps_per_motor_revolution = 200U;
  const uint32_t microsteps_per_full_step = 16U;
  const float arm_degrees = 20.0f;
  const float gear_reduction = 30.0f;

  uint32_t steps = (uint32_t)(
      (arm_degrees * gear_reduction / 360.0f) *
      full_steps_per_motor_revolution *
      microsteps_per_full_step);

  TMC2209_Set_Direction(&motor, 1);
  TMC2209_Set_Speed(&motor, 1000U);
  TMC2209_Set_Step(&motor, steps);

  while (TMC2209_Is_Mooving(&motor))
  {
    AS5047_Update_MultiTurn(&encoder);
  }

  TMC2209_Disable(&motor);
}

AppInitStatus_t Application_Start(SPI_HandleTypeDef *hspi,
                                  UART_HandleTypeDef *huart,
                                  TIM_HandleTypeDef *step_timer)
{
  (void)hspi;
  (void)huart;
  (void)step_timer;
  (void)Test_Move_20_Degrees;
  (void)pid;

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
  // if (!TMC2209_Init(&motor,
  //                   huart,
  //                   MOTOR_EN_GPIO_Port,
  //                   MOTOR_EN_Pin,
  //                   MOTOR_DIR_GPIO_Port,
  //                   MOTOR_DIR_Pin,
  //                   step_timer,
  //                   TIM_CHANNEL_2))
  // {
  //   return APP_INIT_MOTOR_ERROR;
  // }

  // if (!TMC2209_Check_UART(&motor))
  // {
  //   return APP_INIT_MOTOR_ERROR;
  // }

  //AS5047_Init(&encoder, hspi, SPI_CS_GPIO_Port, SPI_CS_Pin);

  // if (!AS5047_Diagnostic(&encoder))
  // {
  //   return APP_INIT_ENCODER_ERROR;
  // }

  //PID_Vitesse_Init(&pid, 1.0f, 0.0f, 0.0f);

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
