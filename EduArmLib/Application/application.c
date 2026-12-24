#include "application.h"

#include "canfd_protocol.h"
#include "canfd_init.h"
#include "canfd_routers.h"



AppInitStatus_t Application_Start(SPI_HandleTypeDef *hspi,
                                  UART_HandleTypeDef *huart,
                                  TIM_HandleTypeDef *step_timer)
{
  if (!Init_All(hspi, huart, step_timer))
  {
    return APP_INIT_ADDRESS_ERROR;
  }

  HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);

  return APP_INIT_OK;
}

void Application_Loop(void)
{
  CANFD_Frame_t frame;

  while (FDCAN_Next_Frame(&frame))
  {
    CANFD_Routes(&frame);
  }

  CANFD_Routes_Process();
}                           
 