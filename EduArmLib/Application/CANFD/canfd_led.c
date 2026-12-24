#include "canfd_led.h"
#include <stddef.h>
#include "board_io.h"
#include "canfd_defs.h"

#define LED_BLINK_PERIOD_MS 500U

static uint8_t led_blink_enabled;
static uint32_t led_blink_tick;

uint8_t  CANFD_Led_Handle(const uint8_t *payload, uint8_t len)
{
    if ((payload == NULL) || (len != CAN_DLC_LED))
    {
        return CAN_ACK_INVALID_PARAM;
    }

    switch (payload[0])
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

        case CAN_LED_OFF:
            led_blink_enabled = 0U;
            LED_Off(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
            LED_Off(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
            break;

        default:
            return CAN_ACK_INVALID_PARAM;
    }
    return CAN_ACK_OK;
}

void CANFD_Led_Process(void)
{
    if ((led_blink_enabled == 0U) ||
        ((HAL_GetTick() - led_blink_tick) < LED_BLINK_PERIOD_MS))
    {
        return;
    }

    led_blink_tick = HAL_GetTick();
    HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
    HAL_GPIO_TogglePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
}
 