#include "canfd_tx.h"
#include <stddef.h>
#include <string.h>
#include "canfd_init.h"
#include "canfd_protocol.h"

#define HEARTBEAT_PERIOD_MS 1000U
#define HEALTH_ALL_OK (CAN_HEALTH_FDCAN_OK | CAN_HEALTH_UART_TMC_OK | \
                       CAN_HEALTH_DIP_OK | CAN_HEALTH_ENCODER_OK)




void CANFD_Send_Ack(uint32_t func, uint8_t status)
{
    const uint8_t ack[CAN_DLC_ACK] = { CAN_GET_FUNC_CODE(func), status };
    FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_ACK, motor_add), ack, CAN_DLC_ACK);
    
}


void CANFD_Send_AckData(uint32_t func, const uint8_t *data, uint8_t len)
{
    uint8_t ack[CAN_DLC_ACK_CONFIG] = {0};

    if ((data == NULL) || (len > (CAN_DLC_ACK_CONFIG - 2U)))
    {
        return;
    }
    ack[0] = CAN_GET_FUNC_CODE(func);
    ack[1] = CAN_ACK_OK;
    memcpy(&ack[2], data, len);

    FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_ACK, motor_add), ack, CAN_DLC_ACK_CONFIG);
   
}

void CANFD_Send_Alerte(void)
{
    FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_ALERTE, motor_add), NULL, CAN_DLC_ALERTE);
}

void CANFD_Send_DriverState(void)
{
    const uint8_t health = GetHealth();
    FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_DRIVER_STATE, motor_add), &health, CAN_DLC_DRIVER_STATE);
    
}

void CANFD_Reboot(uint32_t func)
{
    CANFD_Send_Ack(func, CAN_ACK_OK);
    HAL_Delay(10U);
    NVIC_SystemReset();
}

void CANFD_Telemetry_Process(void)
{
    static uint32_t last = 0U;

    if ((HAL_GetTick() - last) < HEARTBEAT_PERIOD_MS)
    {
        return;
    }
    last = HAL_GetTick();

    if (GetHealth() == HEALTH_ALL_OK)
    {
        FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_HEARTBEAT, motor_add), NULL, CAN_DLC_HEARTBEAT);
    }
    else
    {
        CANFD_Send_DriverState();
    }
}