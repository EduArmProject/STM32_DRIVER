#include "canfd_routers.h"
#include <stddef.h>
#include "canfd_defs.h"
#include "canfd_init.h"
#include "canfd_led.h"
#include "canfd_tx.h"

void CANFD_Routes(const CANFD_Frame_t *frame)
{
    uint8_t status;

    if (frame == NULL)
    {
        return;
    }

    switch (frame->func)
    {
        //case CAN_FUNC_STOP:        status = CANFD_Stop_Handle(frame);                  break;
        //case CAN_FUNC_DISABLE:     status = CANFD_Disable_Handle(frame);               break;
        case CAN_FUNC_INIT:        status = CANFD_Init_Handle(frame);                  break;
        //case CAN_FUNC_CONFIG:      status = CANFD_Config_Handle(frame);                break;
        //case CAN_FUNC_SAVE_RELOAD: status = CANFD_SaveReload_Handle(frame);            break;
        //case CAN_FUNC_ENABLE:      status = CANFD_Enable_Handle(frame);                break;
        //case CAN_FUNC_MOVE:        status = CANFD_Move_Handle(frame);                  break;
        //case CAN_FUNC_HOMING:      status = CANFD_Homing_Handle(frame);                break;
        case CAN_FUNC_LED:         status = CANFD_Led_Handle(frame->data, frame->len); break;
        default:
            return; 
    }

    if (status != CAN_ACK_NONE)
    {
        CANFD_Send_Ack(frame->func, status);
    }
}
 
void CANFD_Routes_Process(){
    CANFD_Led_Process();
    //CANFD_Motion_Process();
    CANFD_Telemetry_Process();
}