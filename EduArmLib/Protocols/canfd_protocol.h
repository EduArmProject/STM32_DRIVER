/**
  ****************************************************************************
  * @file    canfd_protocol.h
  * @author  Corentin_k_
  * @brief   FDCAN protocol definitions for the EduArm motor node.
  ****************************************************************************
  */

#ifndef FDCAN_PROTOCOL_H
#define FDCAN_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"
// Reference documents:
// https://community.st.com/stm32-mcus-60/how-to-use-fdcan-to-create-a-simple-communication-with-a-basic-filter-132821
// https://www.st.com/resource/en/application_note/an5348-introduction-to-fdcan-peripherals-for-stm32-mcus-stmicroelectronics.pdf

/** @defgroup CAN_Standard_Identifiers CAN standard identifiers
  * @{
  */
#define CAN_STD_ID_MASK         0x7FFU
#define CAN_FUNC_MASK           0x7F0U  /* Bits[10:4] : Fonction / Priorité */
#define CAN_ADDR_MASK           0x00FU  /* Bits[3:0]  : Adresse moteur      */

#define CAN_ADDR_RASP           0x0U
#define CAN_ADDR_BROADCAST      0xFU

/** @defgroup CAN_function
  * @{
  */
/* Lower function codes win CAN arbitration: stop, disable, move, then LED. */
#define CAN_FUNC_STOP            0x000U
#define CAN_FUNC_DESACTIVE_MOTOR 0x010U
#define CAN_FUNC_MOVE_ALL        0x020U
#define CAN_FUNC_LED             0x030U

/**
  * @brief  Stop and disable use an empty payload.
  * @note   Move-all carries six 10-byte motor slots in a 64-byte CAN-FD frame.
  */
#define CAN_MAKE_ID(func, addr) (((uint32_t)(func) & CAN_FUNC_MASK) | \
                                 ((uint32_t)(addr) & CAN_ADDR_MASK))
#define CAN_GET_ADDR(id)        ((uint32_t)(id) & CAN_ADDR_MASK)

#define CAN_ID_STOP_BROADCAST        CAN_MAKE_ID(CAN_FUNC_STOP, CAN_ADDR_BROADCAST)
#define CAN_ID_DESACTIVE_BROADCAST   CAN_MAKE_ID(CAN_FUNC_DESACTIVE_MOTOR, CAN_ADDR_BROADCAST)
#define CAN_ID_MOVE_BROADCAST        CAN_MAKE_ID(CAN_FUNC_MOVE_ALL, CAN_ADDR_BROADCAST)
#define CAN_ID_LED_BROADCAST         CAN_MAKE_ID(CAN_FUNC_LED, CAN_ADDR_BROADCAST)
#define CAN_ID_STOP_MOTOR(addr)      CAN_MAKE_ID(CAN_FUNC_STOP, (addr))
#define CAN_ID_DESACTIVE_MOTOR(addr) CAN_MAKE_ID(CAN_FUNC_DESACTIVE_MOTOR, (addr))
#define CAN_ID_MOVE_MOTOR(addr)      CAN_MAKE_ID(CAN_FUNC_MOVE_ALL, (addr))

/** @defgroup CAN_Payload  values
  * @{
  */
#define CAN_LED_GREEN           0x00U
#define CAN_LED_BLUE            0x01U
#define CAN_LED_BLINK           0xFFU
/**
  * @}
  */
/**
  * @}
  */
/**
  * @}
  */

extern uint8_t motor_add;

typedef enum
{
    CAN_COMMAND_STOP = 0,
    CAN_COMMAND_DESACTIVE_MOTOR,
    CAN_COMMAND_MOVE,
    CAN_COMMAND_LED
} CAN_CommandType_t;

typedef struct
{
    CAN_CommandType_t type;
    int32_t angle_mdeg;
    uint32_t speed_steps_per_second;
    uint8_t led_command;
} CAN_Command_t;

/**
  * @brief  Configure FDCAN filters, start the module, and activate notifications.
  * @retval None
  */
void FDCAN_Init(void);

/**
  * @brief  Retrieve pending messages from the specified Rx FIFO.
  * @param  RxFifo Rx FIFO location (FDCAN_RX_FIFO0 or FDCAN_RX_FIFO1).
  * @retval None
  */
void FDCAN_Receive_Msg(uint32_t RxFifo);

/**
  * @brief  Read the next validated command for the application.
  * @param  command Destination command structure.
  * @retval true A command was read; false when no command is pending.
  */
bool FDCAN_GetCommand(CAN_Command_t *command);

/**
  * @brief  Queue a CAN-FD message for transmission.
  * @param  std_id Standard 11-bit identifier.
  * @param  pData  Pointer to data buffer to transmit.
  * @param  len    Payload length in bytes (0 to 64).
  * @retval HAL status (HAL_OK, HAL_BUSY, or HAL_ERROR).
  */
HAL_StatusTypeDef FDCAN_Send_Msg(uint32_t std_id, const uint8_t *pData, uint8_t len);

#endif /* FDCAN_PROTOCOL_H */
