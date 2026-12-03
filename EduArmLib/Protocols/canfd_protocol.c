/**
  ****************************************************************************
  * @file    canfd_protocol.c
  * @author  Corentin_k_
  * @brief   FDCAN command reception and transmission for the EduArm node.
  ****************************************************************************
  */

#include "canfd_protocol.h"
#include <string.h>
#include "fdcan.h"

#define CAN_COMMAND_QUEUE_LENGTH 4U
#define CAN_MOTOR_COUNT          6U
#define CAN_MOTOR_SLOT_SIZE      10U
#define CAN_MOVE_ALL_SIZE        64U

static FDCAN_TxHeaderTypeDef TxHeader;
static FDCAN_RxHeaderTypeDef RxHeader;
static uint8_t RxData[CAN_MOVE_ALL_SIZE];

static CAN_Command_t command_queue[CAN_COMMAND_QUEUE_LENGTH];
static volatile uint8_t command_head;
static volatile uint8_t command_tail;
static volatile uint8_t command_count;
static volatile uint8_t stop_pending;
static volatile uint8_t desactive_motor_pending;

/**
  * @brief  Convert a payload length in bytes into an FDCAN DLC constant.
  * @param  len Payload length in bytes (0 to 64).
  * @retval FDCAN Data Length Code.
  */
static uint32_t FDCAN_BytesToDLC(uint8_t len)
{
    if (len <= 8U)
    {
        static const uint32_t dlc_table[] = {
            FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
            FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
            FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
        };
        return dlc_table[len];
    }
    if (len <= 12U) return FDCAN_DLC_BYTES_12;
    if (len <= 16U) return FDCAN_DLC_BYTES_16;
    if (len <= 20U) return FDCAN_DLC_BYTES_20;
    if (len <= 24U) return FDCAN_DLC_BYTES_24;
    if (len <= 32U) return FDCAN_DLC_BYTES_32;
    if (len <= 48U) return FDCAN_DLC_BYTES_48;
    return FDCAN_DLC_BYTES_64;
}

/**
  * @brief  Add a decoded command to the application queue.
  * @param  queued_command Decoded command.
  * @retval None
  */
static void FDCAN_QueueCommand(const CAN_Command_t *queued_command)
{
    CAN_Command_t *queue_slot = &command_queue[command_head];

    if (command_count == CAN_COMMAND_QUEUE_LENGTH)
    {
        /* Preserve the newest command when the application queue is full. */
        command_tail = (uint8_t)((command_tail + 1U) % CAN_COMMAND_QUEUE_LENGTH);
        command_count--;
    }

    *queue_slot = *queued_command;

    command_head = (uint8_t)((command_head + 1U) % CAN_COMMAND_QUEUE_LENGTH);
    command_count++;
}

static uint32_t FDCAN_ReadUint32LE(const uint8_t *data)
{
    return ((uint32_t)data[0]) |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static int32_t FDCAN_ReadInt32LE(const uint8_t *data)
{
    uint32_t value = FDCAN_ReadUint32LE(data);

    if ((value & 0x80000000U) != 0U)
    {
        return (int32_t)((int64_t)value - 0x100000000LL);
    }
    return (int32_t)value;
}

static bool FDCAN_MoveSlotIsValid(const uint8_t *slot)
{
    return (slot[8] == 0U) && (slot[9] == 0U);
}

static bool FDCAN_MoveAllPayloadIsValid(const uint8_t *payload)
{
    for (uint8_t motor_index = 0U; motor_index < CAN_MOTOR_COUNT; motor_index++)
    {
        uint8_t slot_offset = (uint8_t)(motor_index * CAN_MOTOR_SLOT_SIZE);
        if (!FDCAN_MoveSlotIsValid(&payload[slot_offset]))
        {
            return false;
        }
    }

    for (uint8_t i = CAN_MOTOR_COUNT * CAN_MOTOR_SLOT_SIZE;
         i < CAN_MOVE_ALL_SIZE;
         i++)
    {
        if (payload[i] != 0U)
        {
            return false;
        }
    }
    return true;
}

static void FDCAN_QueueMove(const uint8_t *slot)
{
    CAN_Command_t command = {0};

    command.type = CAN_COMMAND_MOVE;
    command.angle_mdeg = FDCAN_ReadInt32LE(slot);
    command.speed_steps_per_second = FDCAN_ReadUint32LE(&slot[4]);
    FDCAN_QueueCommand(&command);
}

/**
  * @brief  Configure FDCAN filters, notifications, and start the peripheral.
  * @retval None
  */
void FDCAN_Init(void)
{
    FDCAN_FilterTypeDef filter = {0};
    uint32_t tdc_offset;

    /* Filter 0: High-Priority Stop & Disable motor -> RX FIFO 1 */
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterIndex  = 0U;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1_HP;
    filter.FilterID1    = CAN_FUNC_STOP;
    filter.FilterID2    = CAN_FUNC_MASK & ~CAN_FUNC_DESACTIVE_MOTOR;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
    {
        Error_Handler();
    }

    /* Filter 1: Move command -> RX FIFO 0 */
    filter.FilterIndex  = 1U;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = CAN_FUNC_MOVE_ALL;
    filter.FilterID2    = CAN_FUNC_MASK;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
    {
        Error_Handler();
    }

    /* Filter 2: LED command -> RX FIFO 0 */
    filter.FilterIndex  = 2U;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = CAN_FUNC_LED;
    filter.FilterID2    = CAN_FUNC_MASK;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
    {
        Error_Handler();
    }

    /* Reject all non-matching standard/extended frames and remote frames */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        Error_Handler();
    }

    /* Overwrite oldest entries if RX FIFO fills up */
    if (HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_OVERWRITE) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO1, FDCAN_RX_FIFO_OVERWRITE) != HAL_OK)
    {
        Error_Handler();
    }

    /* Transmitter Delay Compensation (AN5348: TDCO = DataTimeSeg1 * DataPrescaler) */
    tdc_offset = hfdcan1.Init.DataTimeSeg1 * hfdcan1.Init.DataPrescaler;
    if (HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, tdc_offset, 0U) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                       FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
                                       FDCAN_IT_BUS_OFF,
                                       0U) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief  Queue a CAN-FD message for transmission.
  * @param  std_id Standard 11-bit identifier.
  * @param  pData  Pointer to data buffer to transmit.
  * @param  len    Payload length in bytes (0 to 64).
  * @retval HAL status.
  */
HAL_StatusTypeDef FDCAN_Send_Msg(uint32_t std_id, const uint8_t *pData, uint8_t len)
{
    uint8_t tx_data[CAN_MOVE_ALL_SIZE] = {0};

    if ((std_id > CAN_STD_ID_MASK) || (len > CAN_MOVE_ALL_SIZE))
    {
        return HAL_ERROR;
    }

    /* Check if Tx Queue has free slots */
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)
    {
        return HAL_BUSY; /* All 3 Tx Queue slots are full */
    }
    if ((pData != NULL) && (len > 0U))
    {
        memcpy(tx_data, pData, len);
    }

    TxHeader.Identifier = std_id;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_BytesToDLC(len);
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0U;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, tx_data);
}

/**
  * @brief  Retrieve and queue valid commands from an Rx FIFO.
  * @param  RxFifo FDCAN receive FIFO.
  * @retval None
  */
void FDCAN_Receive_Msg(uint32_t RxFifo)
{
    if ((RxFifo != FDCAN_RX_FIFO0) && (RxFifo != FDCAN_RX_FIFO1))
    {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, RxFifo) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, RxFifo, &RxHeader, RxData) != HAL_OK)
        {
            return;
        }

        if ((RxHeader.IdType != FDCAN_STANDARD_ID) ||
            (RxHeader.RxFrameType != FDCAN_DATA_FRAME))
        {
            continue;
        }

        uint32_t address = CAN_GET_ADDR(RxHeader.Identifier);
        if ((address != CAN_ADDR_BROADCAST) &&
            ((motor_add == CAN_ADDR_RASP) || (address != motor_add)))
        {
            continue;
        }

        uint32_t function = RxHeader.Identifier & CAN_FUNC_MASK;
        if ((function == CAN_FUNC_STOP) &&
            (RxHeader.DataLength == FDCAN_DLC_BYTES_0))
        {
            command_head = 0U;
            command_tail = 0U;
            command_count = 0U;
            stop_pending = 1U;
        }
        else if ((function == CAN_FUNC_DESACTIVE_MOTOR) &&
                 (RxHeader.DataLength == FDCAN_DLC_BYTES_0))
        {
            command_head = 0U;
            command_tail = 0U;
            command_count = 0U;
            desactive_motor_pending = 1U;
        }
        else if ((function == CAN_FUNC_MOVE_ALL) &&
                 (address == CAN_ADDR_BROADCAST) &&
                 (RxHeader.DataLength == FDCAN_DLC_BYTES_64) &&
                 (motor_add >= 1U) &&
                 (motor_add <= CAN_MOTOR_COUNT) &&
                 FDCAN_MoveAllPayloadIsValid(RxData))
        {
            uint8_t slot_offset = (uint8_t)((motor_add - 1U) * CAN_MOTOR_SLOT_SIZE);
            FDCAN_QueueMove(&RxData[slot_offset]);
        }
        else if ((function == CAN_FUNC_MOVE_ALL) &&
                 (address >= 1U) &&
                 (address <= CAN_MOTOR_COUNT) &&
                 (address == motor_add) &&
                 (RxHeader.DataLength == FDCAN_DLC_BYTES_12) &&
                 FDCAN_MoveSlotIsValid(RxData) &&
                 (RxData[10] == 0U) &&
                 (RxData[11] == 0U))
        {
            FDCAN_QueueMove(RxData);
        }
        else if ((function == CAN_FUNC_LED) &&
                 (RxHeader.DataLength == FDCAN_DLC_BYTES_1))
        {
            CAN_Command_t command = {0};
            command.type = CAN_COMMAND_LED;
            command.led_command = RxData[0];
            FDCAN_QueueCommand(&command);
        }
    }
}

/**
  * @brief  Read the next validated command, prioritizing an emergency stop.
  * @param  command Destination command structure.
  * @retval true A command was read; false when no command is pending.
  */
bool FDCAN_GetCommand(CAN_Command_t *command)
{
    uint32_t primask;
    bool command_available = false;

    if (command == NULL)
    {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    if (stop_pending != 0U)
    {
        command->type = CAN_COMMAND_STOP;
        command->angle_mdeg = 0;
        command->speed_steps_per_second = 0U;
        command->led_command = 0U;
        stop_pending = 0U;
        command_available = true;
    }
    else if (desactive_motor_pending != 0U)
    {
        command->type = CAN_COMMAND_DESACTIVE_MOTOR;
        command->angle_mdeg = 0;
        command->speed_steps_per_second = 0U;
        command->led_command = 0U;
        desactive_motor_pending = 0U;
        command_available = true;
    }
    else if (command_count > 0U)
    {
        *command = command_queue[command_tail];
        command_tail = (uint8_t)((command_tail + 1U) % CAN_COMMAND_QUEUE_LENGTH);
        command_count--;
        command_available = true;
    }

    if (primask == 0U)
    {
        __enable_irq();
    }

    return command_available;
}

/**
  * @brief  Rx FIFO 0 new message callback.
  * @param  hfdcan      Pointer to FDCAN handle.
  * @param  RxFifo0ITs  Interrupt flags.
  * @retval None
  */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((hfdcan == &hfdcan1) &&
        ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U))
    {
        FDCAN_Receive_Msg(FDCAN_RX_FIFO0);
    }
}

/**
  * @brief  Rx FIFO 1 new message callback.
  * @param  hfdcan      Pointer to FDCAN handle.
  * @param  RxFifo1ITs  Interrupt flags.
  * @retval None
  */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    if ((hfdcan == &hfdcan1) &&
        ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != 0U))
    {
        FDCAN_Receive_Msg(FDCAN_RX_FIFO1);
    }
}

/**
  * @brief  FDCAN Error Status callback (automatic Bus-Off recovery).
  * @param  hfdcan         Pointer to FDCAN handle.
  * @param  ErrorStatusITs Triggered status interrupt flags.
  * @retval None
  */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((hfdcan == &hfdcan1) && ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U))
    {
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    }
}
