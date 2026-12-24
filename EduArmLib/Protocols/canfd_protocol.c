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
#include "canfd_defs.h"


#define CAN_RX_QUEUE_LENGTH 8U

static uint8_t g_node_addr = CAN_ADDR_RASP;

static CANFD_Frame_t rx_queue[CAN_RX_QUEUE_LENGTH];
static volatile uint8_t rx_head = 0U;
static volatile uint8_t rx_tail = 0U;
static volatile uint8_t rx_count = 0U;




/**
  * @brief  Convert a payload length in bytes into an FDCAN DLC constant.
  * @param  len Payload length in bytes (0 to 64).
  * @retval FDCAN Data Length Code.
  */
static uint32_t BytesToDLC(uint8_t len)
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
static uint8_t DLCToBytes(uint32_t dlc)
{
    switch (dlc)
    {
        case FDCAN_DLC_BYTES_0:  return 0U;
        case FDCAN_DLC_BYTES_1:  return 1U;
        case FDCAN_DLC_BYTES_2:  return 2U;
        case FDCAN_DLC_BYTES_3:  return 3U;
        case FDCAN_DLC_BYTES_4:  return 4U;
        case FDCAN_DLC_BYTES_5:  return 5U;
        case FDCAN_DLC_BYTES_6:  return 6U;
        case FDCAN_DLC_BYTES_7:  return 7U;
        case FDCAN_DLC_BYTES_8:  return 8U;
        case FDCAN_DLC_BYTES_12: return 12U;
        case FDCAN_DLC_BYTES_16: return 16U;
        case FDCAN_DLC_BYTES_20: return 20U;
        case FDCAN_DLC_BYTES_24: return 24U;
        case FDCAN_DLC_BYTES_32: return 32U;
        case FDCAN_DLC_BYTES_48: return 48U;
        case FDCAN_DLC_BYTES_64: return 64U;
        default:                 return 0U;
    }
}



/**
  * @brief  Configure FDCAN filters, notifications, and start the peripheral.
  * @retval None
  */
void FDCAN_Init(uint8_t node_addr)
{
    FDCAN_FilterTypeDef filter = {0};
    uint32_t index;
    uint32_t tdc_offset;
    g_node_addr = node_addr;

    const uint32_t starts[] = {
        CAN_MAKE_ID(CAN_FUNC_STOP, 0U),
        CAN_MAKE_ID(CAN_FUNC_INIT, 0U),
        CAN_MAKE_ID(CAN_FUNC_MOVE, 0U),
        CAN_MAKE_ID(CAN_FUNC_LED, 0U)
    };
    const uint32_t ends[] = {
        CAN_MAKE_ID(CAN_FUNC_DISABLE, CAN_ADDR_BROADCAST),
        CAN_MAKE_ID(CAN_FUNC_ENABLE, CAN_ADDR_BROADCAST),
        CAN_MAKE_ID(CAN_FUNC_HOMING, CAN_ADDR_BROADCAST),
        CAN_MAKE_ID(CAN_FUNC_LED, CAN_ADDR_BROADCAST)
    };

    // const uint32_t starts[] = {
    //     0x000U,
    //     0x000U,
    //     0x000U,
    //     0x000U
    // };
    // const uint32_t ends[] = {
    //     0x7FFU,
    //     0x7FFU,
    //     0x7FFU,
    //     0x7FFU
    // };


    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_RANGE;
    for (index = 0U; index < 4U; index++)
    {
        filter.FilterIndex = index;
        filter.FilterConfig = (index == 0U)
                            ? FDCAN_FILTER_TO_RXFIFO1_HP
                            : FDCAN_FILTER_TO_RXFIFO0;
        filter.FilterID1 = starts[index];
        filter.FilterID2 = ends[index];
        if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
        {
            Error_Handler();
        }
    }

    /* Reject all non-matching standard/extended frames and remote frames */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                     FDCAN_REJECT, //FDCAN_ACCEPT_IN_RX_FIFO0,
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
    FDCAN_TxHeaderTypeDef tx_header = {0};
    uint8_t tx_data[CAN_MAX_PAYLOAD_SIZE] = {0};

    if ((std_id > CAN_STD_ID_MASK) || (len > CAN_MAX_PAYLOAD_SIZE))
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

    tx_header.Identifier = std_id;
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = BytesToDLC(len);
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_ON;
    tx_header.FDFormat = FDCAN_FD_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0U;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_data);
}

/**
  * @brief  Retrieve and queue valid commands from an Rx FIFO.
  * @param  RxFifo FDCAN receive FIFO.
  * @retval None
  */
void FDCAN_Receive_Msg(uint32_t RxFifo)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[CAN_MAX_PAYLOAD_SIZE];

    if ((RxFifo != FDCAN_RX_FIFO0) && (RxFifo != FDCAN_RX_FIFO1))
    {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, RxFifo) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, RxFifo, &rx_header, rx_data) != HAL_OK)
        {
            return;
        }

        if ((rx_header.IdType != FDCAN_STANDARD_ID) ||
            (rx_header.RxFrameType != FDCAN_DATA_FRAME))
        {
            continue;
        }

        uint8_t address = CAN_GET_ADDR(rx_header.Identifier);
        uint32_t function = CAN_GET_FUNC(rx_header.Identifier);
        if ((address != CAN_ADDR_BROADCAST) &&
            ((g_node_addr == CAN_ADDR_RASP) || (address != g_node_addr)))
        {
            continue;
        }
        uint8_t len = DLCToBytes(rx_header.DataLength);
        if (len > CAN_MAX_PAYLOAD_SIZE)
        {
            len = CAN_MAX_PAYLOAD_SIZE;
        }

        uint32_t primask = __get_PRIMASK();
        __disable_irq();

       if (rx_count < CAN_RX_QUEUE_LENGTH)
        {
            CANFD_Frame_t *slot = &rx_queue[rx_head];
            slot->func = function;
            slot->addr = address;
            slot->len = len;
            if (len > 0U)
            {
                memcpy(slot->data, rx_data, len);
            }
            rx_head = (uint8_t)((rx_head + 1U) % CAN_RX_QUEUE_LENGTH);
            rx_count++;
        }

        if (primask == 0U)
        {
            __enable_irq();
        }
    }
}
/**
  * @brief  Read the next validated command, prioritizing an emergency stop.
  * @param  command Destination command structure.
  * @retval true A command was read; false when no command is pending.
  */
bool FDCAN_Next_Frame(CANFD_Frame_t *frame)
{
    bool available = false;

    if (frame == NULL)
    {
        return false;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (rx_count > 0U)
    {
        *frame = rx_queue[rx_tail];
        rx_tail = (uint8_t)((rx_tail + 1U) % CAN_RX_QUEUE_LENGTH);
        rx_count--;
        available = true;
    }

    if (primask == 0U)
    {
        __enable_irq();
    }

    return available;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((hfdcan == &hfdcan1) &&
        ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U))
    {
        FDCAN_Receive_Msg(FDCAN_RX_FIFO0);
    }
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    if ((hfdcan == &hfdcan1) &&
        ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != 0U))
    {
        FDCAN_Receive_Msg(FDCAN_RX_FIFO1);
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((hfdcan == &hfdcan1) && ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U))
    {
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    }
}