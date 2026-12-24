#include "canfd_init.h"
#include "canfd_tx.h"

uint8_t motor_add = 0U;

static AS5047_t encoder;
static TMC2209_t motor;

static uint8_t ready_mask = 0U;

static SPI_HandleTypeDef *s_hspi;
static UART_HandleTypeDef *s_huart;
static TIM_HandleTypeDef *s_step_timer;

/**
 * @brief Reads the node address from DIP switches, retrying briefly if unset.
 * @return @c true if a nonzero node address was read; otherwise @c false.
 */
static bool Init_Address(void)
{
    uint32_t start = HAL_GetTick();

    motor_add = Read_DIP_Switches();
    while ((motor_add == 0U) && ((HAL_GetTick() - start) < 1000U))
    {
        HAL_Delay(10U);
        motor_add = Read_DIP_Switches();
    }
    return motor_add != 0U;
}

/**
 * @brief Initializes and checks the TMC2209 motor driver.
 * @return @c true if initialization and UART communication succeed.
 */
static bool Init_Motor(void)
{
    return TMC2209_Init(&motor, s_huart,
                        MOTOR_EN_GPIO_Port, MOTOR_EN_Pin,
                        MOTOR_DIR_GPIO_Port, MOTOR_DIR_Pin,
                        s_step_timer, TIM_CHANNEL_2)
           && TMC2209_Check_UART(&motor);
}

/**
 * @brief Initializes the AS5047 encoder and checks its diagnostic status.
 * @return @c true if the encoder passes diagnostics.
 */
static bool Init_Encoder(void)
{
    AS5047_Init(&encoder, s_hspi, SPI_CS_GPIO_Port, SPI_CS_Pin);
    return AS5047_Diagnostic(&encoder);
}

/* ---------- RE-INIT one or more component in same time ---------- */

typedef struct
{
    uint8_t mask;
    bool (*init)(void);
} Component_t;

static const Component_t components[] = {
    { CAN_HEALTH_UART_TMC_OK, Init_Motor   },
    { CAN_HEALTH_ENCODER_OK,  Init_Encoder },
};

#define COMPONENT_COUNT (sizeof(components) / sizeof(components[0]))

/**
 * @brief Reinitializes the selected hardware components and updates health bits.
 * @param mask Health bits identifying components to initialize.
 * @return Mask of component bits whose initialization failed.
 */
static uint8_t Init_Components(uint8_t mask)
{
    uint8_t failed = 0U;

    for (uint32_t i = 0U; i < COMPONENT_COUNT; i++)
    {
        const uint8_t bit = components[i].mask;

        if ((mask & bit) == 0U)
        {
            continue;
        }

        ready_mask &= (uint8_t)~bit;
        if (components[i].init())
        {
            ready_mask |= bit;
        }
        else
        {
            failed |= bit;
            if (bit == CAN_HEALTH_UART_TMC_OK)
            {
                HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
            }
        }
    }
    return failed;
}

/**
 * @brief Checks whether all requested component health bits are set.
 * @param mask Health bits that must be set.
 * @return @c true if all requested components are ready.
 */
bool Init_IsReady(uint8_t mask)
{
    return (ready_mask & mask) == mask;
}


bool Init_All(SPI_HandleTypeDef *hspi,
                    UART_HandleTypeDef *huart,
                    TIM_HandleTypeDef *step_timer)
{
    s_hspi = hspi;
    s_huart = huart;
    s_step_timer = step_timer;

    if (!Init_Address())
    {
        return false;
    }
    FDCAN_Init(motor_add);
    ready_mask |= CAN_HEALTH_DIP_OK | CAN_HEALTH_FDCAN_OK;


    (void)Init_Components(CAN_HEALTH_UART_TMC_OK | CAN_HEALTH_ENCODER_OK);

    return true;
}


TMC2209_t *GetMotor(void)
{
    return &motor;
}

AS5047_t *GetEncoder(void)
{
    return &encoder;
}

uint8_t GetHealth(void)
{
    return ready_mask;
}


uint8_t CANFD_Init_Handle(const CANFD_Frame_t *frame)
{
    if (frame->len != CAN_DLC_INIT)
    {
        return CAN_ACK_INVALID_PARAM;
    }

    switch (frame->data[0])
    {
        case CAN_INIT_REINIT_SENSORS:
            return (Init_Components(CAN_HEALTH_UART_TMC_OK |
                                    CAN_HEALTH_ENCODER_OK) == 0U)
                 ? CAN_ACK_OK : CAN_ACK_AXIS_FAULT;

        case CAN_INIT_CLEAR_FAULTS:
             return  CAN_ACK_AXIS_FAULT; // Clear faults later

        case CAN_INIT_GET_INFO:
        {
            const uint8_t info[4] = {
                (uint8_t)(EDUARM_PROTO_VERSION & 0xFFU),
                (uint8_t)(EDUARM_PROTO_VERSION >> 8),
                (uint8_t)(EDUARM_FW_VERSION & 0xFFU),
                (uint8_t)(EDUARM_FW_VERSION >> 8)
            };
            CANFD_Send_AckData(CAN_FUNC_INIT, info, sizeof(info));
            return CAN_ACK_NONE;
        }

        case CAN_INIT_SW_RESET:
            CANFD_Reboot(CAN_FUNC_INIT);
            return CAN_ACK_NONE;

        default:
            return CAN_ACK_INVALID_PARAM;
    }
}