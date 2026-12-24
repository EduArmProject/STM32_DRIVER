#ifndef CANFD_INIT_H
#define CANFD_INIT_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"
#include "canfd_protocol.h"
#include "as5047.h"
#include "tmc2209.h"
#include "board_io.h"

/**
 * @brief Initializes node addressing, FDCAN, and hardware component interfaces.
 * @param hspi SPI handle used by the encoder.
 * @param huart UART handle used by the motor driver.
 * @param step_timer Timer handle used to generate motor steps.
 * @return @c false if no valid DIP-switch node address is available; otherwise @c true.
 */
bool Init_All(SPI_HandleTypeDef *hspi,
                    UART_HandleTypeDef *huart,
                    TIM_HandleTypeDef *step_timer);

/**
 * @brief Checks whether all requested health-mask components are ready.
 * @param mask Health bits that must be set.
 * @return @c true if every requested bit is set; otherwise @c false.
 */
bool Init_IsReady(uint8_t mask);

/**
 * @brief Handles an INIT command, including reinitialization and info requests.
 * @param frame INIT request frame.
 * @return CAN acknowledgement status, or @c CAN_ACK_NONE if handled separately.
 */
uint8_t CANFD_Init_Handle(const CANFD_Frame_t *frame);

/** @brief Node address read from the hardware DIP switches. */
extern uint8_t motor_add;

/**
 * @brief Gets the motor-driver instance managed by the configuration module.
 * @return Pointer to the motor-driver instance.
 */
TMC2209_t *GetMotor(void);

/**
 * @brief Gets the encoder instance managed by the configuration module.
 * @return Pointer to the encoder instance.
 */
AS5047_t *GetEncoder(void);

/**
 * @brief Gets the current component health mask.
 * @return Bit mask of initialized and healthy components.
 */
uint8_t GetHealth(void);
#endif /* CANFD_CONFIG_H */
 