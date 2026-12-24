#ifndef CANFD_LED_H
#define CANFD_LED_H

#include <stdint.h>

/**
 * @brief Applies an LED command from a CAN-FD payload.
 * @param payload Payload containing one LED command byte.
 * @param len Payload length in bytes.
 * @return @c CAN_ACK_OK on success or @c CAN_ACK_INVALID_PARAM for invalid input.
 */
uint8_t CANFD_Led_Handle(const uint8_t *payload, uint8_t len);

/**
 * @brief Advances the non-blocking LED blink pattern when its interval elapses.
 */
void CANFD_Led_Process(void);

#endif /* CANFD_LED_H */
 