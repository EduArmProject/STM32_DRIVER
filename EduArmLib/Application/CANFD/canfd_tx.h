#ifndef CANFD_TX_H
#define CANFD_TX_H

#include <stdint.h>

/**
 * @brief Sends a two-byte acknowledgement for a CAN-FD function.
 * @param func Function identifier being acknowledged.
 * @param status Acknowledgement status code.
 */
void CANFD_Send_Ack(uint32_t func, uint8_t status);

/**
 * @brief Sends an acknowledgement containing response data.
 * @param func Function identifier being acknowledged.
 * @param data Response bytes to append after the function and status.
 * @param len Number of response bytes; must fit in the ACK payload.
 */
void CANFD_Send_AckData(uint32_t func, const uint8_t *data,
                        uint8_t len);

/**
 * @brief Sends an alert frame from this motor node.
 */
void CANFD_Send_Alerte(void);

/**
 * @brief Sends the current driver health mask.
 */
void CANFD_Send_DriverState(void);

/**
 * @brief Acknowledges a reboot request and resets the MCU.
 * @param func Function identifier of the reboot request.
 */
void CANFD_Reboot(uint32_t func);

/**
 * @brief Sends periodic heartbeat telemetry or driver health status.
 */
void CANFD_Telemetry_Process(void);

#endif /* CANFD_TX_H */