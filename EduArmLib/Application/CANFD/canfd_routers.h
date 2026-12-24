#ifndef CANFD_ROUTERS_H
#define CANFD_ROUTERS_H

#include "canfd_protocol.h"

/**
 * @brief Dispatches a received CAN-FD frame to the handler for its function.
 *
 * Sends an acknowledgement when the handler returns a status other than
 * @c CAN_ACK_NONE. Unknown functions and null frames are ignored.
 *
 * @param frame Frame to dispatch; may be @c NULL.
 */
void CANFD_Routes(const CANFD_Frame_t *frame);


void CANFD_Routes_Process();

#endif /* CANFD_ROUTERS_H */