/**
  ******************************************************************************
  * @file    canfd_routers.h
  * @brief   EduArm CAN-FD command router.
  ******************************************************************************
  */

#ifndef CANFD_ROUTERS_H
#define CANFD_ROUTERS_H

#include <stdint.h>
#include "canfd_protocol.h"

/**
  * @brief Dispatches a received CAN-FD frame to the handler for its function.
  *
  * Sends an acknowledgement when the handler returns a status other than
  * @c CAN_ACK_NONE, in unicast only: broadcast commands are never
  * acknowledged. Unknown functions are counted, not silently ignored.
  *
  * @param frame Frame to dispatch; may be @c NULL.
  */
void CANFD_Routes(const CANFD_Frame_t *frame);

/**
  * @brief Non-blocking periodic processes: LED, motion, telemetry.
  */
void CANFD_Routes_Process(void);

/** @brief Number of unknown-function frames received and ignored. */
uint32_t CANFD_Routes_UnknownCount(void);


#endif /* CANFD_ROUTERS_H */
