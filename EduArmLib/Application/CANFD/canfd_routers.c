/**
  ******************************************************************************
  * @file    canfd_routers.c
  * @brief   EduArm CAN-FD command router: simple dispatch switch,
  *          handlers that validate and return a named ACK status.
  * @details ACK in unicast only, never in broadcast: a broadcast STOP or
  *          MOVE does not produce 6 ACKs. CONFIG and SAVE_RELOAD are not
  *          yet implemented: they return
  *          CAN_ACK_NOT_IMPLEMENTED in unicast instead of silence.
  ******************************************************************************
  */

#include "canfd_routers.h"
#include <stddef.h>
#include "canfd_defs.h"
#include "canfd_init.h"
#include "canfd_led.h"
#include "canfd_motion.h"
#include "canfd_tx.h"
#include "canfd_debug.h"
#include "canfd_protocol.h"

static uint32_t unknown_count = 0U;

uint32_t CANFD_Routes_UnknownCount(void)
{
    return unknown_count;
}

void CANFD_Routes(const CANFD_Frame_t *frame)
{
    uint8_t status;

    if (frame == NULL)
    {
        return;
    }

#if (DEBUG_RX_LED_FLASH == 1)
    CANFD_Led_RxActivity(); /* both LEDs flash: a frame was received */
#endif

#if (DEBUG_EXECUTE_ANY_ADDRESS == 0)
    /* Execution gate: own address or broadcast only. In
     * ACCEPT_ALL_TRAME debug, other axes' frames reach this point
     * (seen, counted, flashed) but are never executed. */
    if ((frame->addr != CAN_ADDR_BROADCAST) &&
        (frame->addr != FDCAN_NodeAddress()))
    {
        return;
    }
#endif

    switch (frame->func)
    {
        case CAN_FUNC_STOP:        status = CANFD_Stop_Handle(frame);                  break;
        case CAN_FUNC_DISABLE:     status = CANFD_Disable_Handle(frame);               break;
        case CAN_FUNC_INIT:        status = CANFD_Init_Handle(frame);                  break;
        case CAN_FUNC_ENABLE:      status = CANFD_Enable_Handle(frame);                break;
        case CAN_FUNC_MOVE:        status = CANFD_Move_Handle(frame);                  break;
        case CAN_FUNC_HOMING:      status = CANFD_Homing_Handle(frame);                break;
        case CAN_FUNC_LED:         status = CANFD_Led_Handle(frame->data, frame->len); break;
        case CAN_FUNC_CONFIG:      /* hard-coded config, not modifiable */
            status = (frame->len == CAN_DLC_CONFIG)
                   ? CAN_ACK_NOT_IMPLEMENTED : CAN_ACK_INVALID_PARAM;
            break;
        case CAN_FUNC_SAVE_RELOAD: /* not yet implemented */
            status = (frame->len == CAN_DLC_SAVE_RELOAD)
                   ? CAN_ACK_NOT_IMPLEMENTED : CAN_ACK_INVALID_PARAM;
            break;
        default:
            unknown_count++; /* seen, counted, never executed */
            return;
    }

    if ((status != CAN_ACK_NONE) &&
        ((frame->addr != CAN_ADDR_BROADCAST) ||
         (DEBUG_ACK_BROADCAST == 1)))
    {
        (void)CANFD_Send_Ack(frame->func, status);
    }
}

void CANFD_Routes_Process(void)
{
    CANFD_Led_Process();
    CANFD_Motion_Process();
    CANFD_Telemetry_Process();
}
