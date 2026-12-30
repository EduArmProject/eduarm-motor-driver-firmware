/**
  ******************************************************************************
  * @file    canfd_tx.c
  * @brief   CAN-FD transmissions from the motor node: see canfd_tx.h.
  ******************************************************************************
  */

#include "canfd_tx.h"
#include <stddef.h>
#include <string.h>
#include "canfd_debug.h"
#include "canfd_init.h"
#include "canfd_motion.h"
#include "canfd_payload.h"
#include "canfd_protocol.h"
#include "main.h"

#define HEARTBEAT_PERIOD_MS 1000U
#define HEALTH_ALL_OK (CAN_HEALTH_FDCAN_OK | CAN_HEALTH_UART_TMC_OK | \
                       CAN_HEALTH_DIP_OK | CAN_HEALTH_ENCODER_OK)

bool CANFD_Send_Ack(uint32_t func, uint8_t status)
{
    const uint8_t ack[CAN_DLC_ACK] = { CAN_GET_FUNC_CODE(func), status };
    return FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_ACK, FDCAN_NodeAddress()),
                          ack, CAN_DLC_ACK) == HAL_OK;
}

bool CANFD_Send_AckData(uint32_t func, const uint8_t *data, uint8_t len)
{
    uint8_t ack[CAN_DLC_ACK_CONFIG] = {0};

    if ((data == NULL) || (len > CAN_ACK_DATA_MAX))
    {
        return false;
    }
    ack[0] = CAN_GET_FUNC_CODE(func);
    ack[1] = CAN_ACK_OK;
    memcpy(&ack[CAN_ACK_HEADER_SIZE], data, len);

    return FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_ACK, FDCAN_NodeAddress()),
                          ack, CAN_DLC_ACK_CONFIG) == HAL_OK;
}

bool CANFD_Send_AlerteCode(uint8_t fault_code)
{
#if CAN_ALERTE_WITH_FAULT_CODE
    return FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_ALERTE, FDCAN_NodeAddress()),
                          &fault_code, CAN_DLC_ALERTE_FAULT) == HAL_OK;
#else
    (void)fault_code;
    return FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_ALERTE, FDCAN_NodeAddress()),
                          NULL, CAN_DLC_ALERTE) == HAL_OK;
#endif
}

bool CANFD_Send_Alerte(void)
{
    return CANFD_Send_AlerteCode(CAN_FAULT_CODE_NONE);
}

bool CANFD_Send_DriverState(void)
{
    const uint8_t health = GetHealth();
    return FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_DRIVER_STATE,
                                      FDCAN_NodeAddress()),
                          &health, CAN_DLC_DRIVER_STATE) == HAL_OK;
}

bool CANFD_Send_PositionReport(int32_t measured_mdeg, int32_t target_mdeg,
                               uint8_t phase)
{
    uint8_t payload[CAN_DLC_POSITION_REPORT] = {0};

    Write_I32(&payload[0], measured_mdeg);
    Write_I32(&payload[4], target_mdeg);
    payload[8] = phase;
    /* Bytes[9..11] reserved, always 0. */

    return FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_POSITION_REPORT,
                                      FDCAN_NodeAddress()),
                          payload, CAN_DLC_POSITION_REPORT) == HAL_OK;
}

void CANFD_Reboot(uint32_t func, bool send_ack)
{
    if (send_ack && CANFD_Send_Ack(func, CAN_ACK_OK))
    {
        /* Wait for the ACK to actually be sent, bounded to 50 ms. */
        uint32_t start = HAL_GetTick();
        while (!FDCAN_TxQueue_IsEmpty() &&
               ((HAL_GetTick() - start) < 50U))
        {
        }
    }
    NVIC_SystemReset();
    while (1)
    {
    }
}

void CANFD_Telemetry_Process(void)
{
#if (DEBUG_DISABLE_HEARTBEAT == 1)
    return; /* bench debug: quiet bus, reports/alerts still sent */
#else
    static uint32_t next_due_ms = 0U;
    static bool started = false;
    uint32_t now = HAL_GetTick();

    if (!started)
    {
        /* Phase offset by address: the 6 axes do not transmit together. */
        started = true;
        next_due_ms = now + HEARTBEAT_PERIOD_MS +
                      ((uint32_t)FDCAN_NodeAddress() * 100U);
        return;
    }
    if ((int32_t)(now - next_due_ms) < 0)
    {
        return;
    }
    next_due_ms = now + HEARTBEAT_PERIOD_MS;

    /* Heartbeat only when healthy AND not in motion fault: a faulted
     * axis must show up as DRIVER_STATE, not as a healthy heartbeat. */
    if ((GetHealth() == HEALTH_ALL_OK) &&
        (CANFD_Motion_State() != CAN_MOTION_STATE_FAULT))
    {
        (void)FDCAN_Send_Msg(CAN_MAKE_ID(CAN_FUNC_HEARTBEAT,
                                         FDCAN_NodeAddress()),
                             NULL, CAN_DLC_HEARTBEAT);
    }
    else
    {
        (void)CANFD_Send_DriverState();
    }
#endif
}
