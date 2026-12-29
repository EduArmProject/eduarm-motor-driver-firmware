/**
  ******************************************************************************
  * @file    canfd_tx.h
  * @brief   CAN-FD transmissions from the motor node: ACK, alert, telemetry,
  *          position report.
  ******************************************************************************
  */

#ifndef CANFD_TX_H
#define CANFD_TX_H

#include <stdbool.h>
#include <stdint.h>

/**
  * @brief Sends the 2-byte ACK [function, status] for a unicast command.
  * @param func   Acknowledged function (0x400 form; code 0x40 is extracted).
  * @param status Named CAN_ACK_* status.
  * @retval true Frame queued for TX.
  */
bool CANFD_Send_Ack(uint32_t func, uint8_t status);

/**
  * @brief Sends a DLC 48 data ACK: [function, status, data...].
  * @param func Acknowledged function.
  * @param data Data to place starting at byte 2.
  * @param len  Number of data bytes, at most CAN_ACK_DATA_MAX.
  * @retval true Frame queued for TX.
  */
bool CANFD_Send_AckData(uint32_t func, const uint8_t *data, uint8_t len);

/**
  * @brief Sends an ALERTE (0x020 + n) with a named fault code.
  * @param fault_code CAN_FAULT_CODE_* code.
  * @retval true Frame queued for TX.
  */
bool CANFD_Send_AlerteCode(uint8_t fault_code);

/** @brief ALERTE without code (compatibility). */
bool CANFD_Send_Alerte(void);

/** @brief Sends the health mask (DRIVER_STATE 0x040 + n). */
bool CANFD_Send_DriverState(void);

/**
  * @brief Sends a debug position report (0x050 + n, DLC 12).
  * @param measured_mdeg Measured angle in mdeg, joint angle after the gearbox
  *                      (motor angle if ARM_GEAR_RATIO is 1).
  * @param target_mdeg   Target angle in mdeg, same reference.
  * @param phase         0x00 before movement, 0x01 end of movement
  *                      (CAN_POSITION_PHASE_START / _END).
  * @retval true Frame queued for TX; false if the queue is full (the motion
  *         caller then keeps the report pending and retries).
  */
bool CANFD_Send_PositionReport(int32_t measured_mdeg, int32_t target_mdeg,
                               uint8_t phase);

/**
  * @brief Acknowledges (if requested), then resets the MCU.
  * @param func     Function of the reboot request.
  * @param send_ack true in unicast; false in broadcast (no ACK).
  */
void CANFD_Reboot(uint32_t func, bool send_ack);

/**
  * @brief Non-blocking periodic telemetry: heartbeat if health is complete,
  *        otherwise DRIVER_STATE, every 1 s, phase offset by address.
  */
void CANFD_Telemetry_Process(void);

#endif /* CANFD_TX_H */