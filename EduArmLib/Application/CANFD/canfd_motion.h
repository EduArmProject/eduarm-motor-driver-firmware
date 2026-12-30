/**
  ******************************************************************************
  * @file    canfd_motion.h
  * @brief   EduArm motion: STOP, DISABLE, ENABLE, MOVE, HOMING.
  *
  * @details Same style as the rest of the firmware: the router calls one
  *          handler per function, the handler validates the frame and
  *          returns a named ACK status (CAN_ACK_*), and a non-blocking
  *          process called on every loop iteration drives the motion.
  *          The PID lives in EduArmLib/PID/pid.c, the mechanics (ratio 30,
  *          256 microsteps, 250 kHz step limit) in arm_config.h.
  *
  *          Frame angles and speeds: desired joint angle after the
  *          gearbox, joint angular speed. With ratio 1
  *          (ARM_GEAR_RATIO, motor-only tests), these are the motor
  *          shaft angle and speed.
  *
  *          Motion without homing, for testing: MOVE is allowed without
  *          homing. The default reference is the encoder position at
  *          boot, which counts as joint zero; MOVE 90 degrees goes to
  *          +90 degrees from the boot position, it is not a repeated
  *          relative move (sending the same MOVE again does not move).
  *          A successful homing redefines zero.
  *
  *          Named states and transitions:
  *          - DISABLED: torque off (EN = 1), state at boot. ENABLE moves
  *            to ENABLED_IDLE if TMC and encoder are ready.
  *          - ENABLED_IDLE: holding torque, ready. MOVE moves to MOVING,
  *            HOMING moves to HOMING (or stays in ENABLED_IDLE for the
  *            current-zero mode), DISABLE moves to DISABLED.
  *          - MOVING: PID control in progress. A new MOVE changes the
  *            setpoint on the fly. Arrival, STOP: ENABLED_IDLE.
  *            DISABLE: DISABLED. Fault or timeout: FAULT.
  *          - HOMING: zero search in progress. Success: ENABLED_IDLE
  *            with homed reference. STOP: ENABLED_IDLE. Timeout or
  *            encoder fault: FAULT. MOVE during homing: rejected with
  *            CAN_ACK_BUSY.
  *          - FAULT: steps stopped, holding torque if the driver was
  *            enabled, alert emitted. ENABLE tries to clear the fault
  *            if the hardware responds, DISABLE moves to DISABLED. MOVE
  *            and HOMING are rejected with CAN_ACK_AXIS_FAULT.
  *          STOP is accepted in all states, including DISABLED
  *          (no effect, torque already off): an emergency stop must
  *          never be rejected. Its priority extraction from the RX queue
  *          is in FDCAN_Next_Frame() (canfd_protocol.c).
  *
  *          Debug position reports (0x050 + n, DLC 12, format in
  *          canfd_defs.h): emitted at start with the current angle
  *          before stepping, as soon as MOVE or HOMING is accepted, and
  *          at the end with the final measured angle, including on
  *          STOP, DISABLE, fault and timeout. In broadcast, each axis
  *          emits its report on its own ID.
  ******************************************************************************
  */

#ifndef CANFD_MOTION_H
#define CANFD_MOTION_H

#include <stdbool.h>
#include <stdint.h>
#include "canfd_protocol.h"

/**
  * @brief Initialize the motion module: DISABLED state, PID, boot
  *        reference read from the encoder if available.
  * @note  Call once after Init_All(). Does not move the motor and does
  *        not enable it: torque stays off until an ENABLE.
  */
void CANFD_Motion_Init(void);

/**
  * @brief Non-blocking motion process, call on every loop iteration.
  * @details Internally paced at ARM_MOTION_PERIOD_MS (5 ms): encoder
  *          read, PID, acceleration ramp, STEP frequency in continuous
  *          mode with no per-pulse interrupt, arrival, timeout, encoder
  *          fault and StallGuard detection. Also retries position
  *          reports and alerts whose TX queue was full.
  */
void CANFD_Motion_Process(void);

/**
  * @brief STOP handler (0x00, DLC 0): immediate step stop, setpoint and
  *        homing cancelled, PID reset, holding torque if the driver was
  *        enabled, end position report.
  * @param frame Received STOP frame.
  * @retval CAN_ACK_OK, or CAN_ACK_INVALID_PARAM if DLC is not 0.
  */
uint8_t CANFD_Stop_Handle(const CANFD_Frame_t *frame);

/**
  * @brief DISABLE handler (0x01, DLC 0): step stop and EN = 1, torque
  *        off, end position report if a motion was in progress.
  * @param frame Received DISABLE frame.
  * @retval CAN_ACK_OK, or CAN_ACK_INVALID_PARAM if DLC is not 0.
  */
uint8_t CANFD_Disable_Handle(const CANFD_Frame_t *frame);

/**
  * @brief ENABLE handler (0x23, DLC 0): EN = 0, holding torque.
  * @param frame Received ENABLE frame.
  * @retval CAN_ACK_OK; CAN_ACK_INVALID_PARAM if DLC is not 0;
  *         CAN_ACK_MOTOR_FAULT if the TMC is not ready;
  *         CAN_ACK_ENCODER_FAULT if the encoder is not ready.
  * @note  From FAULT, ENABLE acts as fault acknowledgement: it only
  *        succeeds if TMC and encoder respond.
  */
uint8_t CANFD_Enable_Handle(const CANFD_Frame_t *frame);

/**
  * @brief MOVE handler (0x40): go to the requested joint angle.
  * @details Unicast 0x400 + n, DLC 12: angle int32 mdeg, speed uint32
  *          mdeg/s, Imax uint16 mA, 2 padding bytes. Broadcast
  *          0x40F, DLC 64: 6 slots of 10 bytes, axis n reads slot
  *          (n - 1) * 10 (angle, speed, Imax, no padding).
  *          Angle = joint angle after gearbox (motor if ratio 1),
  *          speed = maximum joint speed of the move.
  *          Imax = 0 means do not change the current; otherwise IRUN is
  *          recomputed from ARM_TMC_CURRENT_FULL_SCALE_MA (to calibrate)
  *          and written to IHOLD_IRUN, IHOLD unchanged.
  *          Allowed without homing (boot reference). A MOVE during a
  *          MOVE changes the setpoint on the fly and emits a new start
  *          report.
  * @param frame Received MOVE frame.
  * @retval CAN_ACK_OK; CAN_ACK_INVALID_PARAM if length, zero speed or
  *         unreadable slot; CAN_ACK_INVALID_STATE if disabled;
  *         CAN_ACK_AXIS_FAULT if in fault; CAN_ACK_BUSY if homing in
  *         progress; CAN_ACK_ENCODER_FAULT / CAN_ACK_MOTOR_FAULT if the
  *         hardware is not ready.
  */
uint8_t CANFD_Move_Handle(const CANFD_Frame_t *frame);

/**
  * @brief HOMING handler (0x41, DLC 4): set the joint zero.
  * @details Byte[0] mode: 0x00 current zero (current position becomes
  *          zero, without moving), 0x01 StallGuard (moves to the hard
  *          stop, DIAG detection, thresholds in arm_config.h to validate
  *          on the bench), 0x02 encoder index (moves until the AS5047P
  *          raw value crosses zero, at most one motor turn). Byte[1]
  *          direction: 0x01 positive, 0xFF negative. Bytes[2..3] joint
  *          speed uint16 in mdeg/s (as MOVE, e.g. 20000 = 20 deg/s).
  *          Timeout ARM_HOMING_TIMEOUT_MS for the StallGuard and index
  *          modes.
  * @param frame Received HOMING frame.
  * @retval CAN_ACK_OK; CAN_ACK_INVALID_PARAM if mode, direction or speed
  *         invalid; CAN_ACK_INVALID_STATE if disabled;
  *         CAN_ACK_AXIS_FAULT if in fault; CAN_ACK_BUSY if a motion or
  *         homing is already in progress.
  */
uint8_t CANFD_Homing_Handle(const CANFD_Frame_t *frame);

/**
  * @brief Current motion state, CAN_MOTION_STATE_*.
  */
uint8_t CANFD_Motion_State(void);

/**
  * @brief true if the current reference comes from a successful homing,
  *        false if it is the boot reference.
  */
bool CANFD_Motion_IsHomed(void);

/**
 * @brief Clear a latched motion fault (INIT clear-faults command).
 * @retval CAN_ACK_OK if no fault or fault cleared (axis left
 *         DISABLED, explicit ENABLE required); CAN_ACK_ENCODER_FAULT
 *         or CAN_ACK_MOTOR_FAULT if the hardware is still not ready.
 */
uint8_t CANFD_Motion_ClearFault(void);

/**
  * @brief Call from the EXTI interrupt of the TMC2209 DIAG pin.
  * @note  Only sets a flag: the motion process handles it (end of
  *        StallGuard homing, or fault if moving). The
  *        HAL_GPIO_EXTI_Callback callback is provided by
  *        canfd_motion.c; if another file already defines it, remove
  *        the one in canfd_motion.c and call this function from the
  *        existing one.
  */
void CANFD_Motion_OnDiagIrq(void);

#endif /* CANFD_MOTION_H */
