/**
  ******************************************************************************
  * @file    canfd_debug.h
  * @brief   Bench debug switches for EduArm. ALL OFF by default.
  * @details Flip ONE switch to 1, rebuild, reflash, test, then put it
  *          back to 0 before any real arm run. Every switch below is a
  *          test aid, none of them belongs in a production build.
  ******************************************************************************
  */

#ifndef CANFD_DEBUG_H
#define CANFD_DEBUG_H

/**
 * @brief Accept every standard CAN ID (hardware filters 0x000..0x7FF
 *        and software address filter lifted) so reception can be
 *        checked without caring about function or address.
 *        Execution is NOT widened: a frame addressed to another axis
 *        is received, counted and flashed on the LEDs, but not run,
 *        unless DEBUG_EXECUTE_ANY_ADDRESS is also 1.
 *        The FD + BRS format check still applies (see
 *        DEBUG_ACCEPT_CLASSIC_CAN to lift that too).
 *        Risk: bus noise and other axes' telemetry fill the RX queue
 *        (STOP/DISABLE keep their reserved slots). Default: 0.
 */
#define ACCEPT_ALL_TRAME                0

/**
 * @brief Also EXECUTE frames addressed to another axis (1..6, not
 *        broadcast). Only meaningful with ACCEPT_ALL_TRAME = 1.
 *        Risk: this node obeys commands meant for another motor.
 *        Bench only, motor unloaded. Default: 0.
 */
#define DEBUG_EXECUTE_ANY_ADDRESS       0

/**
 * @brief Flash both LEDs (blue + green together, 100 ms) on every
 *        received frame, to confirm reception visually. The flash
 *        overrides the LED command state, which is restored after.
 *        Risk: none for the motor; LED command looks broken while on.
 *        Default: 0.
 */
#define DEBUG_RX_LED_FLASH              0

/**
 * @brief Disable the position PID: MOVE runs open loop at constant
 *        speed (frame speed, ramp still applied) and stops when the
 *        encoder crosses the target. Encoder fault and timeout still
 *        stop the axis. For testing the motor alone.
 *        Risk: overshoot at high speed, no correction of step loss.
 *        Default: 0.
 */
#define DEBUG_DISABLE_PID               0

/**
 * @brief Force the node address instead of reading the DIP switches.
 *        0 = use DIP (normal). 1..6 = forced address, DIP ignored.
 *        Risk: two boards with the same address on one bus.
 *        Default: 0.
 */
#define DEBUG_FORCE_NODE_ADDRESS        0

/**
 * @brief Also accept classic CAN frames and FD frames without BRS.
 *        For testing with a basic CAN adapter that cannot do FD+BRS.
 *        Risk: none on a bench bus; off-spec frames are executed.
 *        Default: 0.
 */
#define DEBUG_ACCEPT_CLASSIC_CAN        0

/**
 * @brief Send ACKs for broadcast commands too.
 *        Risk: 6 axes ACK at once, arbitration collisions on the bus.
 *        Single-board bench only. Default: 0.
 */
#define DEBUG_ACK_BROADCAST             0

/**
 * @brief Stop the 1 s heartbeat / driver-state telemetry, to keep the
 *        bus quiet while sniffing. Position reports and alerts stay.
 *        Risk: the Raspberry can no longer tell the node is alive.
 *        Default: 0.
 */
#define DEBUG_DISABLE_HEARTBEAT         0

/**
 * @brief Periodic position report period in ms (phase = end).
 *        0 = off (normal: reports only around moves).
 *        Example: 500 sends the measured angle twice per second.
 *        Risk: extra bus load, 12 bytes per period per axis.
 *        Default: 0.
 */
#define DEBUG_PERIODIC_POSITION_REPORT_MS 0

#endif /* CANFD_DEBUG_H */
