/**
  ******************************************************************************
  * @file    arm_config.h
  * @brief   Single point of mechanical and motion configuration for EduArm.
  ******************************************************************************
  */

#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

/**
  * @brief Gear ratio: motor turns per joint turn.
  *
  * 30.0f = 30:1 gearbox fitted (value confirmed on 26 December 2026).
  * 1.0f  = motor alone, for bench tests without the gearbox.
  */
#define ARM_GEAR_RATIO                  30.0f

/** @brief Motor full steps per shaft revolution (NEMA 17: 200). */
#define ARM_MOTOR_FULL_STEPS_PER_REV    200U

/**
  * @brief Microsteps per full step: 256, the TMC2209 maximum (MRES = 0).
  */
#define ARM_MICROSTEPS_PER_FULL_STEP    256U

/**
  * @brief Maximum STEP frequency allowed by the firmware, in Hz.
  */
#define TMC2209_MAX_STEP_FREQ_HZ        250000U

/** @brief Minimum STEP frequency generated; below it, stepping stops. */
#define TMC2209_MIN_STEP_FREQ_HZ        16U

/**
  * @brief Maximum achievable joint speed, in deg/s, derived from the
  *        step limit and the current ratio.
  */
#define ARM_JOINT_MAX_SPEED_DEG_S \
    ((float)TMC2209_MAX_STEP_FREQ_HZ * 360.0f / \
     (ARM_GEAR_RATIO * (float)ARM_MOTOR_FULL_STEPS_PER_REV * \
      (float)ARM_MICROSTEPS_PER_FULL_STEP))

/**
  * @brief Maximum joint acceleration of the ramp, in deg/s2.
  */
#define ARM_JOINT_ACCEL_DEG_S2          180.0f

/** @brief Motion process period (encoder read + PID), in ms. */
#define ARM_MOTION_PERIOD_MS            5U

/**
  * @brief Arrival tolerance on the target, in joint degrees.
  */
#define ARM_POSITION_TOLERANCE_DEG      0.05f
#define ARM_SETTLE_TICKS                3U

/**
  * @brief Position PID gains (output = joint speed in deg/s, error in
  */
#define ARM_PID_KP                      4.0f
#define ARM_PID_KI                      0.5f
#define ARM_PID_KD                      0.05f

/**
  * @brief Motor current full scale, in mA, used to convert the Imax
  *        field of MOVE frames into IRUN (0..31).
  */
/**
 * @brief Hard-coded TMC2209 defaults (CONFIG frame not implemented:
 *        these values are compiled in and cannot be changed over CAN).
 *        StealthChop on, run current 16/31, hold current 8/31, 256 microsteps, shaft direction normal.
 */
#define ARM_TMC_STEALTHCHOP_DEFAULT     1
#define ARM_TMC_RUN_CURRENT_DEFAULT     16U
#define ARM_TMC_HOLD_CURRENT_DEFAULT    8U

#define ARM_TMC_CURRENT_FULL_SCALE_MA   1770U

/**
  * @brief StallGuard4 thresholds for homing against a hard stop. TO BE
  *        VALIDATED ON THE BENCH.
  *
  * ARM_STALLGUARD_SGTHRS: SGTHRS threshold (0..255) written to the
  * TMC2209 at the start of a StallGuard homing. The higher it is, the
  * more sensitive the detection. 50 is a cautious starting point, not
  * a proven value: too sensitive = homing stops mid-travel, too low =
  * motor pushes against the hard stop until timeout.
  *
  * ARM_STALLGUARD_TCOOLTHRS: TCOOLTHRS speed threshold (in TMC clock
  * cycles per microstep, TSTEP register) below which StallGuard4 is
  * active. 0xFFFFF = active at all homing speeds used here.
  *
  * ARM_HOMING_TIMEOUT_MS: maximum duration of a StallGuard or index
  * homing before giving up with a TIMEOUT fault, so as never to push
  * indefinitely.
  */
#define ARM_STALLGUARD_SGTHRS           50U
#define ARM_STALLGUARD_TCOOLTHRS        0x000FFFFFU
#define ARM_HOMING_TIMEOUT_MS           30000U

/**
  * @brief Motor direction inversion: 0 = DIR high makes the encoder
  *        angle increase, 1 = the opposite.
  */
#define ARM_MOTOR_DIR_INVERT            0

/**
  * @brief Number of consecutive encoder read failures tolerated during
  *        a move before raising an ENCODER_FAULT.
  */
#define ARM_ENCODER_MAX_CONSEC_FAILURES 5U

#endif /* ARM_CONFIG_H */
