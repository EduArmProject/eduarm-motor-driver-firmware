/**
  ******************************************************************************
  * @file    pid.h
  * @author  Samuel_D
  * @brief   EduArm position PID: angle error -> speed setpoint.
  *
  * @details Everything PID-related lives in this file and pid.c, and
  *          nowhere else. The motion module (canfd_motion.c) only calls
  *          it: setpoint = target joint angle, measurement = encoder
  *          joint angle, output = commanded joint speed in deg/s,
  *          clamped by the limits set with PID_Set_Output_Limits()
  *          (MOVE frame speed and step frequency limit).
  *
  *          Implementation choices, simple and defensible:
  *          - derivative on measurement, not on error: a setpoint
  *            change mid-move produces no spike;
  *          - anti-windup by conditional integration: no integration
  *            while the output is saturated in the direction of the
  *            error;
  *          - dt guard: a zero, negative or abnormally large dt never
  *            divides and never makes the integral blow up.
  ******************************************************************************
  */

#ifndef PID_H
#define PID_H

#include <stdbool.h>

/**
  * @brief PID instance.
  */
typedef struct {
    float kp;                   /**< Proportional gain (output / error). */
    float ki;                   /**< Integral gain (output / (error.s)). */
    float kd;                   /**< Derivative gain (output / (error/s)). */
    float integrale;            /**< Accumulated error integral (error.s). */
    float erreur_precedente;    /**< Error from the previous computation. */
    float mesure_precedente;    /**< Previous measurement (derivative on measurement). */
    float sortie_min;           /**< Lower output bound. */
    float sortie_max;           /**< Upper output bound. */
    float derniere_sortie;      /**< Last computed output, after clamping. */
    bool  sature;               /**< true if the last output was clamped. */
    bool  initialise;           /**< true after the first computation (derivative valid). */
} PID;

/**
  * @brief  Initialise a PID and reset its state to zero.
  * @param  p  PID instance.
  * @param  kp Proportional gain.
  * @param  ki Integral gain.
  * @param  kd Derivative gain.
  * @note   Default output limits: -1e9..+1e9 (effectively none).
  *         Set the real limits with PID_Set_Output_Limits().
  */
void PID_Init(PID *p, float kp, float ki, float kd);

/**
  * @brief  Former name of PID_Init(), kept for existing code.
  * @param  p  PID instance.
  * @param  kp Proportional gain.
  * @param  ki Integral gain.
  * @param  kd Derivative gain.
  */
void PID_Vitesse_Init(PID *p, float kp, float ki, float kd);

/**
  * @brief  Set the PID output bounds.
  * @param  p   PID instance.
  * @param  min Lower bound (e.g. -max speed in deg/s).
  * @param  max Upper bound (e.g. +max speed in deg/s).
  * @note   If min > max, the two are swapped. Anti-windup uses these
  *         bounds: set them before the first computation.
  */
void PID_Set_Output_Limits(PID *p, float min, float max);

/**
  * @brief  Reset the PID state to zero (integral, history, saturation).
  * @param  p PID instance.
  * @note   Call on every new setpoint, STOP, DISABLE and fault, so as
  *         not to restart with an integral from a previous move.
  *         Gains and limits are kept.
  */
void PID_Reset(PID *p);

/**
  * @brief  Compute the PID command.
  * @param  pid      PID instance.
  * @param  consigne Target value (joint angle in degrees).
  * @param  mesure   Measured value (encoder joint angle in degrees).
  * @param  dt       Sampling period in seconds.
  * @retval Command clamped to the output limits (speed in deg/s).
  * @note   dt <= 0: returns the last output without updating anything.
  *         dt > 0.1 s: clamped to 0.1 s for the integral and the
  *         derivative, since a huge dt means a blocked loop, not
  *         genuinely slow sampling.
  */
float PID_Calculer_Commande(PID *pid, float consigne, float mesure, float dt);

#endif /* PID_H */
