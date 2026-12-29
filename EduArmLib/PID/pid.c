/**
  ******************************************************************************
  * @file    pid.c
  * @author  Samuel_D
  * @brief   EduArm position PID: see pid.h for the contract.
  ******************************************************************************
  */

#include "pid.h"
#include <stddef.h>

/** @brief Maximum dt taken into account, in seconds (see pid.h). */
#define PID_DT_MAX_S 0.1f

static float PID_Clamp(float value, float min, float max)
{
    if (value > max)
    {
        return max;
    }
    if (value < min)
    {
        return min;
    }
    return value;
}

void PID_Init(PID *p, float kp, float ki, float kd)
{
    if (p == NULL)
    {
        return;
    }
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->sortie_min = -1.0e9f;
    p->sortie_max = 1.0e9f;
    PID_Reset(p);
}

void PID_Vitesse_Init(PID *p, float kp, float ki, float kd)
{
    PID_Init(p, kp, ki, kd);
}

void PID_Set_Output_Limits(PID *p, float min, float max)
{
    if (p == NULL)
    {
        return;
    }
    if (min > max)
    {
        float tmp = min;
        min = max;
        max = tmp;
    }
    p->sortie_min = min;
    p->sortie_max = max;
}

void PID_Reset(PID *p)
{
    if (p == NULL)
    {
        return;
    }
    p->integrale = 0.0f;
    p->erreur_precedente = 0.0f;
    p->mesure_precedente = 0.0f;
    p->derniere_sortie = 0.0f;
    p->sature = false;
    p->initialise = false;
}

float PID_Calculer_Commande(PID *pid, float consigne, float mesure, float dt)
{
    float erreur;
    float derivee;
    float sortie_brute;
    float sortie;
    bool  integration_utile;

    if (pid == NULL)
    {
        return 0.0f;
    }
    if (dt <= 0.0f)
    {
        return pid->derniere_sortie;
    }
    if (dt > PID_DT_MAX_S)
    {
        dt = PID_DT_MAX_S;
    }

    erreur = consigne - mesure;

    /* Derivative on measurement: no spike when the setpoint changes. */
    if (pid->initialise)
    {
        derivee = -(mesure - pid->mesure_precedente) / dt;
    }
    else
    {
        derivee = 0.0f;
        pid->initialise = true;
    }

    /*
     * Anti-windup by conditional integration: first compute the output
     * with the candidate integral, and keep the integration only if it
     * does not push further into saturation.
     */
    {
        float integrale_candidate = pid->integrale + erreur * dt;

        /* Hard bound on the integral, consistent with the output limits:
         * the ki * integrale term alone cannot exceed the output
         * full scale. */
        if (pid->ki > 0.0f)
        {
            float integrale_max = pid->sortie_max / pid->ki;
            float integrale_min = pid->sortie_min / pid->ki;
            integrale_candidate = PID_Clamp(integrale_candidate,
                                            integrale_min, integrale_max);
        }

        sortie_brute = pid->kp * erreur
                     + pid->ki * integrale_candidate
                     + pid->kd * derivee;
        sortie = PID_Clamp(sortie_brute, pid->sortie_min, pid->sortie_max);

        integration_utile = (sortie == sortie_brute)
            || ((sortie_brute > pid->sortie_max) && (erreur < 0.0f))
            || ((sortie_brute < pid->sortie_min) && (erreur > 0.0f));
        if (integration_utile)
        {
            pid->integrale = integrale_candidate;
        }
        else
        {
            /* Output recomputed with the old integral, to stay
             * consistent with the state actually kept. */
            sortie_brute = pid->kp * erreur
                         + pid->ki * pid->integrale
                         + pid->kd * derivee;
            sortie = PID_Clamp(sortie_brute, pid->sortie_min, pid->sortie_max);
        }
    }

    pid->sature = (sortie != sortie_brute);
    pid->erreur_precedente = erreur;
    pid->mesure_precedente = mesure;
    pid->derniere_sortie = sortie;
    return sortie;
}
