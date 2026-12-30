/**
  ******************************************************************************
  * @file    canfd_motion.c
  * @brief   EduArm motion: STOP, DISABLE, ENABLE, MOVE, HOMING.
  * @details See canfd_motion.h for the full contract (states, boot
  *          reference without homing, position reports, named statuses).
  *          Control loop: every 5 ms, encoder read, position PID
  *          (pid.c) whose output is a joint speed bounded by the frame
  *          and by the step limit, acceleration ramp, then STEP
  *          frequency in continuous mode with no per-pulse interrupt.
  ******************************************************************************
  */

#include "canfd_motion.h"
#include <stddef.h>
#include "arm_config.h"
#include "canfd_debug.h"
#include "canfd_defs.h"
#include "canfd_init.h"
#include "canfd_payload.h"
#include "canfd_tx.h"
#include "main.h"
#include "pid.h"

static uint8_t  motion_state = CAN_MOTION_STATE_DISABLED;
static bool     homed = false;
static bool     reference_valid = false;
static PID      pid;
static float    target_deg = 0.0f;
static float    speed_limit_deg_s = 0.0f;
static float    commanded_speed_deg_s = 0.0f; /* signed, after ramp */
static float    last_measured_deg = 0.0f;
static uint32_t motion_start_tick = 0U;
static uint32_t motion_timeout_ms = 0U;
static uint8_t  settle_ticks = 0U;
#if (DEBUG_DISABLE_PID == 1)
static float    prev_error_deg = 0.0f; /* open-loop crossing detection */
#endif
static uint8_t  encoder_failures = 0U;
static uint32_t last_process_tick = 0U;

static uint8_t  homing_mode = CAN_HOMING_CURRENT_ZERO;
static float    homing_speed_deg_s = 0.0f; /* signed */
static uint16_t homing_prev_raw = 0U;

static volatile bool diag_irq_flag = false;

/* Report or alert pending because the TX queue was full:
 * a single slot, retried at every process period. An end report
 * overwrites a pending start report, it matters more. */
static bool     report_pending = false;
static int32_t  pending_measured_mdeg = 0;
static int32_t  pending_target_mdeg = 0;
static uint8_t  pending_phase = CAN_POSITION_PHASE_END;
static bool     alerte_pending = false;
static uint8_t  pending_fault_code = CAN_FAULT_CODE_NONE;

static float Clamp_Float(float value, float min, float max)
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

static float Abs_Float(float value)
{
    return (value < 0.0f) ? -value : value;
}

static int32_t Deg_To_Mdeg(float deg)
{
    float mdeg = deg * 1000.0f;
    if (mdeg > 2147483000.0f)
    {
        return 2147483000;
    }
    if (mdeg < -2147483000.0f)
    {
        return -2147483000;
    }
    return (int32_t)(mdeg + ((mdeg >= 0.0f) ? 0.5f : -0.5f));
}

/* STEP frequency for a joint speed in deg/s (absolute value):
 * speed * ratio * full steps * microsteps / 360. */
static uint32_t Joint_Speed_To_Step_Freq(float speed_deg_s)
{
    float freq = Abs_Float(speed_deg_s) * ARM_GEAR_RATIO
               * (float)ARM_MOTOR_FULL_STEPS_PER_REV
               * (float)ARM_MICROSTEPS_PER_FULL_STEP / 360.0f;
    if (freq > (float)TMC2209_MAX_STEP_FREQ_HZ)
    {
        freq = (float)TMC2209_MAX_STEP_FREQ_HZ;
    }
    return (uint32_t)(freq + 0.5f);
}

/*
 * Read the encoder joint position into last_measured_deg.
 * Returns false if the SPI read failed. Also detects an encoder
 * re-init (INIT command) that cleared zero: the reference is then
 * invalidated, and a motion in progress will see failures up to fault.
 */
static bool Read_Position(void)
{
    AS5047_t *encoder = GetEncoder();

    if (reference_valid && !encoder->multiturn_initialized)
    {
        if ((motion_state == CAN_MOTION_STATE_MOVING) ||
            (motion_state == CAN_MOTION_STATE_HOMING))
        {
            return false;
        }
        reference_valid = false;
        homed = false;
    }

    AS5047_Update_MultiTurn(encoder);
    if (encoder->error_flag)
    {
        return false;
    }
    last_measured_deg = encoder->arm_angle_deg;
    return true;
}

/* Boot reference: the current position counts as joint zero. */
static bool Ensure_Reference(void)
{
    if (reference_valid)
    {
        return true;
    }
    if (!Read_Position())
    {
        return false;
    }
    AS5047_Set_Zero(GetEncoder());
    last_measured_deg = 0.0f;
    reference_valid = true;
    homed = false;
    return true;
}

static void Send_Report(uint8_t phase)
{
    int32_t measured_mdeg = Deg_To_Mdeg(last_measured_deg);
    int32_t target_mdeg = Deg_To_Mdeg(target_deg);

    if (!CANFD_Send_PositionReport(measured_mdeg, target_mdeg, phase))
    {
        report_pending = true;
        pending_measured_mdeg = measured_mdeg;
        pending_target_mdeg = target_mdeg;
        pending_phase = phase;
    }
}

static void Send_Alerte(uint8_t fault_code)
{
    if (!CANFD_Send_AlerteCode(fault_code))
    {
        alerte_pending = true;
        pending_fault_code = fault_code;
    }
}

static void Retry_Pending_Tx(void)
{
    if (report_pending &&
        CANFD_Send_PositionReport(pending_measured_mdeg, pending_target_mdeg,
                                  pending_phase))
    {
        report_pending = false;
    }
    if (alerte_pending && CANFD_Send_AlerteCode(pending_fault_code))
    {
        alerte_pending = false;
    }
}

/* Safe stop on asynchronous fault: steps off, named FAULT state,
 * end position report, alert with named fault code. */
static void Enter_Fault(uint8_t fault_code)
{
    TMC2209_Stop(GetMotor());
    PID_Reset(&pid);
    commanded_speed_deg_s = 0.0f;
    motion_state = CAN_MOTION_STATE_FAULT;
    Send_Report(CAN_POSITION_PHASE_END);
    Send_Alerte(fault_code);
}

/* Normal end or STOP/DISABLE of a motion: end report emitted
 * in the new state, with the final measured angle. */
static void Finish_Motion(uint8_t new_state)
{
    TMC2209_Stop(GetMotor());
    PID_Reset(&pid);
    commanded_speed_deg_s = 0.0f;
    motion_state = new_state;
    Send_Report(CAN_POSITION_PHASE_END);
}

/* Apply a signed joint speed to the driver, in continuous mode. */
static void Apply_Speed(float speed_deg_s)
{
    TMC2209_t *motor = GetMotor();
    uint32_t freq = Joint_Speed_To_Step_Freq(speed_deg_s);
    int8_t dir;

    if ((speed_deg_s == 0.0f) || (freq < TMC2209_MIN_STEP_FREQ_HZ))
    {
        TMC2209_Start_Continuous(motor, 0U);
        return;
    }
    dir = (speed_deg_s > 0.0f) ? 1 : -1;
#if ARM_MOTOR_DIR_INVERT
    dir = (int8_t)-dir;
#endif
    /* Direction only changes as the ramp crosses zero, at near-zero
     * frequency then: no abrupt reversal at full speed. */
    TMC2209_Set_Direction(motor, dir);
    TMC2209_Start_Continuous(motor, freq);
}

/* Acceleration ramp: the commanded speed moves toward the setpoint
 * with a slope limited to ARM_JOINT_ACCEL_DEG_S2. */
static float Ramp_Toward(float current, float desired, float dt_s)
{
    float max_delta = ARM_JOINT_ACCEL_DEG_S2 * dt_s;
    return current + Clamp_Float(desired - current, -max_delta, max_delta);
}

static uint8_t Check_Hardware_Ready(void)
{
    if (!Init_IsReady(CAN_HEALTH_UART_TMC_OK))
    {
        return CAN_ACK_MOTOR_FAULT;
    }
    if (!Init_IsReady(CAN_HEALTH_ENCODER_OK))
    {
        return CAN_ACK_ENCODER_FAULT;
    }
    return CAN_ACK_OK;
}

void CANFD_Motion_Init(void)
{
    motion_state = CAN_MOTION_STATE_DISABLED;
    homed = false;
    reference_valid = false;
    target_deg = 0.0f;
    commanded_speed_deg_s = 0.0f;
    last_process_tick = HAL_GetTick();
    diag_irq_flag = false;
    report_pending = false;
    alerte_pending = false;
    PID_Init(&pid, ARM_PID_KP, ARM_PID_KI, ARM_PID_KD);

    /* Boot reference: encoder position at startup = zero. The
     * motor stays disabled until an ENABLE. */
    if (Init_IsReady(CAN_HEALTH_ENCODER_OK))
    {
        (void)Ensure_Reference();
    }
}

uint8_t CANFD_Motion_State(void)
{
    return motion_state;
}

uint8_t CANFD_Motion_ClearFault(void)
{
    uint8_t ready;

    if (motion_state != CAN_MOTION_STATE_FAULT)
    {
        return CAN_ACK_OK; /* nothing to clear */
    }
    ready = Check_Hardware_Ready();
    if (ready != CAN_ACK_OK)
    {
        return ready; /* fault stays until the hardware answers again */
    }
    TMC2209_Stop(GetMotor());
    PID_Reset(&pid);
    commanded_speed_deg_s = 0.0f;
    diag_irq_flag = false;
    encoder_failures = 0U;
    /* Back to DISABLED, not enabled: an explicit ENABLE is required
     * before the axis can move again. */
    motion_state = CAN_MOTION_STATE_DISABLED;
    return CAN_ACK_OK;
}

bool CANFD_Motion_IsHomed(void)
{
    return homed;
}

void CANFD_Motion_OnDiagIrq(void)
{
    diag_irq_flag = true;
}

/*
 * HAL EXTI callback for the TMC2209 DIAG pin (PB14, rising edge).
 * If another file already defines HAL_GPIO_EXTI_Callback, remove this
 * function and call CANFD_Motion_OnDiagIrq() from the existing one.
 */
void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
    if (gpio_pin == MOTOR_DIAG_Pin)
    {
        CANFD_Motion_OnDiagIrq();
    }
}

uint8_t CANFD_Stop_Handle(const CANFD_Frame_t *frame)
{
    if ((frame == NULL) || (frame->len != CAN_DLC_STOP))
    {
        return CAN_ACK_INVALID_PARAM;
    }

    if ((motion_state == CAN_MOTION_STATE_MOVING) ||
        (motion_state == CAN_MOTION_STATE_HOMING))
    {
        (void)Read_Position(); /* final angle for the report */
        /* Holding torque: EN is left untouched. */
        Finish_Motion(CAN_MOTION_STATE_ENABLED_IDLE);
    }
    else
    {
        /* STOP accepted in all states, no effect if already stopped.
         * In FAULT, the fault still needs ENABLE or DISABLE to clear. */
        TMC2209_Stop(GetMotor());
        PID_Reset(&pid);
        commanded_speed_deg_s = 0.0f;
    }
    diag_irq_flag = false;
    return CAN_ACK_OK;
}

uint8_t CANFD_Disable_Handle(const CANFD_Frame_t *frame)
{
    bool was_active;

    if ((frame == NULL) || (frame->len != CAN_DLC_DISABLE))
    {
        return CAN_ACK_INVALID_PARAM;
    }

    was_active = (motion_state == CAN_MOTION_STATE_MOVING) ||
                 (motion_state == CAN_MOTION_STATE_HOMING);
    if (was_active)
    {
        (void)Read_Position();
    }
    TMC2209_Disable(GetMotor()); /* stops the steps and EN = 1, torque off */
    PID_Reset(&pid);
    commanded_speed_deg_s = 0.0f;
    motion_state = CAN_MOTION_STATE_DISABLED;
    diag_irq_flag = false;
    if (was_active)
    {
        Send_Report(CAN_POSITION_PHASE_END);
    }
    return CAN_ACK_OK;
}

uint8_t CANFD_Enable_Handle(const CANFD_Frame_t *frame)
{
    uint8_t ready;

    if ((frame == NULL) || (frame->len != CAN_DLC_ENABLE))
    {
        return CAN_ACK_INVALID_PARAM;
    }
    if ((motion_state == CAN_MOTION_STATE_ENABLED_IDLE) ||
        (motion_state == CAN_MOTION_STATE_MOVING) ||
        (motion_state == CAN_MOTION_STATE_HOMING))
    {
        return CAN_ACK_OK; /* already enabled: do not interrupt */
    }

    ready = Check_Hardware_Ready();
    if (ready != CAN_ACK_OK)
    {
        return ready;
    }
    if (!Ensure_Reference())
    {
        return CAN_ACK_ENCODER_FAULT;
    }
    TMC2209_Enable(GetMotor()); /* EN = 0 */
    PID_Reset(&pid);
    commanded_speed_deg_s = 0.0f;
    diag_irq_flag = false;
    motion_state = CAN_MOTION_STATE_ENABLED_IDLE;
    return CAN_ACK_OK;
}

uint8_t CANFD_Move_Handle(const CANFD_Frame_t *frame)
{
    const uint8_t *slot;
    int32_t angle_mdeg;
    uint32_t speed_mdeg_s;
    uint16_t imax_ma;
    uint8_t ready;
    float distance_deg;
    float timeout_s;

    if (frame == NULL)
    {
        return CAN_ACK_INVALID_PARAM;
    }
    if (frame->addr == CAN_ADDR_BROADCAST)
    {
        uint8_t node = FDCAN_NodeAddress();
        if ((frame->len != CAN_DLC_MOVE_BC) ||
            (node < CAN_ADDR_MIN) || (node > CAN_ADDR_MAX))
        {
            return CAN_ACK_INVALID_PARAM;
        }
        slot = &frame->data[(node - 1U) * CAN_MOVE_SLOT_SIZE];
    }
    else
    {
        if (frame->len != CAN_DLC_MOVE_UNI)
        {
            return CAN_ACK_INVALID_PARAM;
        }
        slot = frame->data;
    }

    angle_mdeg = Read_I32(&slot[0]);
    speed_mdeg_s = Read_U32(&slot[4]);
    imax_ma = Read_U16(&slot[8]);
    if (speed_mdeg_s == 0U)
    {
        return CAN_ACK_INVALID_PARAM;
    }

    if (motion_state == CAN_MOTION_STATE_DISABLED)
    {
        return CAN_ACK_INVALID_STATE;
    }
    if (motion_state == CAN_MOTION_STATE_FAULT)
    {
        return CAN_ACK_AXIS_FAULT;
    }
    if (motion_state == CAN_MOTION_STATE_HOMING)
    {
        return CAN_ACK_BUSY;
    }
    ready = Check_Hardware_Ready();
    if (ready != CAN_ACK_OK)
    {
        return ready;
    }
    if (!Ensure_Reference() || !Read_Position())
    {
        return CAN_ACK_ENCODER_FAULT;
    }

    if (imax_ma > 0U)
    {
        /* IRUN from Imax and the full scale to calibrate (arm_config.h).
         * Writes IHOLD_IRUN only, IHOLD unchanged. */
        TMC2209_t *motor = GetMotor();
        uint32_t irun = ((uint32_t)imax_ma * 32U
                         + ARM_TMC_CURRENT_FULL_SCALE_MA / 2U)
                        / ARM_TMC_CURRENT_FULL_SCALE_MA;
        if (irun > 0U)
        {
            irun -= 1U;
        }
        if (irun > 31U)
        {
            irun = 31U;
        }
        if (!TMC2209_Set_Current(motor, (uint8_t)irun, motor->hold_current))
        {
            return CAN_ACK_MOTOR_FAULT;
        }
    }

    target_deg = (float)angle_mdeg / 1000.0f;
    speed_limit_deg_s = (float)speed_mdeg_s / 1000.0f;
    if (speed_limit_deg_s > ARM_JOINT_MAX_SPEED_DEG_S)
    {
        speed_limit_deg_s = ARM_JOINT_MAX_SPEED_DEG_S;
    }
    PID_Set_Output_Limits(&pid, -speed_limit_deg_s, speed_limit_deg_s);
    PID_Reset(&pid);
#if (DEBUG_DISABLE_PID == 1)
    prev_error_deg = target_deg - last_measured_deg;
#endif
    settle_ticks = 0U;
    encoder_failures = 0U;
    diag_irq_flag = false;
    motion_start_tick = HAL_GetTick();

    /* Generous timeout: travel at full speed + ramp + 5 s margin,
     * capped at 10 minutes. It only ensures never forcing forever. */
    distance_deg = Abs_Float(target_deg - last_measured_deg);
    timeout_s = distance_deg / speed_limit_deg_s
              + speed_limit_deg_s / ARM_JOINT_ACCEL_DEG_S2 + 5.0f;
    motion_timeout_ms = (uint32_t)(timeout_s * 1000.0f);
    if (motion_timeout_ms < 5000U)
    {
        motion_timeout_ms = 5000U;
    }
    if (motion_timeout_ms > 600000U)
    {
        motion_timeout_ms = 600000U;
    }

    if (motion_state != CAN_MOTION_STATE_MOVING)
    {
        commanded_speed_deg_s = 0.0f;
    }
    /* On retarget during a MOVE, keep the current commanded speed
     * for a smooth setpoint change. */
    motion_state = CAN_MOTION_STATE_MOVING;

    /* Start report: current angle, before stepping. */
    Send_Report(CAN_POSITION_PHASE_START);
    return CAN_ACK_OK;
}

uint8_t CANFD_Homing_Handle(const CANFD_Frame_t *frame)
{
    uint8_t mode;
    uint8_t direction;
    uint16_t speed_mdeg_s;
    uint8_t ready;
    float speed_deg_s;

    if ((frame == NULL) || (frame->len != CAN_DLC_HOMING))
    {
        return CAN_ACK_INVALID_PARAM;
    }
    mode = frame->data[0];
    direction = frame->data[1];
    speed_mdeg_s = Read_U16(&frame->data[2]);

    if ((mode != CAN_HOMING_CURRENT_ZERO) &&
        (mode != CAN_HOMING_STALLGUARD) &&
        (mode != CAN_HOMING_INDEX))
    {
        return CAN_ACK_INVALID_PARAM;
    }
    if (mode != CAN_HOMING_CURRENT_ZERO)
    {
        if ((direction != CAN_HOMING_DIR_POS) &&
            (direction != CAN_HOMING_DIR_NEG))
        {
            return CAN_ACK_INVALID_PARAM;
        }
        if (speed_mdeg_s == 0U)
        {
            return CAN_ACK_INVALID_PARAM;
        }
    }

    if (motion_state == CAN_MOTION_STATE_DISABLED)
    {
        return CAN_ACK_INVALID_STATE;
    }
    if (motion_state == CAN_MOTION_STATE_FAULT)
    {
        return CAN_ACK_AXIS_FAULT;
    }
    if ((motion_state == CAN_MOTION_STATE_MOVING) ||
        (motion_state == CAN_MOTION_STATE_HOMING))
    {
        return CAN_ACK_BUSY;
    }
    ready = Check_Hardware_Ready();
    if (ready != CAN_ACK_OK)
    {
        return ready;
    }
    if (!Ensure_Reference() || !Read_Position())
    {
        return CAN_ACK_ENCODER_FAULT;
    }

    target_deg = 0.0f; /* the target zero, for the reports */
    diag_irq_flag = false;
    encoder_failures = 0U;

    if (mode == CAN_HOMING_CURRENT_ZERO)
    {
        Send_Report(CAN_POSITION_PHASE_START);
        AS5047_Set_Zero(GetEncoder());
        last_measured_deg = 0.0f;
        reference_valid = true;
        homed = true;
        motion_state = CAN_MOTION_STATE_ENABLED_IDLE;
        Send_Report(CAN_POSITION_PHASE_END);
        return CAN_ACK_OK;
    }

    speed_deg_s = (float)speed_mdeg_s / 1000.0f;
    if (speed_deg_s > ARM_JOINT_MAX_SPEED_DEG_S)
    {
        speed_deg_s = ARM_JOINT_MAX_SPEED_DEG_S;
    }
    homing_mode = mode;
    homing_speed_deg_s = (direction == CAN_HOMING_DIR_POS)
                       ? speed_deg_s : -speed_deg_s;
    homing_prev_raw = GetEncoder()->raw_angle;

    if (mode == CAN_HOMING_STALLGUARD)
    {
        if (!TMC2209_Configure_StallGuard(GetMotor(), ARM_STALLGUARD_SGTHRS,
                                          ARM_STALLGUARD_TCOOLTHRS))
        {
            return CAN_ACK_MOTOR_FAULT;
        }
        /* DIAG already high before moving: already on the hard stop,
         * overtemperature or wrong StallGuard threshold. Reject rather
         * than set a false zero or force with no possible detection
         * (no edge). */
        if (HAL_GPIO_ReadPin(MOTOR_DIAG_GPIO_Port, MOTOR_DIAG_Pin)
            == GPIO_PIN_SET)
        {
            return CAN_ACK_MOTOR_FAULT;
        }
    }

    commanded_speed_deg_s = 0.0f;
    motion_start_tick = HAL_GetTick();
    motion_timeout_ms = ARM_HOMING_TIMEOUT_MS;
    motion_state = CAN_MOTION_STATE_HOMING;
    Send_Report(CAN_POSITION_PHASE_START);
    return CAN_ACK_OK;
}

/* Successful homing end: zero is set on the current position. */
static void Finish_Homing(void)
{
    TMC2209_Stop(GetMotor());
    AS5047_Set_Zero(GetEncoder());
    last_measured_deg = 0.0f;
    target_deg = 0.0f;
    reference_valid = true;
    homed = true;
    PID_Reset(&pid);
    commanded_speed_deg_s = 0.0f;
    diag_irq_flag = false;
    motion_state = CAN_MOTION_STATE_ENABLED_IDLE;
    Send_Report(CAN_POSITION_PHASE_END);
}

void CANFD_Motion_Process(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms = now - last_process_tick;
    float dt_s;

    if (elapsed_ms < ARM_MOTION_PERIOD_MS)
    {
        return;
    }
    last_process_tick = now;
    dt_s = (float)elapsed_ms / 1000.0f;

    Retry_Pending_Tx();

#if (DEBUG_PERIODIC_POSITION_REPORT_MS > 0)
    {
        static uint32_t last_report_tick = 0U;
        if ((now - last_report_tick) >= DEBUG_PERIODIC_POSITION_REPORT_MS)
        {
            last_report_tick = now;
            if (Read_Position())
            {
                Send_Report(CAN_POSITION_PHASE_END);
            }
        }
    }
#endif

    if ((motion_state != CAN_MOTION_STATE_MOVING) &&
        (motion_state != CAN_MOTION_STATE_HOMING))
    {
        diag_irq_flag = false; /* DIAG while not moving: ignored, see limits */
        return;
    }

    if (!Read_Position())
    {
        encoder_failures++;
        if (encoder_failures > ARM_ENCODER_MAX_CONSEC_FAILURES)
        {
            Enter_Fault(CAN_FAULT_CODE_ENCODER);
        }
        return; /* last speed kept for at most 5 periods */
    }
    encoder_failures = 0U;

    if ((now - motion_start_tick) > motion_timeout_ms)
    {
        Enter_Fault(CAN_FAULT_CODE_TIMEOUT);
        return;
    }

    if (motion_state == CAN_MOTION_STATE_MOVING)
    {
        float error_deg;
        float desired_speed;

        if (diag_irq_flag)
        {
            diag_irq_flag = false;
            Enter_Fault(CAN_FAULT_CODE_MOTOR_STALL);
            return;
        }

        error_deg = target_deg - last_measured_deg;
#if (DEBUG_DISABLE_PID == 1)
        /* Open loop at constant speed never settles inside the
         * tolerance band: stop on target crossing instead. */
        if (((prev_error_deg > 0.0f) && (error_deg <= 0.0f)) ||
            ((prev_error_deg < 0.0f) && (error_deg >= 0.0f)))
        {
            Finish_Motion(CAN_MOTION_STATE_ENABLED_IDLE);
            return;
        }
        prev_error_deg = error_deg;
#endif
        if (Abs_Float(error_deg) <= ARM_POSITION_TOLERANCE_DEG)
        {
            settle_ticks++;
            if (settle_ticks >= ARM_SETTLE_TICKS)
            {
                Finish_Motion(CAN_MOTION_STATE_ENABLED_IDLE);
                return;
            }
        }
        else
        {
            settle_ticks = 0U;
        }

#if (DEBUG_DISABLE_PID == 1)
        /* Open loop bench mode: constant speed toward the target,
         * ramp still applied below, stop on encoder crossing (the
         * tolerance check above). No step-loss correction. */
        (void)dt_s;
        desired_speed = (error_deg > 0.0f) ? speed_limit_deg_s
                                           : -speed_limit_deg_s;
#else
        desired_speed = PID_Calculer_Commande(&pid, target_deg,
                                              last_measured_deg, dt_s);
#endif
        commanded_speed_deg_s = Ramp_Toward(commanded_speed_deg_s,
                                            desired_speed, dt_s);
        Apply_Speed(commanded_speed_deg_s);
        return;
    }

    /* HOMING StallGuard or index. */
    if (homing_mode == CAN_HOMING_STALLGUARD)
    {
        /* DIAG edge or high level, but only once actually moving:
         * StallGuard4 is not valid at standstill and a spurious high
         * level at startup must not set a false zero. */
        bool diag_active = diag_irq_flag ||
            (HAL_GPIO_ReadPin(MOTOR_DIAG_GPIO_Port, MOTOR_DIAG_Pin)
             == GPIO_PIN_SET);
        if (diag_active &&
            ((now - motion_start_tick) > 200U) &&
            (Abs_Float(commanded_speed_deg_s)
             > 0.5f * Abs_Float(homing_speed_deg_s)))
        {
            Finish_Homing(); /* hard stop reached */
            return;
        }
        diag_irq_flag = false;
    }
    else /* encoder index: raw value crossing zero, at most one motor turn */
    {
        uint16_t raw = GetEncoder()->raw_angle;
        int32_t delta = (int32_t)raw - (int32_t)homing_prev_raw;
        homing_prev_raw = raw;
        if (diag_irq_flag)
        {
            diag_irq_flag = false;
            Enter_Fault(CAN_FAULT_CODE_MOTOR_STALL);
            return;
        }
        if (((homing_speed_deg_s > 0.0f) && (delta < -8192)) ||
            ((homing_speed_deg_s < 0.0f) && (delta > 8192)))
        {
            Finish_Homing();
            return;
        }
    }

    commanded_speed_deg_s = Ramp_Toward(commanded_speed_deg_s,
                                        homing_speed_deg_s, dt_s);
    Apply_Speed(commanded_speed_deg_s);
}
