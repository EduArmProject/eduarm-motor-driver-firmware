/**
  ****************************************************************************
  * @file    canfd_defs.h
  * @brief   Pure EduArm CAN-FD protocol definitions (STM32 & RPi)
  *          11-bit standard ID: (function << 4) | address (little-endian)
  ****************************************************************************
  */

#ifndef CANFD_DEFS_H
#define CANFD_DEFS_H

#include <stdint.h>
// Reference documents:
// https://community.st.com/stm32-mcus-60/how-to-use-fdcan-to-create-a-simple-communication-with-a-basic-filter-132821
// https://www.st.com/resource/en/application_note/an5348-introduction-to-fdcan-peripherals-for-stm32-mcus-stmicroelectronics.pdf

/* Protocol 3.0, firmware 1.0, little-endian in the Get Info ACK:
 * bytes 00 03 00 01. Bump the firmware version on every release. */
#define EDUARM_PROTO_VERSION    0x0300U
#define EDUARM_FW_VERSION       0x0100U

/** @defgroup CAN_Standard_Identifiers CAN standard identifiers
  * @{
  */
#define CAN_STD_ID_MASK         0x7FFU
#define CAN_FUNC_MASK           0x7F0U  /* Bits[10:4]: Function / Priority */
#define CAN_ADDR_MASK           0x00FU  /* Bits[3:0]:  Node address        */

#define CAN_ADDR_RASP           0x0U
#define CAN_ADDR_BROADCAST      0xFU
#define CAN_ADDR_MAX            6U
#define CAN_ADDR_MIN            1U

/** @defgroup CAN_function CAN function identifiers
  * @{
  */
#define CAN_FUNC_STOP           0x000U
#define CAN_FUNC_DISABLE        0x010U
#define CAN_FUNC_INIT           0x200U
#define CAN_FUNC_CONFIG         0x210U
#define CAN_FUNC_SAVE_RELOAD    0x220U
#define CAN_FUNC_ENABLE         0x230U
#define CAN_FUNC_MOVE           0x400U
#define CAN_FUNC_HOMING         0x410U
#define CAN_FUNC_LED            0x500U

#define CAN_FUNC_ALERTE         0x020U
#define CAN_FUNC_ACK            0x030U
#define CAN_FUNC_DRIVER_STATE   0x040U
#define CAN_FUNC_POSITION_REPORT 0x050U
#define CAN_FUNC_HEARTBEAT      0x7F0U

/* Identifier macros */
#define CAN_MAKE_ID(func, addr) (((uint32_t)(func) & CAN_FUNC_MASK) | \
                                 ((uint32_t)(addr) & CAN_ADDR_MASK))
#define CAN_GET_FUNC(id)        ((uint32_t)(id) & CAN_FUNC_MASK)
#define CAN_GET_FUNC_CODE(id)   ((uint8_t)(((uint32_t)(id) & CAN_FUNC_MASK) >> 4U))
#define CAN_GET_ADDR(id)        ((uint8_t)((uint32_t)(id) & CAN_ADDR_MASK))

/* --- Payload sizes (bytes) --- */
#define CAN_MAX_PAYLOAD_SIZE    64U
#define CAN_DLC_STOP            0U
#define CAN_DLC_DISABLE         0U
#define CAN_DLC_ENABLE          0U
#define CAN_DLC_MOVE_UNI        12U
#define CAN_DLC_MOVE_BC         64U
#define CAN_DLC_HOMING          4U
#define CAN_DLC_INIT            1U
#define CAN_DLC_CONFIG          32U
#define CAN_DLC_SAVE_RELOAD     1U
#define CAN_DLC_LED             1U
#define CAN_DLC_ALERTE          0U
#define CAN_DLC_DRIVER_STATE    1U
#define CAN_DLC_ACK             2U
#define CAN_DLC_ACK_CONFIG      48U
#define CAN_ACK_HEADER_SIZE     2U
#define CAN_ACK_DATA_MAX        (CAN_DLC_ACK_CONFIG - CAN_ACK_HEADER_SIZE)
#define CAN_ACK_INFO_PROTO_OFF  2U
#define CAN_ACK_INFO_FW_OFF     4U
#define CAN_DLC_POSITION_REPORT 12U

#define CAN_ALERTE_WITH_FAULT_CODE 1U
#define CAN_DLC_ALERTE_FAULT    1U
#define CAN_DLC_HEARTBEAT       0U


/* --- Payload constants --- */
#define CAN_LED_GREEN           0x00U
#define CAN_LED_BLUE            0x01U
#define CAN_LED_OFF             0x02U
#define CAN_LED_BLINK           0xFFU

#define CAN_HOMING_CURRENT_ZERO 0x00U
#define CAN_HOMING_STALLGUARD   0x01U
#define CAN_HOMING_INDEX        0x02U
#define CAN_HOMING_DIR_POS      0x01U
#define CAN_HOMING_DIR_NEG      0xFFU

#define CAN_INIT_REINIT_SENSORS 0x00U
#define CAN_INIT_CLEAR_FAULTS   0x01U
#define CAN_INIT_GET_INFO       0x02U
#define CAN_INIT_SW_RESET       0xFFU

#define CAN_CFG_SAVE_FLASH      0x01U
#define CAN_CFG_READ_REQUEST    0x02U
#define CAN_CFG_RESET_DEFAULT   0x04U
#define CAN_CFG_FLAGS_MASK      0x07U
#define CAN_CFG_SPREADCYCLE     0x01U
#define CAN_CFG_SHAFT_DIR       0x02U
#define CAN_CFG_RESERVED        0x04U
#define CAN_CFG_STALLGUARD_EN   0x08U
#define CAN_CFG_MICROSTEPS_SHIFT 4U
#define CAN_CFG_MICROSTEPS_MASK 0xF0U
#define CAN_SAVE_ALL            0x01U
#define CAN_REBOOT_MCU          0x02U
#define CAN_LOAD_DEFAULT        0x04U
#define CAN_SAVE_RELOAD_MASK    0x07U

#define CAN_FAULT_STALLGUARD    0x0001U
#define CAN_FAULT_TMC_OVERTEMP  0x0002U
#define CAN_FAULT_AS5047_MAG    0x0004U
#define CAN_FAULT_VBUS          0x0008U
#define CAN_FAULT_OVERCURRENT   0x0010U
#define CAN_FAULT_SOFT_LIMIT    0x0020U



#define CAN_ACK_NONE            0xFFU
#define CAN_MOVE_SLOT_SIZE      10U

#define CAN_ACK_OK              0x00U
#define CAN_ACK_INVALID_PARAM   0x01U
#define CAN_ACK_AXIS_FAULT      0x02U
#define CAN_ACK_NOT_IMPLEMENTED 0x03U
#define CAN_ACK_INVALID_STATE   0x04U
#define CAN_ACK_ENCODER_FAULT   0x05U
#define CAN_ACK_MOTOR_FAULT     0x06U
#define CAN_ACK_TIMEOUT         0x07U
#define CAN_ACK_BUSY            0x08U

#define CAN_POSITION_PHASE_START 0U
#define CAN_POSITION_PHASE_END   1U

#define CAN_MOTION_STATE_DISABLED     0U
#define CAN_MOTION_STATE_ENABLED_IDLE 1U
#define CAN_MOTION_STATE_MOVING       2U
#define CAN_MOTION_STATE_HOMING       3U
#define CAN_MOTION_STATE_FAULT        4U

#define CAN_FAULT_CODE_NONE           0U
#define CAN_FAULT_CODE_ENCODER        1U
#define CAN_FAULT_CODE_MOTOR_STALL    2U
#define CAN_FAULT_CODE_MOTOR_DIAG     3U
#define CAN_FAULT_CODE_TIMEOUT        4U
#define CAN_FAULT_CODE_TMC_UART       5U

#define CAN_HEALTH_FDCAN_OK     0x01U
#define CAN_HEALTH_UART_TMC_OK  0x02U
#define CAN_HEALTH_DIP_OK       0x04U
#define CAN_HEALTH_ENCODER_OK   0x08U

#define CAN_FSM_INIT            0U
#define CAN_FSM_IDLE            1U
#define CAN_FSM_ACTIVE          2U
#define CAN_FSM_FAULT           3U

/** @} */
/** @} */

#endif /* CANFD_DEFS_H */