/**
  ****************************************************************************
  * @file    canfd_protocol.h
  * @author  Corentin_k_
  * @brief   FDCAN protocol definitions for the EduArm motor node.
  ****************************************************************************
  */

#ifndef FDCAN_PROTOCOL_H
#define FDCAN_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"
#include "canfd_defs.h"

typedef struct
{
    uint32_t func;
    uint8_t  addr;
    uint8_t  len;
    uint8_t  data[CAN_MAX_PAYLOAD_SIZE];
} CANFD_Frame_t;

/**
  * @brief Bus diagnostic counters, never reset to zero.
  * @details They make silent losses visible: RX queue full,
  *          non-FD/BRS frame rejected, TX queue full, TX error, bus-off.
  *          Read via FDCAN_GetDiagnostics().
  */
typedef struct
{
    uint32_t rx_queue_drop;       /**< Software queue full, frame dropped. */
    uint32_t rx_rejected_format;  /**< Non-FD frame or frame without BRS rejected. */
    uint32_t tx_busy;             /**< Hardware TX queue full. */
    uint32_t tx_error;            /**< Invalid TX parameters / HAL failure. */
    uint32_t bus_off;             /**< Bus-off occurrences. */
} CANFD_Diagnostics_t;

/**
  * @brief  Configure FDCAN filters, start the module, and activate notifications.
  * @retval None
  */
void FDCAN_Init(uint8_t node_addr);

/**
  * @brief  Retrieve pending messages from the specified Rx FIFO.
  * @param  RxFifo Rx FIFO location (FDCAN_RX_FIFO0 or FDCAN_RX_FIFO1).
  * @retval None
  */
void FDCAN_Receive_Msg(uint32_t RxFifo);

/**
  * @brief  Read the next validated command, STOP first, then DISABLE.
  * @param  frame Destination command structure.
  * @retval true A command was read; false when no command is pending.
  */
bool FDCAN_Next_Frame(CANFD_Frame_t *frame);

/**
  * @brief  Node address, single source (read from the DIPs at boot).
  * @retval Address 1 to 6, or 0 if FDCAN_Init has not yet been called.
  */
uint8_t FDCAN_NodeAddress(void);

/**
  * @brief  true if the hardware TX queue is completely empty.
  */
bool FDCAN_TxQueue_IsEmpty(void);

/**
  * @brief Copy of the diagnostic counters.
  */
CANFD_Diagnostics_t FDCAN_GetDiagnostics(void);

/**
  * @brief  Queue a CAN-FD message for transmission.
  * @param  std_id Standard 11-bit identifier.
  * @param  pData  Pointer to data buffer to transmit.
  * @param  len    Payload length in bytes (0 to 64).
  * @retval HAL status (HAL_OK, HAL_BUSY, or HAL_ERROR).
  */
HAL_StatusTypeDef FDCAN_Send_Msg(uint32_t std_id, const uint8_t *pData, uint8_t len);


// HAL_StatusTypeDef FDCAN_SendAlerte(void);
// HAL_StatusTypeDef FDCAN_SendDriverState(uint8_t health_mask);
// HAL_StatusTypeDef FDCAN_SendAck(uint8_t func_code, uint8_t status);
// HAL_StatusTypeDef FDCAN_SendAckConfig(uint8_t func_code, uint8_t status,
//                                       const uint8_t *config_tail);
// HAL_StatusTypeDef FDCAN_SendAckInfo(uint8_t func_code, uint8_t status,
//                                     uint16_t proto_ver, uint16_t fw_ver);
// HAL_StatusTypeDef FDCAN_SendHeartbeat(void);
#endif /* FDCAN_PROTOCOL_H */
