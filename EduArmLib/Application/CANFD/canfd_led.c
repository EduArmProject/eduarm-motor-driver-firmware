/**
  ******************************************************************************
  * @file    canfd_led.c
  * @brief   Green/blue LED command (function 0x50) and RX activity flash.
  * @details The commanded state (green, blue, off, alternating blink)
  *          is remembered so the debug RX flash (both LEDs together,
  *          DEBUG_RX_LED_FLASH in canfd_debug.h) can override it for
  *          100 ms and then restore it exactly.
  ******************************************************************************
  */

#include "canfd_led.h"
#include <stddef.h>
#include "board_io.h"
#include "canfd_debug.h"
#include "canfd_defs.h"

#define LED_BLINK_PERIOD_MS 500U
#define LED_RX_FLASH_MS     100U

static uint8_t  led_command = CAN_LED_OFF;
static uint32_t led_blink_tick = 0U;
static bool     led_blink_phase = false; /* false: green on, true: blue on */
static bool     rx_flash_active = false;
static uint32_t rx_flash_tick = 0U;

static void Led_Apply_Commanded(void)
{
    switch (led_command)
    {
        case CAN_LED_GREEN:
            LED_On(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
            LED_Off(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
            break;
        case CAN_LED_BLUE:
            LED_Off(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
            LED_On(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
            break;
        case CAN_LED_BLINK:
            if (led_blink_phase)
            {
                LED_Off(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
                LED_On(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
            }
            else
            {
                LED_On(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
                LED_Off(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
            }
            break;
        case CAN_LED_OFF:
        default:
            LED_Off(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
            LED_Off(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
            break;
    }
}

uint8_t CANFD_Led_Handle(const uint8_t *payload, uint8_t len)
{
    if ((payload == NULL) || (len != CAN_DLC_LED))
    {
        return CAN_ACK_INVALID_PARAM;
    }

    switch (payload[0])
    {
        case CAN_LED_GREEN:
        case CAN_LED_BLUE:
        case CAN_LED_OFF:
            led_command = payload[0];
            break;
        case CAN_LED_BLINK:
            led_command = CAN_LED_BLINK;
            led_blink_phase = false;
            led_blink_tick = HAL_GetTick();
            break;
        default:
            return CAN_ACK_INVALID_PARAM;
    }

    if (!rx_flash_active)
    {
        Led_Apply_Commanded();
    }
    return CAN_ACK_OK;
}

void CANFD_Led_RxActivity(void)
{
#if (DEBUG_RX_LED_FLASH == 1)
    /* Both LEDs together: a frame was received. Retriggered by every
     * frame, so a steady stream keeps both LEDs on. */
    rx_flash_active = true;
    rx_flash_tick = HAL_GetTick();
    LED_On(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
    LED_On(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
#endif
}

void CANFD_Led_Process(void)
{
    uint32_t now = HAL_GetTick();

    if (rx_flash_active)
    {
        if ((now - rx_flash_tick) >= LED_RX_FLASH_MS)
        {
            rx_flash_active = false;
            Led_Apply_Commanded(); /* restore the commanded state */
        }
        return; /* flash has priority over blink */
    }

    if ((led_command != CAN_LED_BLINK) ||
        ((now - led_blink_tick) < LED_BLINK_PERIOD_MS))
    {
        return;
    }

    led_blink_tick = now;
    led_blink_phase = !led_blink_phase; /* alternating blink */
    Led_Apply_Commanded();
}
