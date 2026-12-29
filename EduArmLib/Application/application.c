/**
  ******************************************************************************
  * @file    application.c
  * @brief   EduArm startup and main loop.
  ******************************************************************************
  */

#include "application.h"
#include <stdbool.h>

#include "canfd_motion.h"
#include "canfd_protocol.h"
#include "canfd_init.h"
#include "canfd_routers.h"

static bool app_ready = false;
static uint32_t error_blink_tick = 0U;

AppInitStatus_t Application_Start(SPI_HandleTypeDef *hspi,
                                  UART_HandleTypeDef *huart,
                                  TIM_HandleTypeDef *step_timer)
{
  if (!Init_All(hspi, huart, step_timer))
  {
    app_ready = false;
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_RESET);
    error_blink_tick = HAL_GetTick();
    return APP_INIT_ADDRESS_ERROR;
  }

  app_ready = true;
  CANFD_Motion_Init();
  HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);
  return APP_INIT_OK;
}

void Application_Loop(void)
{
  CANFD_Frame_t frame;

  if (!app_ready)
  {
    if ((HAL_GetTick() - error_blink_tick) >= 250U)
    {
      error_blink_tick = HAL_GetTick();
      HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
      HAL_GPIO_TogglePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin);
    }
    return;
  }

  while (FDCAN_Next_Frame(&frame))
  {
    CANFD_Routes(&frame);
  }

  CANFD_Routes_Process();
}