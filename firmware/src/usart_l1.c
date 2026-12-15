/*
 * USART2 -- plain point-to-point UART, byte-IT RX feeding Protocol.c (same
 * "ISR feeds, superloop drains" split as the USB CDC path). USART2, not
 * USART1: the Nucleo-64's ST-Link VCP is hardwired to USART2 (PA2/PA3).
 */
#include "usart.h"
#include "main.h"
#include "Protocol.h"

UART_HandleTypeDef hUart1;
static uint8_t sRxByte;

void UsartInit(void) {
  __HAL_RCC_USART2_CLK_ENABLE();

  hUart1.Instance = USART2;
  hUart1.Init.BaudRate = 115200U;
  hUart1.Init.WordLength = UART_WORDLENGTH_8B;
  hUart1.Init.StopBits = UART_STOPBITS_1;
  hUart1.Init.Parity = UART_PARITY_NONE;
  hUart1.Init.Mode = UART_MODE_TX_RX;
  hUart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hUart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&hUart1) != HAL_OK) Error_Handler();

  /* Priority 0 -- strictly above TIM6's control tick (priority 1, tim_l1.c),
   * not the HAL-default-ish 2 this used to sit at. At 115200 baud a byte is
   * ~87us; TIM6's AppControlTick() fires unconditionally every 1ms and used
   * to be able to delay this ISR's RXNE service past the next byte's
   * arrival, overrunning (silently dropping) it -- no HAL_UART_ErrorCallback
   * override here to even notice. Symptom was never garbled bytes, always a
   * clean but wrong response (e.g. "version" losing its lead byte(s) and
   * reading as an unrecognized command) -- a transport-level corruption
   * theory would predict garbage, not that. This ISR's own work (copy one
   * byte, re-arm) is trivial, so letting it preempt TIM6 costs the control
   * loop nothing worth measuring. */
  HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  HAL_UART_Receive_IT(&hUart1, &sRxByte, 1);
}

void UsartTransmit(const uint8_t *data, uint16_t len) {
  HAL_UART_Transmit(&hUart1, (uint8_t *)data, len, 100U);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance != USART2) return;
  ProtocolRxFromIsrUart(&sRxByte, 1U);
  HAL_UART_Receive_IT(&hUart1, &sRxByte, 1);
}

#ifdef ANALOG_SERVO_MONITOR_UART
/* Monitor telemetry's own dedicated UART -- USART1, PA9, TX-only. A
 * separate peripheral from hUart1/USART2 above specifically so the CLI
 * stays at a normal 115200 regardless of whatever rate telemetry needs --
 * see usart.h and docs/monitor-protocol.md. */
static UART_HandleTypeDef sMonitorUart;

#ifndef MONITOR_UART_BAUD_RATE
#define MONITOR_UART_BAUD_RATE 2000000U   /* see platformio.ini's
                                              env:analog_servo_monitor_uart --
                                              32MHz SYSCLK / 16x oversampling
                                              caps the max achievable baud at
                                              clock/16 = 2,000,000 exactly;
                                              2,500,000 would need
                                              USARTDIV < 1, which
                                              HAL_UART_Init() doesn't reject,
                                              it just programs a BRR that
                                              doesn't correspond to the
                                              requested baud at all. */
#endif

void MonitorUartInit(void) {
  __HAL_RCC_USART1_CLK_ENABLE();

  sMonitorUart.Instance = USART1;
  sMonitorUart.Init.BaudRate = MONITOR_UART_BAUD_RATE;
  sMonitorUart.Init.WordLength = UART_WORDLENGTH_8B;
  sMonitorUart.Init.StopBits = UART_STOPBITS_1;
  sMonitorUart.Init.Parity = UART_PARITY_NONE;
  sMonitorUart.Init.Mode = UART_MODE_TX;   /* TX only -- telemetry is one-way
                                               device->host, no RX pin claimed */
  sMonitorUart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  sMonitorUart.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&sMonitorUart) != HAL_OK) Error_Handler();
  /* No NVIC/RX interrupt setup -- TX-only, nothing to receive. */
}

void MonitorUartTransmit(const uint8_t *data, uint16_t len) {
  HAL_UART_Transmit(&sMonitorUart, (uint8_t *)data, len, 100U);
}
#endif
