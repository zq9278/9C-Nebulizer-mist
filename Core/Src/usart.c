/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#define UART_APP_RX_BUFFER_SIZE 256u
#define UART_APP_RX_BUFFER_MASK (UART_APP_RX_BUFFER_SIZE - 1u)

static volatile uint16_t g_uart_rx_head;
static volatile uint16_t g_uart_rx_tail;
static volatile uint32_t g_uart_rx_overflow_count;
static volatile uint32_t g_uart_rx_error_count;
static uint8_t g_uart_rx_buffer[UART_APP_RX_BUFFER_SIZE];

static void UART_AppPushByte(uint8_t byte)
{
  uint16_t next_head = (uint16_t)((g_uart_rx_head + 1u) & UART_APP_RX_BUFFER_MASK);

  if (next_head == g_uart_rx_tail)
  {
    g_uart_rx_overflow_count++;
    return;
  }

  g_uart_rx_buffer[g_uart_rx_head] = byte;
  g_uart_rx_head = next_head;
}

/* USER CODE END 0 */

UART_HandleTypeDef huart1;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

  /* USER CODE END USART1_MspInit 0 */

  /** Initializes the peripherals clocks
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
      Error_Handler();
    }

    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PB7     ------> USART1_RX
    PB6     ------> USART1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF0_USART1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */
    HAL_NVIC_DisableIRQ(USART1_IRQn);

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PB7     ------> USART1_RX
    PB6     ------> USART1_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_7|GPIO_PIN_6);

  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

void UART_AppStartReception(void)
{
  g_uart_rx_head = 0u;
  g_uart_rx_tail = 0u;
  g_uart_rx_overflow_count = 0u;
  g_uart_rx_error_count = 0u;

  UART_AppRestartReception();
}

void UART_AppRestartReception(void)
{
  /* Clear any sticky error flags, flush stale RDR data, and enable continuous RXNE ISR. */
  USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  while ((USART1->ISR & USART_ISR_RXNE_RXFNE) != 0u)
  {
    (void)USART1->RDR;
  }
  SET_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE);
  SET_BIT(USART1->CR3, USART_CR3_EIE);
}

void UART_AppIrqHandler(void)
{
  uint32_t isr = USART1->ISR;
  uint32_t err = isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);

  if (err != 0u)
  {
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    g_uart_rx_error_count++;
  }

  while ((USART1->ISR & USART_ISR_RXNE_RXFNE) != 0u)
  {
    uint8_t byte = (uint8_t)(USART1->RDR & 0xFFu);
    UART_AppPushByte(byte);
  }
}

bool UART_AppReadByte(uint8_t *byte)
{
  if ((byte == NULL) || (g_uart_rx_head == g_uart_rx_tail))
  {
    return false;
  }

  *byte = g_uart_rx_buffer[g_uart_rx_tail];
  g_uart_rx_tail = (uint16_t)((g_uart_rx_tail + 1u) & UART_APP_RX_BUFFER_MASK);
  return true;
}

HAL_StatusTypeDef UART_AppTransmit(const uint8_t *data, uint16_t len, uint32_t timeout)
{
  if ((data == NULL) || (len == 0u))
  {
    return HAL_ERROR;
  }

  return HAL_UART_Transmit(&huart1, (uint8_t *)data, len, timeout);
}

uint32_t UART_AppGetRxOverflowCount(void)
{
  return g_uart_rx_overflow_count;
}

uint32_t UART_AppGetRxErrorCount(void)
{
  return g_uart_rx_error_count;
}

int __io_putchar(int ch)
{
  uint8_t byte = (uint8_t)ch;

  (void)UART_AppTransmit(&byte, 1u, 10u);
  return ch;
}

/* USER CODE END 1 */

