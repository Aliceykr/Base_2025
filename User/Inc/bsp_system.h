/**
  ******************************************************************************
  * @file    bsp_system.h
  * @brief   板级支持包总入口
  *          BSP_SystemInit() 按依赖顺序调用所有外设初始化
  ******************************************************************************
  */
#ifndef __BSP_SYSTEM_H__
#define __BSP_SYSTEM_H__

#include "main.h"
#include <stdio.h>

/* 外设句柄 (供应用层使用) */
extern SPI_HandleTypeDef  hspi1;
extern DAC_HandleTypeDef  hdac1;
extern UART_HandleTypeDef g_huart1;
extern ADC_HandleTypeDef  hadc1;
extern ADC_HandleTypeDef  hadc3;
extern TIM_HandleTypeDef  htim1;
extern DMA_HandleTypeDef  hdma_adc1;
extern DMA_HandleTypeDef  hdma_adc3;

/**
  * @brief  板级总初始化 (按依赖顺序)
  *         1. 系统时钟 + MPU
  *         2. GPIO 端口时钟 + LED
  *         3. TIM1 (TRGO ADC触发源)
  *         4. DMA1_S0 + DMA2_S0 (ADC DMA)
  *         5. ADC1 (PA6) + ADC3 (PC2) TIM+DMA
  *         6. DAC1 (PA4)
  *         7. SPI1 (AD9833)
  *         8. USART1
  */
void BSP_SystemInit(void);

#endif
