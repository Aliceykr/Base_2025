/**
  ******************************************************************************
  * @file    ad9833.h
  * @brief   AD9833 DDS 信号发生器驱动头文件
  *          通过 SPI1 (硬件NSS PG10 控制 FSYNC) 输出可编程频率/波形的测试信号
  ******************************************************************************
  */
#ifndef __AD9833_H__
#define __AD9833_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* AD9833 输出波形类型 */
#define AD9833_WAVE_SINE     0   /* 正弦波 */
#define AD9833_WAVE_TRIANGLE 1   /* 三角波 */
#define AD9833_WAVE_SQUARE   2   /* 方波   */

/**
  * @brief AD9833 句柄结构体
  *        调用者实例化后传入所有 API，无任何全局变量
  */
typedef struct {
    SPI_HandleTypeDef*  hspi;          /* SPI 句柄指针 (SPI1) */
    uint32_t            mclk_hz;       /* AD9833 主时钟频率, 默认 25000000 Hz */
    uint8_t             current_wave;  /* 当前波形类型 */
} AD9833_HandleTypeDef;

/**
  * @brief  初始化 AD9833
  *         配置 PA8(MCO1) 输出 25MHz → AD9833 MCLK, 复位 AD9833 并设置默认参数
  * @param  had9833 : AD9833 句柄指针 (由调用者在栈上实例化)
  * @param  hspi    : SPI 句柄指针 (SPI1, 需已初始化)
  */
void AD9833_Init(AD9833_HandleTypeDef* had9833, SPI_HandleTypeDef* hspi);

/**
  * @brief  设置 AD9833 输出频率
  * @param  had9833 : AD9833 句柄指针
  * @param  freq_hz : 目标频率 (Hz), 范围 0 ~ 12.5MHz
  */
void AD9833_SetFreq(AD9833_HandleTypeDef* had9833, uint32_t freq_hz);

/**
  * @brief  设置 AD9833 输出波形
  * @param  had9833 : AD9833 句柄指针
  * @param  wave    : 波形类型 (AD9833_WAVE_SINE / TRIANGLE / SQUARE)
  */
void AD9833_SetWave(AD9833_HandleTypeDef* had9833, uint8_t wave);

/**
  * @brief  使能/关闭 AD9833 输出
  * @param  had9833 : AD9833 句柄指针
  * @param  enable  : 1=使能输出, 0=复位关闭
  */
void AD9833_Enable(AD9833_HandleTypeDef* had9833, uint8_t enable);

/**
  * @brief  复位 AD9833 (输出拉至中电平)
  * @param  had9833 : AD9833 句柄指针
  */
void AD9833_Reset(AD9833_HandleTypeDef* had9833);

#ifdef __cplusplus
}
#endif

#endif /* __AD9833_H__ */
