/**
  ******************************************************************************
  * @file    adc_sampler.h
  * @brief   ADC 驱动头文件 (自包含版)
  *          内部嵌入 ADC1/ADC3/TIM1/DMA 所有 HAL 句柄,
  *          无需外部 CubeMX 生成代码即可工作
  ******************************************************************************
  */
#ifndef __ADC_SAMPLER_H__
#define __ADC_SAMPLER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/**
  * @brief ADC 驱动句柄
  *        ADC 硬件由 bsp_system.c 统一初始化, 此处仅保存指针
  */
typedef struct {
    /* HAL 句柄指针 (指向 bsp_system.c 中的全局句柄) */
    ADC_HandleTypeDef*  hadc_in;      /* ADC1 — Vin (PA6)      */
    ADC_HandleTypeDef*  hadc_out;     /* ADC3 — Vout (PC2)     */
    TIM_HandleTypeDef*  htim;         /* TIM1 — 触发源          */
    DMA_HandleTypeDef*  hdma_in;      /* DMA1_S0 — ADC1 数据管 */
    DMA_HandleTypeDef*  hdma_out;     /* DMA2_S0 — ADC3 数据管 */

    /* 用户数据缓冲 (由调用者提供) */
    uint16_t*           buf_vin;
    uint16_t*           buf_vout;
    uint32_t            buf_len;

    /* 状态 */
    volatile uint8_t    dma_done_in;  /* ADC1 DMA 完成标志     */
    volatile uint8_t    dma_done_out; /* ADC3 DMA 完成标志     */
} ADC_DriverHandle;

/**
  * @brief  初始化 ADC 驱动 (绑定 TIM+DMA 句柄 + 缓冲)
  *         ADC 硬件已由 bsp_system.c 的 BSP_SystemInit() 完成
  * @param  hadc    : ADC 驱动句柄
  * @param  buf_vin : Vin 采样缓冲
  * @param  buf_vout: Vout 采样缓冲
  * @param  buf_len : 缓冲长度
  */
void ADC_InitHW(ADC_DriverHandle* hadc,
                uint16_t* buf_vin,
                uint16_t* buf_vout,
                uint32_t buf_len);

/**
  * @brief  设定采样率并启动一次 DMA 采集
  *         TIM1 TRGO 同步触发 ADC1+ADC3, 各自 DMA 搬运 n 个半字
  * @param  hadc    : ADC 驱动句柄
  * @param  fs_hz   : 采样率 (Hz), 自动计算 TIM1 分频/重载值
  * @param  n       : 采集点数
  */
void ADC_StartSampling(ADC_DriverHandle* hadc, uint32_t fs_hz, uint32_t n);

/**
  * @brief  等待 DMA 采集完成 (阻塞, 带超时)
  * @param  hadc       : ADC 驱动句柄
  * @param  timeout_ms : 超时 (ms)
  * @retval 0 = 成功, 1 = 超时
  */
uint8_t ADC_WaitDone(ADC_DriverHandle* hadc, uint32_t timeout_ms);

/**
  * @brief  获取采集数据指针
  * @param  hadc  : ADC 驱动句柄
  * @param  pvin  : 输出 Vin 指针
  * @param  pvout : 输出 Vout 指针
  * @param  pn    : 输出点数
  */
void ADC_GetData(ADC_DriverHandle* hadc,
                 uint16_t** pvin,
                 uint16_t** pvout,
                 uint32_t* pn);

/**
  * @brief  DMA 传输完成回调
  *         由 HAL_ADC_ConvCpltCallback 调用
  * @param  hadc : ADC 驱动句柄
  */
void ADC_DMA_ConvCplt(ADC_DriverHandle* hadc);

/* ────── Phase 2 实时采样 (TIM1 ISR 驱动) ────── */

/**
  * @brief Phase 2 逐样本回调类型
  *        TIM1 每次更新时调用, 传入最新 ADC 采样值,
  *        由应用层完成 IIR 滤波 + DAC 输出
  * @param adc_val : ADC1 12bit 原始值
  */
typedef void (*ADC_SampleCallback)(uint16_t adc_val);

void ADC_StartPhase2(ADC_DriverHandle* hadc, uint32_t fs_hz,
                     ADC_SampleCallback cb);
void ADC_StopPhase2(ADC_DriverHandle* hadc);

#ifdef __cplusplus
}
#endif

#endif /* __ADC_SAMPLER_H__ */
