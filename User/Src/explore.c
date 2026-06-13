/**
  ******************************************************************************
  * @file    explore.c
  * @brief   电路探究逻辑实现
  *          阶段 1: AD9833 扫频 → Goertzel 测幅 → 识别滤波类型
  *                   → 生成 IIR 系数 (公式化建模)
  *          阶段 2: 信号发生器 → ADC1 采样 → IIR 实时滤波
  *                   → DAC1 输出, 模拟未知电路
  ******************************************************************************
  */
#include "explore.h"
#include "bsp_system.h"
#include "ad9833.h"
#include "adc_sampler.h"
#include "learner.h"
#include "dsp.h"
#include <stdio.h>
#include <string.h>

/* ======================== 缓冲与句柄 ======================== */

#define BUF_SIZE     2048

static uint16_t       buf_vin[BUF_SIZE];
static uint16_t       buf_vout[BUF_SIZE];
static float          gain_table[32];

static AD9833_HandleTypeDef  hdds;
static ADC_DriverHandle      hadc;
static Learner_Handle        hlearner;
static LearnerResult         result;
static IIR_Handle            hiir;
static float                 b[3], a_coef[2];

static volatile uint8_t learned = 0;

/* ======================== KEY1 (PA0) ======================== */

static uint8_t Key1_Read(void)
{
    return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET);
}

/* ======================== 阶段 1: 学习 ======================== */

static void Phase1_Learn(void)
{
    printf("\n>>> Phase 1: Learning started <<<\n");

    /* 1. 初始化 AD9833 */
    AD9833_Init(&hdds, &hspi1);
    AD9833_SetWave(&hdds, AD9833_WAVE_SINE);
    AD9833_Enable(&hdds, 1);

    /* 2. 初始化 ADC 采样器 (TIM+DMA 同步双路) */
    ADC_InitHW(&hadc, buf_vin, buf_vout, BUF_SIZE);

    /* 3. 初始化学习器 */
    Learner_Init(&hlearner, &hdds, &hadc, NULL, gain_table,
                 buf_vin, buf_vout, BUF_SIZE);

    /* 4. 扫频学习 */
    Learner_Start(&hlearner);

    /* 5. 获取学习结果 */
    Learner_GetResult(&hlearner, &result);

    /* 6. 打印 */
    printf("  Filter Type : %s\n", Learner_TypeStr(result.type));
    printf("  f0 / fc     : %.1f Hz\n", (double)result.f0);
    printf("  Q           : %.3f\n", (double)result.q);

    /* 7. 生成 IIR 系数 */
    uint8_t iir_type;
    switch (result.type) {
        case FILTER_LOWPASS:  iir_type = 0; break;
        case FILTER_HIGHPASS: iir_type = 1; break;
        case FILTER_BANDPASS: iir_type = 2; break;
        case FILTER_BANDSTOP: iir_type = 3; break;
        default:
            printf("  Warning: unknown filter, fallback LPF @ 10kHz\n");
            iir_type = 0;
            result.f0 = 10000.0f;
            result.q  = 0.707f;
            break;
    }

    float fs_design = 200000.0f;
    IIR_DesignBiquad(iir_type, result.f0, result.q, fs_design, b, a_coef);

    printf("  IIR fs: %.0f Hz\n", (double)fs_design);
    printf("  IIR b:  [%.6f, %.6f, %.6f]\n",
           (double)b[0], (double)b[1], (double)b[2]);
    printf("  IIR a:  [%.6f, %.6f]\n",
           (double)a_coef[0], (double)a_coef[1]);

    /* 8. 初始化 IIR */
    IIR_Init(&hiir, b, a_coef);
    IIR_Reset(&hiir);

    learned = 1;
    printf(">>> Phase 1: Complete <<<\n");
}

/* ======================== 阶段 2: Phase2 回调 ======================== */

static const float P2_VREF   = 3.3f / 4096.0f;
static const float P2_DSCALE = 4095.0f / 3.3f;

/**
  * @brief  Phase2 逐样本回调 — TIM1 ISR 中调用
  *         ADC_DR → float → IIR → DAC
  */
static void Phase2_ProcessSample(uint16_t adc_val)
{
    float vin  = (float)adc_val * P2_VREF;
    float vout = IIR_Process(&hiir, vin);

    uint32_t dac = (uint32_t)(vout * P2_DSCALE + 0.5f);
    if (dac > 4095) dac = 4095;
    hdac1.Instance->DHR12R1 = dac;
}

/* ======================== 阶段 2: 实时滤波 ======================== */

static void Phase2_Run(void)
{
    printf("\n>>> Phase 2: Real-time emulation <<<\n");
    printf("  Mode: TIM1_TRGO + ISR, ADC unchanged\n");

    hdac1.Instance->DHR12R1 = 2048;

    /*
     * ADC_StartPhase2:
     *   保持 TIM1_TRGO 触发 ADC1 不变,
     *   只关 DMA → 开 TIM1 中断,
     *   每次 TIM1 溢出 → ISR 读 ADC_DR → 回调 Phase2_ProcessSample
     */
    ADC_StartPhase2(&hadc, 200000, Phase2_ProcessSample);

    /* Phase2_ProcessSample 在 TIM1 中断中持续运行, 主循环空闲 */
    while (1) {
        HAL_Delay(1000);  /* 心跳由 explore_run 负责但不进入这里 */
    }
}

/* ======================== 公开 API ======================== */

void Explore_Init(void)
{
    printf("\n");
    printf("====================================\n");
    printf("  RLC Filter Learner & Emulator\n");
    printf("  Board: FK750M6-XBH6 (H750)\n");
    printf("  KEY1=PA0 (press to learn)\n");
    printf("====================================\n\n");
}

void Explore_Run(void)
{
    static uint8_t key_prev = 0;
    uint8_t key_now = Key1_Read();

    /* 下降沿检测 */
    if (key_now && !key_prev) {
        HAL_Delay(30);
        if (Key1_Read()) {

            if (!learned) {
                Phase1_Learn();
                printf("\nPress KEY1 again to start emulation...\n");
                while (Key1_Read());
                HAL_Delay(50);
            } else {
                Phase2_Run();
            }
        }
    }
    key_prev = key_now;

    /* LED 心跳 */
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    HAL_Delay(learned ? 200 : 500);
}
