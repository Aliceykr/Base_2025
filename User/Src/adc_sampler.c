/**
  ******************************************************************************
  * @file    adc_sampler.c
  * @brief   ADC 采样实现 (TIM+DMA 同步模式)
  *
  *          TIM1 TRGO → 同时触发 ADC1(PA6_Vin) + ADC3(PC2_Vout)
  *          DMA1_S0 搬运 ADC1 数据 → buf_vin[]
  *          DMA2_S0 搬运 ADC3 数据 → buf_vout[]
  *
  *          采样率由 TIM1 重载值动态设定, 无需 CubeMX
  ******************************************************************************
  */
#include "adc_sampler.h"
#include "bsp_system.h"
#include <string.h>

/* ────── 指向当前活跃句柄的静态指针 (供回调使用) ────── */
static ADC_DriverHandle* s_active = NULL;

/* ────── Phase 2 逐样本回调 ────── */
static ADC_SampleCallback s_phase2_cb = NULL;

/* ======================== DWT 辅助 ======================== */

/**
  * @brief  初始化 DWT 时钟计数器 (微秒级延迟, 保留作调试用)
  */
static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT = 0;
}

/**
  * @brief  微秒级阻塞延迟
  */
static void DWT_DelayUs(uint32_t us)
{
    uint32_t cpu_freq = HAL_RCC_GetSysClockFreq();
    uint32_t ticks = us * (cpu_freq / 1000000);
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < ticks);
}

/* ======================== HAL 回调 ======================== */

/**
  * @brief  ADC 转换完成回调 (每路 DMA 传输完毕时由 HAL 调用)
  *         通过比较 hadc 指针区分 ADC1 和 ADC3
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (!s_active) return;

    if (hadc == s_active->hadc_in) {
        s_active->dma_done_in = 1;
    } else if (hadc == s_active->hadc_out) {
        s_active->dma_done_out = 1;
    }
}

/* ======================== DMA 中断处理 ======================== */

/**
  * @brief  DMA1_Stream0 中断 → 路由到 HAL_DMA_IRQHandler
  */
void DMA1_Stream0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_adc1);
}

/**
  * @brief  DMA2_Stream0 中断 → 路由到 HAL_DMA_IRQHandler
  */
void DMA2_Stream0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_adc3);
}

/* ======================== TIM1 中断 ======================== */

void TIM1_UP_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim1);
}

/**
  * @brief  TIM1 周期到达回调 (覆盖 HAL 弱定义)
  *         此时 DMA 已在上次转换完成时将数据搬入 buf_vin,
  *         通过 NDTR 反推最新写入位置, 无需碰 ADC_DR
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    if (htim->Instance != TIM1 || !s_phase2_cb || !s_active)
        return;

    /*
     * DMA CIRCULAR 持续搬运, NDTR = 剩余传输次数.
     * 最新写入位置 = buf_len - NDTR - 1.
     * 当 NDTR == 0 时刚绕回, 最新在 buf_len-1.
     */
    uint32_t ndtr = DMA1_Stream0->NDTR;
    uint32_t idx;
    if (ndtr == 0) {
        idx = s_active->buf_len - 1;
    } else {
        idx = s_active->buf_len - ndtr - 1;
    }
    s_phase2_cb(s_active->buf_vin[idx]);
}

/* ======================== Phase 2 API ======================== */

void ADC_StartPhase2(ADC_DriverHandle* hadc, uint32_t fs_hz,
                     ADC_SampleCallback cb)
{
    s_phase2_cb = cb;

    /* 1. 停 Phase1 */
    HAL_TIM_Base_Stop(hadc->htim);
    HAL_ADC_Stop_DMA(hadc->hadc_in);
    HAL_ADC_Stop_DMA(hadc->hadc_out);

    /* 2. 重设 TIM1 频率 (TRGO 触发 ADC 不变) */
    uint32_t tim_clk = HAL_RCC_GetPCLK2Freq() * 2;
    uint32_t psc = 0, arr;
    for (;;) {
        arr = tim_clk / ((psc + 1) * fs_hz);
        if (arr == 0) arr = 1;
        if (arr <= 65536) break;
        psc++;
    }
    arr -= 1;
    hadc->htim->Instance->PSC = psc;
    hadc->htim->Instance->ARR = arr;
    hadc->htim->Instance->EGR = TIM_EGR_UG;

    /*
     * 3. DMA → CIRCULAR, ADC DMNGT → CIRCULAR.
     *    只改这两处, ADC 的 TIM1_TRGO 触发/采样时间/分辨率一律不动.
     */
    hadc->hdma_in->Init.Mode = DMA_CIRCULAR;
    HAL_DMA_Init(hadc->hdma_in);

    /* ADC_CFGR.DMNGT: 01=DMA_ONESHOT → 11=DMA_CIRCULAR */
    hadc->hadc_in->Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
    ADC1->CFGR = (ADC1->CFGR & ~ADC_CFGR_DMNGT)
               | ADC_CFGR_DMNGT_0 | ADC_CFGR_DMNGT_1;

    /* 4. 启动 ADC1 DMA 环形采集 */
    HAL_ADC_Start_DMA(hadc->hadc_in, (uint32_t*)hadc->buf_vin, hadc->buf_len);

    /* 5. TIM1 更新中断 + 启动 */
    __HAL_TIM_ENABLE_IT(hadc->htim, TIM_IT_UPDATE);
    HAL_NVIC_SetPriority(TIM1_UP_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_TIM_Base_Start(hadc->htim);
}

void ADC_StopPhase2(ADC_DriverHandle* hadc)
{
    s_phase2_cb = NULL;

    HAL_TIM_Base_Stop(hadc->htim);
    __HAL_TIM_DISABLE_IT(hadc->htim, TIM_IT_UPDATE);
    HAL_ADC_Stop_DMA(hadc->hadc_in);

    /* 恢复 DMA → NORMAL, ADC DMNGT → ONE_SHOT (Phase1 可用) */
    hadc->hdma_in->Init.Mode = DMA_NORMAL;
    HAL_DMA_Init(hadc->hdma_in);

    hadc->hadc_in->Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_ONESHOT;
    ADC1->CFGR = (ADC1->CFGR & ~ADC_CFGR_DMNGT)
               | ADC_CFGR_DMNGT_0;   /* 01 = DMA_ONESHOT */
}

/* ======================== 公开 API ======================== */

/**
  * @brief  初始化 ADC 采样器 — 绑定所有 HAL 句柄指针
  *         TIM1 / DMA / ADC 硬件均在 bsp_system.c 初始化
  */
void ADC_InitHW(ADC_DriverHandle* hadc,
                uint16_t* buf_vin,
                uint16_t* buf_vout,
                uint32_t buf_len)
{
    memset(hadc, 0, sizeof(ADC_DriverHandle));

    /* 绑定 bsp_system.c 中的全局句柄 */
    hadc->hadc_in   = &hadc1;
    hadc->hadc_out  = &hadc3;
    hadc->htim      = &htim1;
    hadc->hdma_in   = &hdma_adc1;
    hadc->hdma_out  = &hdma_adc3;

    /* 用户缓冲 */
    hadc->buf_vin   = buf_vin;
    hadc->buf_vout  = buf_vout;
    hadc->buf_len   = buf_len;

    hadc->dma_done_in  = 1;
    hadc->dma_done_out = 1;

    /* 注册为回调上下文 */
    s_active = hadc;

    /* DWT 保留 (调试/其他用途) */
    DWT_Init();
}

/**
  * @brief  设定采样率, 启动一次双路同步 DMA 采集
  * @note   TIM1 时钟 = PCLK2 × 2 = 240MHz
  *         自动计算 PSC/ARR, 精度满足 1kHz~1MHz 范围
  */
void ADC_StartSampling(ADC_DriverHandle* hadc, uint32_t fs_hz, uint32_t n)
{
    if (n > hadc->buf_len) {
        n = hadc->buf_len;
    }

    /* ── 1. 停掉正在进行的采集 ── */
    HAL_TIM_Base_Stop(hadc->htim);
    HAL_ADC_Stop_DMA(hadc->hadc_in);
    HAL_ADC_Stop_DMA(hadc->hadc_out);

    /* ── 2. 根据目标采样率重设 TIM1 ARR / PSC ── */
    uint32_t tim_clk = HAL_RCC_GetPCLK2Freq() * 2;   /* 240MHz */
    uint32_t psc = 0;
    uint32_t arr;

    for (;;) {
        arr = tim_clk / ((psc + 1) * fs_hz);
        if (arr == 0) arr = 1;
        if (arr <= 65536) break;                     /* ARR 是 16 位, 范围 0~65535 */
        psc++;
    }
    arr -= 1;                                        /* ARR = 计数值 - 1 */

    hadc->htim->Instance->PSC = psc;
    hadc->htim->Instance->ARR = (uint32_t)arr;
    /* 生成 Update 事件使新 PSC/ARR 立即生效 */
    hadc->htim->Instance->EGR = TIM_EGR_UG;

    /* ── 3. 复位标志, 启动 DMA ── */
    hadc->dma_done_in  = 0;
    hadc->dma_done_out = 0;

    /*
     * HAL_ADC_Start_DMA 的原型要求 uint32_t*,
     * 此处 buf_vin/vout 是 uint16_t*, 但 DMA 已配置为半字传输,
     * 强制转换仅通过地址, 数据宽度由 DMA 句柄决定.
     */
    HAL_ADC_Start_DMA(hadc->hadc_in,  (uint32_t*)(hadc->buf_vin),  n);
    HAL_ADC_Start_DMA(hadc->hadc_out, (uint32_t*)(hadc->buf_vout), n);

    /* ── 4. 两路 ADC 均已就绪, 启动 TIM1 发送触发脉冲 ── */
    HAL_TIM_Base_Start(hadc->htim);
}

/**
  * @brief  等待两路 DMA 采集完成 (阻塞, 带超时)
  * @retval 0=成功, 1=超时
  */
uint8_t ADC_WaitDone(ADC_DriverHandle* hadc, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while (1) {
        if (hadc->dma_done_in && hadc->dma_done_out) {
            /* 采集完毕 — 先关触发, 再停 ADC */
            HAL_TIM_Base_Stop(hadc->htim);
            HAL_ADC_Stop_DMA(hadc->hadc_in);
            HAL_ADC_Stop_DMA(hadc->hadc_out);
            return 0;
        }
        if ((HAL_GetTick() - start) > timeout_ms) {
            /* 超时 — 强制停止 */
            HAL_TIM_Base_Stop(hadc->htim);
            HAL_ADC_Stop_DMA(hadc->hadc_in);
            HAL_ADC_Stop_DMA(hadc->hadc_out);
            return 1;
        }
    }
}

/**
  * @brief  获取采集数据指针 (供 Goertzel 处理)
  */
void ADC_GetData(ADC_DriverHandle* hadc,
                 uint16_t** pvin,
                 uint16_t** pvout,
                 uint32_t* pn)
{
    *pvin  = hadc->buf_vin;
    *pvout = hadc->buf_vout;
    *pn    = hadc->buf_len;
}

/**
  * @brief  DMA 传输完成回调 (从 HAL_ADC_ConvCpltCallback 转发)
  *         在 TIM+DMA 模式下, 实际完成由 HAL_ADC_ConvCpltCallback 处理,
  *         本函数保留作为兼容入口.
  */
void ADC_DMA_ConvCplt(ADC_DriverHandle* hadc)
{
    /* TIM+DMA 模式: 完成由 HAL_ADC_ConvCpltCallback 接管 */
    hadc->dma_done_in  = 1;
    hadc->dma_done_out = 1;
}
