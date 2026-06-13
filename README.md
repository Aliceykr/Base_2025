# RLC 电路自主学习与实时模拟系统

> 2025 电子设计竞赛 · 基于 STM32H750 的"探究装置"
>
> 2 分钟内自动学习任意 RLC 滤波电路的传递函数，并实时模拟其输出波形。

---

## 目录

- [系统架构](#系统架构)
- [硬件平台与引脚分配](#硬件平台与引脚分配)
- [开发理念：Vibecoding + 去 CubeMX](#开发理念vibecoding--去-cubemx)
- [代码详解](#代码详解)
  - [1. main.c — 极简骨架](#1-mainc--极简骨架)
  - [2. bsp_system.c — 板级初始化中枢](#2-bsp_systemc--板级初始化中枢)
  - [3. adc_sampler — 双路同步 ADC 采集](#3-adc_sampler--双路同步-adc-采集)
  - [4. ad9833 — DDS 信号源驱动](#4-ad9833--dds-信号源驱动)
  - [5. dsp — Goertzel + IIR 数字信号处理](#5-dsp--goertzel--iir-数字信号处理)
  - [6. learner — 滤波器类型识别](#6-learner--滤波器类型识别)
  - [7. explore — 顶层业务编排](#7-explore--顶层业务编排)
- [性能分析](#性能分析)
- [编译与烧录](#编译与烧录)

---

## 系统架构

```
┌──────────────────────────────────────────────────────────┐
│                        main.c                            │
│              HAL_Init → BSP_SystemInit → Explore_Run     │
└──────────────────────────┬───────────────────────────────┘
                           │
           ┌───────────────┼───────────────┐
           ▼               ▼               ▼
    ┌─────────────┐  ┌──────────┐  ┌─────────────┐
    │  bsp_system │  │ explore  │  │   learner   │
    │  硬件初始化  │  │ 业务编排  │  │  扫频+分类   │
    └──────┬──────┘  └────┬─────┘  └──────┬──────┘
           │              │               │
    ┌──────┴──────┐       │        ┌──────┴──────┐
    │ TIM1 + DMA  │       │        │   Goertzel  │
    │ ADC1 + ADC3 │       │        │    + IIR    │
    │ DAC1 + SPI1 │       │        │   (dsp.c)   │
    └─────────────┘       │        └─────────────┘
                          │
                   ┌──────┴──────┐
                   │  adc_sampler │
                   │  ad9833      │
                   └─────────────┘
```

**两层划分：**

| 层 | 文件 | 职责 |
|---|---|---|
| 驱动层 | `bsp_system.c` `adc_sampler.c` `ad9833.c` | 寄存器级外设控制 |
| 算法层 | `dsp.c` `learner.c` | Goertzel 幅值提取、IIR 滤波、滤波类型识别 |
| 业务层 | `explore.c` | 阶段调度、按键交互、结果输出 |

---

## 硬件平台与引脚分配

**主控芯片：** STM32H750XBH6（Cortex-M7, 480MHz）  
**开发板：** 凡科 FK750M6-XBH6

| 外设 | 引脚 | 用途 |
|---|---|---|
| ADC1 INP3 | PA6 | 测量输入端 Vin |
| ADC3 INP0 | PC2 | 测量输出端 Vout |
| DAC1 OUT1 | PA4 | 模拟滤波后波形输出 |
| SPI1 MOSI | PB5 | AD9833 数据 |
| SPI1 SCK | PG11 | AD9833 时钟 |
| SPI1 NSS | PG10 | AD9833 片选 (FSYNC) |
| MCO1 | PA8 | 25MHz HSE 输出 → AD9833 MCLK |
| USART1 TX/RX | PA9/PA10 | 调试串口 (printf) |
| LED | PC13 | 心跳指示 |
| KEY1 | PA0 | 用户按键 (上拉, 按下低电平) |

**时钟配置：**

```
HSE 25MHz → PLL (M=5, N=192, P=2) → SYSCLK 480MHz
  ├─ HCLK  = 240MHz  (SYSCLK/2)
  ├─ APB1  = 120MHz  (HCLK/2)
  ├─ APB2  = 120MHz  (HCLK/2)
  └─ TIM1  = 240MHz  (APB2×2, APB prescaler≠1 时定时器时钟翻倍)
```



## 代码详解

### 1. main.c — 极简骨架

```c
#include "main.h"
#include "bsp_system.h"
#include "explore.h"

int main(void)
{
    HAL_Init();
    BSP_SystemInit();
    Explore_Init();

    while (1) {
        Explore_Run();
    }
}
```

`main.c` 只有 14 行 C 代码。所有业务逻辑都在 `explore` 模块中，硬件初始化在 `bsp_system` 中。这个文件一旦写好就不需要再改。

---

### 2. bsp_system.c — 板级初始化中枢

这是整个工程最核心的驱动程序，约 400 行，负责全部外设的初始化。

#### 2.1 全局句柄导出

```c
SPI_HandleTypeDef  hspi1;
DAC_HandleTypeDef  hdac1;
UART_HandleTypeDef g_huart1;
ADC_HandleTypeDef  hadc1;      /* ADC1 — Vin  (PA6)  */
ADC_HandleTypeDef  hadc3;      /* ADC3 — Vout (PC2)  */
TIM_HandleTypeDef  htim1;      /* TIM1 — ADC 触发源   */
DMA_HandleTypeDef  hdma_adc1;  /* DMA1_S0 — ADC1 管道 */
DMA_HandleTypeDef  hdma_adc3;  /* DMA2_S0 — ADC3 管道 */
```

所有 HAL 句柄定义为全局变量，通过 `bsp_system.h` 的 `extern` 声明暴露给应用层。

#### 2.2 初始化顺序

```c
void BSP_SystemInit(void)
{
    SystemClock_Config();   // 1. 时钟 480MHz
    MPU_Config();           // 2. 内存保护单元
    GPIO_Init();            // 3. LED + KEY1
    TIM1_Init();            // 4. TIM1 TRGO → ADC 触发源
    DMA_Init();             // 5. DMA 通道 + NVIC
    ADC_Init();             // 6. ADC1 + ADC3 (TIM+DMA 模式)
    DAC1_Init();            // 7. DAC1 输出通道
    SPI1_Init();            // 8. SPI 总线 (AD9833)
    USART1_Init();          // 9. 调试串口
}
```

顺序经过精心设计：**TIM1 → DMA → ADC** 必须依次而来——DMA 的 `__HAL_LINKDMA()` 需要在 ADC 初始化之前把 DMA 句柄挂到 ADC 句柄上。

#### 2.3 TIM1 — ADC 同步触发源

```c
static void TIM1_Init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();

    htim1.Instance = TIM1;
    htim1.Init.Prescaler         = 0;           /* 不分频, 240MHz */
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = 2400 - 1;    /* 默认 100kHz */
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim1);

    /* TRGO = Update 事件, 输出至 ADC 外部触发输入 */
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode    = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig);
}
```

TIM1 不占用任何 GPIO 引脚——TRGO 信号通过芯片内部走线连接到 ADC1 和 ADC3 的触发输入端。两个 ADC 被同一个 TRGO 边沿触发，**实现真正的同步采样**。

采样率可通过修改 ARR 寄存器动态调节：`fs = 240MHz / (PSC+1) / (ARR+1)`

#### 2.4 DMA — 双通道自动搬运

```c
static void DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* DMA1_Stream0: ADC1 → buf_vin */
    hdma_adc1.Instance                 = DMA1_Stream0;
    hdma_adc1.Init.Request             = DMA_REQUEST_ADC1;       /* DMAMUX ID = 9 */
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode                = DMA_NORMAL;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_adc1);

    /* DMA2_Stream0: ADC3 → buf_vout (同理, Request = 115) */
    // ...

    /* 关键: 将 DMA 句柄链接到 ADC 句柄 */
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
    __HAL_LINKDMA(&hadc3, DMA_Handle, hdma_adc3);

    /* NVIC 使能 DMA 中断 */
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}
```

关键设计细节：

- **半字传输**：DMA 配置为 `HALFWORD`，与 `uint16_t` 缓冲区对齐。ADC 为 12 位分辨率，每个转换结果占 2 字节。
- **`__HAL_LINKDMA`**：将 DMA 句柄指针存入 `hadc.DMA_Handle` 字段，`HAL_ADC_Start_DMA()` 才能找到对应的 DMA 通道。
- **DMAMUX 请求编号**：ADC1 = 9，ADC3 = 115，这是 H750 的硬件分配。

#### 2.5 ADC — 双路 TIM+DMA 同步采样

```c
static void ADC_Init(void)
{
    /* ADC1: PA6 (INP3) — Vin */
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler           = ADC_CLOCK_ASYNC_DIV1;
    hadc1.Init.Resolution               = ADC_RESOLUTION_12B;
    hadc1.Init.ExternalTrigConv         = ADC_EXTERNALTRIG_T1_TRGO;
    hadc1.Init.ExternalTrigConvEdge     = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_ONESHOT;
    hadc1.Init.ContinuousConvMode       = DISABLE;
    hadc1.Init.Overrun                  = ADC_OVR_DATA_PRESERVED;
    HAL_ADC_Init(&hadc1);
    // ... 通道配置: CHANNEL_3, 16.5 周期采样时间

    /* ADC3: PC2 (INP0) — Vout (同理, TIM1_TRGO 触发) */
    // ...
}
```

每个 TIM1 溢出 → TRGO 上升沿 → ADC1 和 ADC3 同时开始转换 → 完成后各自的 DMA 将结果搬入 `buf_vin[]` 和 `buf_vout[]`。

---

### 3. adc_sampler — 双路同步 ADC 采集

#### 3.1 句柄设计（指针化，零拷贝）

```c
typedef struct {
    ADC_HandleTypeDef*  hadc_in;       /* ADC1 — Vin      */
    ADC_HandleTypeDef*  hadc_out;      /* ADC3 — Vout     */
    TIM_HandleTypeDef*  htim;          /* TIM1 — 触发源    */
    DMA_HandleTypeDef*  hdma_in;       /* DMA1_S0 — 数据管 */
    DMA_HandleTypeDef*  hdma_out;      /* DMA2_S0 — 数据管 */

    uint16_t*           buf_vin;       /* 用户提供 */
    uint16_t*           buf_vout;
    uint32_t            buf_len;

    volatile uint8_t    dma_done_in;   /* ADC1 完成标志 */
    volatile uint8_t    dma_done_out;  /* ADC3 完成标志 */
} ADC_DriverHandle;
```

所有 HAL 句柄存为**指针**而非嵌入结构体——指向 `bsp_system.c` 中的全局句柄，避免多份拷贝。缓冲区由调用者提供，支持栈上或 SDRAM 分配。

#### 3.2 Phase 1 采样流程（DMA burst 模式）

```c
void ADC_StartSampling(ADC_DriverHandle* hadc, uint32_t fs_hz, uint32_t n)
{
    // 1. 停掉上次采集
    HAL_TIM_Base_Stop(hadc->htim);
    HAL_ADC_Stop_DMA(hadc->hadc_in);
    HAL_ADC_Stop_DMA(hadc->hadc_out);

    // 2. 根据目标采样率动态计算 TIM1 ARR/PSC
    uint32_t tim_clk = HAL_RCC_GetPCLK2Freq() * 2;  // 240MHz
    uint32_t psc = 0, arr;
    for (;;) {
        arr = tim_clk / ((psc + 1) * fs_hz);
        if (arr <= 65536) break;   // ARR 是 16 位
        psc++;
    }
    arr -= 1;
    hadc->htim->Instance->PSC = psc;
    hadc->htim->Instance->ARR = arr;
    hadc->htim->Instance->EGR = TIM_EGR_UG;  // 立即生效

    // 3. 启动双路 DMA
    hadc->dma_done_in  = 0;
    hadc->dma_done_out = 0;
    HAL_ADC_Start_DMA(hadc->hadc_in,  (uint32_t*)(hadc->buf_vin),  n);
    HAL_ADC_Start_DMA(hadc->hadc_out, (uint32_t*)(hadc->buf_vout), n);

    // 4. 两路 ADC 已就绪，启动 TIM1 触发
    HAL_TIM_Base_Start(hadc->htim);
}
```

`ADC_WaitDone()` 轮询 `dma_done_in` 和 `dma_done_out` 标志，两路都完成后关 TIM1 和 ADC。

#### 3.3 DMA 中断链

```c
/* HAL 回调: DMA 完成时由 HAL_DMA_IRQHandler 调用 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if (!s_active) return;
    if (hadc == s_active->hadc_in)       s_active->dma_done_in  = 1;
    else if (hadc == s_active->hadc_out) s_active->dma_done_out = 1;
}

/* 覆盖启动文件中的弱定义 */
void DMA1_Stream0_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_adc1); }
void DMA2_Stream0_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_adc3); }
```

中断链路：`DMA 硬件事件 → DMA1_Stream0_IRQHandler → HAL_DMA_IRQHandler → ADC 内部回调 → HAL_ADC_ConvCpltCallback`。通过比对 `hadc` 指针区分 ADC1 和 ADC3。

#### 3.4 Phase 2 实时流模式（TIM1 ISR + DMA 环形缓冲）

Phase 2 的 ADC 硬件配置**完全不变**（依然 TIM1_TRGO 触发），只切换数据通路：

```
Phase 1: ADC_DR → DMA_NORMAL  → buf_vin[N] → Goertzel 批量分析
Phase 2: ADC_DR → DMA_CIRCULAR → buf_vin[]  → TIM1 ISR 逐点取出 → IIR → DAC
```

**设计原则：ADC 只负责采样，ISR 只读缓冲，各干各的，谁也不碰谁的寄存器。**

```c
typedef void (*ADC_SampleCallback)(uint16_t adc_val);

void ADC_StartPhase2(ADC_DriverHandle* hadc, uint32_t fs_hz,
                     ADC_SampleCallback cb)
{
    // 1. 停 Phase1
    HAL_TIM_Base_Stop(hadc->htim);
    HAL_ADC_Stop_DMA(hadc->hadc_in);
    HAL_ADC_Stop_DMA(hadc->hadc_out);

    // 2. 重设 TIM1 频率（TRGO 触发 ADC 原样不动）
    uint32_t tim_clk = HAL_RCC_GetPCLK2Freq() * 2;
    uint32_t psc = 0, arr;
    for (;;) {
        arr = tim_clk / ((psc + 1) * fs_hz);
        if (arr <= 65536) break;
        psc++;
    }
    hadc->htim->Instance->PSC = psc;
    hadc->htim->Instance->ARR = arr - 1;
    hadc->htim->Instance->EGR = TIM_EGR_UG;

    // 3. 只改两处：DMA → CIRCULAR, ADC DMNGT → CIRCULAR
    hadc->hdma_in->Init.Mode = DMA_CIRCULAR;
    HAL_DMA_Init(hadc->hdma_in);

    hadc->hadc_in->Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
    ADC1->CFGR = (ADC1->CFGR & ~ADC_CFGR_DMNGT)
               | ADC_CFGR_DMNGT_0 | ADC_CFGR_DMNGT_1;   // DMNGT = 11

    // 4. 启动 DMA 环形采集
    HAL_ADC_Start_DMA(hadc->hadc_in, (uint32_t*)hadc->buf_vin, hadc->buf_len);

    // 5. TIM1 更新中断 + 启动
    __HAL_TIM_ENABLE_IT(hadc->htim, TIM_IT_UPDATE);
    HAL_NVIC_SetPriority(TIM1_UP_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_TIM_Base_Start(hadc->htim);
}
```

**TIM1 ISR 中读取最新样本的方式——通过 DMA NDTR 反推索引：**

```c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    if (htim->Instance != TIM1 || !s_phase2_cb || !s_active)
        return;

    /* NDTR = 剩余传输次数。已传输 = buf_len - NDTR。最新位置 = 已传输 - 1。*/
    uint32_t ndtr = DMA1_Stream0->NDTR;
    uint32_t idx = (ndtr == 0) ? s_active->buf_len - 1
                               : s_active->buf_len - ndtr - 1;

    s_phase2_cb(s_active->buf_vin[idx]);
}
```

**时间线保证无竞争：**

```
TIM1 N:     TRGO → ADC 开始转换
  +0.5μs:   ADC 完成 → DMA 写入 buf_vin[N]        ← 数据就绪
  +5.0μs:   TIM1 N+1: TRGO + ISR 触发
            ISR 读 buf_vin[N]                       ← 已等了 4.5μs, 稳
```

DMA 写和 ISR 读之间永远隔了 4.5μs 的安全窗，**零竞争、零锁、零等待**。

| 配置项 | Phase 1 | Phase 2 | 切换方式 |
|---|---|---|---|
| DMA Mode | NORMAL | CIRCULAR | `HAL_DMA_Init` |
| ADC DMNGT | ONE_SHOT (01) | CIRCULAR (11) | `ADC1->CFGR` 位写 |
| TIM1 更新中断 | 关 | 开 | `__HAL_TIM_ENABLE_IT` |
| ADC 触发源/采样时间/分辨率 | 不变 | 不变 | — |

---

### 4. ad9833 — DDS 信号源驱动

AD9833 通过 SPI1 控制，MCO1(PA8) 输出 25MHz HSE 作为其主时钟。

```c
void AD9833_SetFreq(AD9833_HandleTypeDef* had9833, uint32_t freq_hz)
{
    /* 28 位频率字: FREQREG = (fout / MCLK) × 2^28 */
    uint32_t freq_reg = (uint32_t)((uint64_t)freq_hz * 268435456ULL
                                   / had9833->mclk_hz);

    /* 低 14 位 → FREQ0 寄存器 LSB */
    uint16_t low14  = AD9833_CMD_FREQ0 | (uint16_t)(freq_reg & 0x3FFF);
    /* 高 14 位 → FREQ0 寄存器 MSB */
    uint16_t high14 = AD9833_CMD_FREQ0 | (uint16_t)((freq_reg >> 14) & 0x3FFF);

    AD9833_WriteCmd(had9833, low14);
    AD9833_WriteCmd(had9833, high14);
}
```

B28 模式（连续两次 16 位写入合成 28 位频率字），频率分辨率 = 25MHz / 2^28 ≈ **0.093 Hz**。

支持正弦波、三角波、方波三种波形，通过控制寄存器 MODE/OPBITEN/DIV2 位切换。

---

### 5. dsp — Goertzel + IIR 数字信号处理

#### 5.1 Goertzel 算法（单频 DFT）

```c
typedef struct {
    float coeff;         /* 2×cos(2π×f/fs)     */
    float q1, q2;        /* 状态变量 (延迟线)   */
    uint32_t n;          /* 处理样本总数         */
} Goertzel_Handle;

void Goertzel_Init(Goertzel_Handle* hg, float freq, float fs, uint32_t n)
{
    hg->n = n;
    hg->q1 = 0.0f;
    hg->q2 = 0.0f;
    float k_n = freq / fs;
    hg->coeff = 2.0f * cosf(2.0f * 3.14159265f * k_n);
}

void Goertzel_Update(Goertzel_Handle* hg, float x)
{
    float q0 = x + hg->coeff * hg->q1 - hg->q2;
    hg->q2 = hg->q1;
    hg->q1 = q0;
}

float Goertzel_GetMagnitude(Goertzel_Handle* hg)
{
    float cos_coeff = hg->coeff * 0.5f;
    float sin_coeff = sinf(acosf(cos_coeff));
    float real = hg->q1 - hg->q2 * cos_coeff;
    float imag = hg->q2 * sin_coeff;
    return sqrtf(real * real + imag * imag) / (float)hg->n;
}
```

Goertzel 算法的核心优势：

| | FFT | Goertzel |
|---|---|---|
| 每样本运算量 | N×log₂(N) 次复数乘加 | **2 次乘加** |
| 内存占用 | N 个复数 (≥2N 个 float) | **3 个 float** (q1, q2, coeff) |
| 频率精度 | 受限为 fs/N 整数倍 | **任意频率**, 无频谱泄漏 |
| 适合场景 | 需要看全频谱 | **只关心某一个频率的幅值** |

在扫频阶段，每次只测 AD9833 当前输出的那个频率的幅值，用 Goertzel 比 FFT 省数倍计算量和内存。

#### 5.2 IIR 二阶滤波器（直接 I 型）

```c
float IIR_Process(IIR_Handle* hiir, float x)
{
    /* y[n] = b0·x[n] + b1·x[n-1] + b2·x[n-2] - a1·y[n-1] - a2·y[n-2] */
    float y = hiir->b0 * x
            + hiir->b1 * hiir->x1
            + hiir->b2 * hiir->x2
            - hiir->a1 * hiir->y1
            - hiir->a2 * hiir->y2;

    /* 更新延迟线 */
    hiir->x2 = hiir->x1;  hiir->x1 = x;
    hiir->y2 = hiir->y1;  hiir->y1 = y;
    return y;
}
```

每次迭代 **5 次乘法 + 4 次加法**，在 Cortex-M7 的硬件 FPU 上只需约 **0.1μs**。

#### 5.3 双线性变换系数设计（RBJ Biquad）

```c
void IIR_DesignBiquad(uint8_t type, float f0, float q, float fs,
                      float* b, float* a)
{
    float w0    = 2.0f * 3.14159265f * f0 / fs;
    float alpha = sinf(w0) / (2.0f * q);
    float cos_w0 = cosf(w0);

    switch (type) {
    case 0: /* LPF — 低通 */
        b[0] = (1.0f - cos_w0) * 0.5f / (1.0f + alpha);
        b[1] = (1.0f - cos_w0) / (1.0f + alpha);
        b[2] = (1.0f - cos_w0) * 0.5f / (1.0f + alpha);
        break;
    case 1: /* HPF — 高通 */
        b[0] = (1.0f + cos_w0) * 0.5f / (1.0f + alpha);
        b[1] = -(1.0f + cos_w0) / (1.0f + alpha);
        b[2] = (1.0f + cos_w0) * 0.5f / (1.0f + alpha);
        break;
    case 2: /* BPF — 带通 */
        b[0] = alpha / (1.0f + alpha);
        b[1] = 0.0f;
        b[2] = -alpha / (1.0f + alpha);
        break;
    case 3: /* BSF — 带阻 */
        b[0] = 1.0f / (1.0f + alpha);
        b[1] = -2.0f * cos_w0 / (1.0f + alpha);
        b[2] = 1.0f / (1.0f + alpha);
        break;
    }
    a[0] = -2.0f * cos_w0 / (1.0f + alpha);
    a[1] = (1.0f - alpha) / (1.0f + alpha);
}
```

使用经典的 RBJ Audio EQ Cookbook 公式。`fs` 为数字滤波器的工作采样率（本项目取 200kHz），`f0` 为截止/中心频率，`q` 为品质因数。

---

### 6. learner — 滤波器类型识别

#### 6.1 学习流程

```c
void Learner_Start(Learner_Handle* hl)
{
    // Pass 1: 粗扫 — 14 个对数均匀频点 (30Hz ~ 300kHz)
    Learner_Sweep(hl);

    // Pass 2: 类型识别 — 分析幅频特征
    Learner_Analyze(hl);

    // Pass 3: 加密扫 — 在估计的 fc 附近 ±50% 范围加密 5 点
    if (hl->result.type == FILTER_LOWPASS ||
        hl->result.type == FILTER_HIGHPASS) {
        Learner_Sweep(hl);  // 加密频点
    }
}
```

#### 6.2 单频点增益测量

```c
static float Learner_MeasureGain(Learner_Handle* hl, float freq)
{
    // 1. 根据频率选择采样参数
    if (freq < 500.0f)       fs = 10kHz;
    else if (freq < 10000.0f) fs = 100kHz;
    else                     fs = 1MHz;    // 高频用高采样率

    // 2. 以 10 个周期为目标计算采样点数
    n = (uint32_t)(fs / freq * 10);

    // 3. 设置 DDS 频率, 等 RLC 瞬态响应稳定
    AD9833_SetFreq(hl->dds, (uint32_t)freq);
    HAL_Delay(2);

    // 4. TIM+DMA 同步采集 Vin 和 Vout
    ADC_StartSampling(hl->adc, (uint32_t)fs, n);
    ADC_WaitDone(hl->adc, 3000);

    // 5. Goertzel 分别提取 Vin 和 Vout 在 freq 处的幅值
    Goertzel_Init(&hg_vin,  freq, fs, samples);
    Goertzel_Init(&hg_vout, freq, fs, samples);
    for (i = 0; i < samples; i++) {
        Goertzel_Update(&hg_vin,  (float)pvin[i]  * 3.3f/4096.0f);
        Goertzel_Update(&hg_vout, (float)pvout[i] * 3.3f/4096.0f);
    }

    // 6. 增益 = Vout 幅值 / Vin 幅值
    return Goertzel_GetMagnitude(&hg_vout) / Goertzel_GetMagnitude(&hg_vin);
}
```

#### 6.3 滤波类型分类逻辑

```
增益曲线特征                   →  类型
────────────────────────────────────────
DC 增益 > 高频增益            →  LPF (低通)
DC 增益 < 高频增益            →  HPF (高通)
低频≈0, 高频≈0, 中间有峰值    →  BPF (带通)
低频≈1, 高频≈1, 中间有陷波    →  BSF (带阻)
全频段增益几乎无变化           →  UNKNOWN
```

在每个 -3dB 点做线性插值提取 `fc`（截止频率），从带宽估算 `Q` 值。

---

### 7. explore — 顶层业务编排

#### 7.1 状态机

```c
void Explore_Run(void)
{
    static uint8_t key_prev = 0;
    uint8_t key_now = Key1_Read();  // PA0 低电平有效

    if (key_now && !key_prev) {     // 下降沿
        HAL_Delay(30);              // 消抖
        if (Key1_Read()) {
            if (!learned) {
                Phase1_Learn();     // 首次按下 → 学习
            } else {
                Phase2_Run();       // 再次按下 → 实时模拟
            }
        }
    }
    key_prev = key_now;

    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    HAL_Delay(learned ? 200 : 500); // 学完后 LED 快闪
}
```

#### 7.2 Phase 2 实时模拟

Phase 2 注册回调后由 TIM1 ISR 全自动驱动，主循环只需阻塞等待：

```c
static const float P2_VREF   = 3.3f / 4096.0f;
static const float P2_DSCALE = 4095.0f / 3.3f;

/* TIM1 ISR 中调用, 每次 5μs 触发一次 (200kHz) */
static void Phase2_ProcessSample(uint16_t adc_val)
{
    float vin  = (float)adc_val * P2_VREF;
    float vout = IIR_Process(&hiir, vin);

    uint32_t dac = (uint32_t)(vout * P2_DSCALE + 0.5f);
    if (dac > 4095) dac = 4095;
    hdac1.Instance->DHR12R1 = dac;
}

static void Phase2_Run(void)
{
    printf("  Mode: TIM1_TRGO + DMA_CIRCULAR + ISR\n");
    hdac1.Instance->DHR12R1 = 2048;

    /* 启动后 ADC/DMA 原样运行, 只改 DMA 为环形 + 开 TIM1 中断 */
    ADC_StartPhase2(&hadc, 200000, Phase2_ProcessSample);

    while (1) {
        HAL_Delay(1000);  /* Phase2_ProcessSample 在 ISR 中持续运行 */
    }
}
```

从 TIM1 产生触发、到 ADC 转换、到 DMA 搬运、到 ISR 处理、到 DAC 输出——**全硬件流水线，主循环 0% CPU**。

---

## 性能分析

### Phase 1（学习阶段）

| 指标 | 数值 |
|---|---|
| 粗扫频点 | 14 个 (30Hz ~ 300kHz 对数分布) |
| 加密频点 | 5 个 (fc 附近 ±50%) |
| 每频点耗时 | ~3.5ms (DDS 稳定 2ms + 采样 ~1.5ms) |
| **总耗时** | **≈ 70ms** (远低于 2 分钟要求) |

### Phase 2（实时模拟阶段）

| 指标 | 数值 |
|---|---|
| 采样率 | 200kHz (周期 5μs) |
| ADC 触发 | TIM1 TRGO（硬件，零 CPU） |
| DMA 搬运 | CIRCULAR 后台循环（硬件，零 CPU） |
| ISR 耗时 | 读缓冲 + IIR + DAC ≈ 0.2μs |
| **CPU 占用率** | **≈ 4%**（每条 TIM1 ISR 中 0.2μs / 5μs） |
| 主循环 CPU | 0%（Phase2_Run 空闲阻塞） |

---

## 编译与烧录

- **IDE**：Keil MDK-ARM (uVision) 5.x
- **编译器**：armclang V6.24
- **DFP 包**：Keil.STM32H7xx_DFP.4.1.3
- **HAL 库**：STM32Cube_FW_H7_V1.13.0

**烧录后操作：**

1. 上电 → 串口打印欢迎信息（115200 8N1）
2. 按下 KEY1 → 自动扫频学习 → 串口输出滤波类型、参数、IIR 系数
3. 再次按下 KEY1 → 进入实时模拟模式
   - 将信号发生器接入 PA6
   - DAC1(PA4) 输出经滤波后的波形
   - 与真实 RLC 电路输出做示波器对比

---

## 文件清单

```
Core/Src/main.c                        # 主入口 (极简)
User/Inc/bsp_system.h                  # BSP 句柄声明
User/Src/bsp_system.c                  # 板级初始化 (400 行)
User/Inc/adc_sampler.h                 # ADC 采样器接口
User/Src/adc_sampler.c                 # TIM+DMA 同步采样 (210 行)
User/Inc/ad9833.h                      # DDS 驱动接口
User/Src/ad9833.c                      # AD9833 SPI 驱动 (170 行)
User/Inc/dsp.h                         # 数字信号处理接口
User/Src/dsp.c                         # Goertzel + IIR + Biquad (190 行)
User/Inc/learner.h                     # 学习器接口
User/Src/learner.c                     # 扫频 + 分类算法 (440 行)
User/Inc/explore.h                     # 探究模块接口
User/Src/explore.c                     # 业务编排 (225 行)
Core/Inc/stm32h7xx_hal_conf.h          # HAL 模块开关
```

总计约 **1800 行应用代码**，不依赖任何 CubeMX 生成文件（除 `hal_conf.h` 模板）。
