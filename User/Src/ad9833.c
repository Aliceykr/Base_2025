/**
  ******************************************************************************
  * @file    ad9833.c
  * @brief   AD9833 DDS 信号发生器驱动实现
  *          SPI1 硬件 NSS(PG10) 自动控制 FSYNC 时序
  ******************************************************************************
  */
#include "ad9833.h"

/* AD9833 寄存器命令 (D15:D14 决定目标寄存器) */
#define AD9833_CMD_CTRL      0x0000  /* 00 = 控制寄存器 */
#define AD9833_CMD_FREQ0     0x4000  /* 01 = FREQ0 频率寄存器 */
#define AD9833_CMD_FREQ1     0x8000  /* 10 = FREQ1 (不使用) */
#define AD9833_CMD_PHASE0    0xC000  /* 11 = PHASE0 相位寄存器 */

/* 控制寄存器 bit 定义 */
#define AD9833_CTRL_B28      (1 << 13)  /* 连续两次16位写, 合成28位频率 */
#define AD9833_CTRL_HLB      (1 << 12)  /* B28=0时: 1=写高14位, 0=写低14位 */
#define AD9833_CTRL_FSEL     (1 << 11)  /* 频率寄存器选择: 0=FREQ0, 1=FREQ1 */
#define AD9833_CTRL_PSEL     (1 << 10)  /* 相位寄存器选择 */
#define AD9833_CTRL_RESET    (1 << 9)   /* 1=复位, 输出中电平 */
#define AD9833_CTRL_SLEEP1   (1 << 8)   /* 1=DAC 休眠 */
#define AD9833_CTRL_SLEEP12  (1 << 7)   /* 1=MCLK 禁止 */
#define AD9833_CTRL_OPBITEN  (1 << 6)   /* 1=使能方波/三角波输出 */
#define AD9833_CTRL_SIGN_PIB (1 << 5)   /* 方波模式选择 */
#define AD9833_CTRL_DIV2     (1 << 4)   /* 1=MSB/2, 0=MSB 直出 (方波) */
#define AD9833_CTRL_MODE     (1 << 3)   /* 1=三角波, 0=正弦波 (OPBITEN=0时) */

/* ======================== 内部函数 ======================== */

/**
  * @brief  通过 SPI 向 AD9833 写入一个 16 位命令
  *         SPI1 硬件 NSS(PG10) 自动控制 FSYNC:
  *         传输前拉低 → 移位16位 → 传输完拉高
  * @param  had9833 : AD9833 句柄
  * @param  cmd     : 16 位命令字
  */
static void AD9833_WriteCmd(AD9833_HandleTypeDef* had9833, uint16_t cmd)
{
    /*
     * SPI_DATASIZE_16BIT 模式下, HAL_SPI_Transmit 发送一个 16 位帧.
     * STM32 是小端, 但 SPI 硬件从数据寄存器读取完整 16 位值后以 MSB 先移出,
     * 因此直接传 uint16_t 地址即可, 无需手动调整字节序.
     */
    if (HAL_SPI_Transmit(had9833->hspi, (uint8_t*)&cmd, 1, 100) != HAL_OK) {
        Error_Handler();
    }
}

/* ======================== 公开 API ======================== */

void AD9833_Init(AD9833_HandleTypeDef* had9833, SPI_HandleTypeDef* hspi)
{
    /* 保存 SPI 句柄 */
    had9833->hspi = hspi;
    had9833->mclk_hz = 25000000;  /* MCO1 输出 HSE = 25MHz */
    had9833->current_wave = AD9833_WAVE_SINE;

    /*
     * 配置 MCO1 (PA8) 输出 HSE 25MHz 给 AD9833 的 MCLK 引脚.
     * HAL_RCC_MCOConfig 会自动配置 PA8 为 AF0 模式.
     */
    HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_HSE, RCC_MCODIV_1);

    /*
     * 初始化 AD9833:
     * 1. 写入控制字, 置 RESET=1, B28=1:
     *    - RESET=1: 复位 DAC, 输出拉至中电平
     *    - B28=1:   允许连续两次 16 位写来设置 28 位频率
     *    - FSEL=0:  使用 FREQ0 寄存器
     *    - PSEL=0:  使用 PHASE0 寄存器
     */
    AD9833_WriteCmd(had9833, AD9833_CMD_CTRL
                              | AD9833_CTRL_B28
                              | AD9833_CTRL_RESET);

    /* 设置初始频率为 1kHz */
    AD9833_SetFreq(had9833, 1000);

    /* 设置相位为 0 */
    AD9833_WriteCmd(had9833, AD9833_CMD_PHASE0 | 0x0000);

    /* 退出复位, 选择 B28=1, 默认正弦波输出 */
    AD9833_WriteCmd(had9833, AD9833_CMD_CTRL | AD9833_CTRL_B28);
}

void AD9833_SetFreq(AD9833_HandleTypeDef* had9833, uint32_t freq_hz)
{
    /* AD9833 最高输出频率为 MCLK/2 */
    if (freq_hz > (had9833->mclk_hz / 2)) {
        freq_hz = had9833->mclk_hz / 2;
    }

    /*
     * 28 位频率字计算公式:
     *   FREQREG = (freq_hz / MCLK) * 2^28
     * 对于 MCLK = 25MHz:
     *   分辨率 = 25MHz / 2^28 ≈ 0.093 Hz
     */
    uint32_t freq_reg = (uint32_t)((uint64_t)freq_hz * 268435456ULL
                                   / had9833->mclk_hz);

    /* 低 14 位: cmd = 0x4000 | (freq & 0x3FFF) */
    uint16_t low14 = AD9833_CMD_FREQ0 | (uint16_t)(freq_reg & 0x3FFF);

    /* 高 14 位: cmd = 0x4000 | ((freq >> 14) & 0x3FFF) */
    uint16_t high14 = AD9833_CMD_FREQ0 | (uint16_t)((freq_reg >> 14) & 0x3FFF);

    /*
     * B28=1 模式下, 连续写入低14位→高14位, AD9833 内部自动拼接.
     * 硬件 NSS 在两次写入之间会短暂拉高 (FSYNC 高电平), 这是正常的帧间隔.
     */
    AD9833_WriteCmd(had9833, low14);
    AD9833_WriteCmd(had9833, high14);
}

void AD9833_SetWave(AD9833_HandleTypeDef* had9833, uint8_t wave)
{
    uint16_t ctrl = AD9833_CMD_CTRL | AD9833_CTRL_B28;

    switch (wave) {
    case AD9833_WAVE_TRIANGLE:
        /*
         * 三角波: MODE=1, OPBITEN=0
         * AD9833 内部 DAC 输出三角波
         */
        ctrl |= AD9833_CTRL_MODE;
        break;

    case AD9833_WAVE_SQUARE:
        /*
         * 方波: OPBITEN=1, DIV2=1 → MSB/2 输出
         * MSB/2 模式提供 50% 占空比方波, 频率 = f/2
         */
        ctrl |= AD9833_CTRL_OPBITEN;
        ctrl |= AD9833_CTRL_DIV2;
        break;

    case AD9833_WAVE_SINE:
    default:
        /*
         * 正弦波: MODE=0, OPBITEN=0 (默认)
         */
        break;
    }

    AD9833_WriteCmd(had9833, ctrl);
    had9833->current_wave = wave;
}

void AD9833_Enable(AD9833_HandleTypeDef* had9833, uint8_t enable)
{
    if (enable) {
        /* 退出复位: 正常输出 */
        AD9833_WriteCmd(had9833, AD9833_CMD_CTRL | AD9833_CTRL_B28);
    } else {
        /* 进入复位: 输出中电平 */
        AD9833_WriteCmd(had9833, AD9833_CMD_CTRL
                                | AD9833_CTRL_B28
                                | AD9833_CTRL_RESET);
    }
}

void AD9833_Reset(AD9833_HandleTypeDef* had9833)
{
    AD9833_Enable(had9833, 0);
}
