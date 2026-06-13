/**
  ******************************************************************************
  * @file    dsp.h
  * @brief   数字信号处理头文件
  *          Goertzel 算法 (单频DFT) + IIR 二阶滤波器 + 系数生成
  ******************************************************************************
  */
#ifndef __DSP_H__
#define __DSP_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* ==================== Goertzel 算法 ==================== */

/**
  * @brief Goertzel 算法句柄
  *        比 FFT 省内存, 只需计算单个指定频率的幅值
  */
typedef struct {
    float coeff;    /* 2*cos(2*PI*k/N) — 由目标频率和采样率决定 */
    float q1, q2;   /* 状态变量 (延迟线) */
    uint32_t n;     /* 处理的样本总数 */
} Goertzel_Handle;

/**
  * @brief  初始化 Goertzel 算法
  * @param  hg   : Goertzel 句柄
  * @param  freq : 目标频率 (Hz)
  * @param  fs   : 采样率 (Hz)
  * @param  n    : 采样点数
  */
void Goertzel_Init(Goertzel_Handle* hg, float freq, float fs, uint32_t n);

/**
  * @brief  输入一个样本, 迭代更新状态
  * @param  hg : Goertzel 句柄
  * @param  x  : 输入样本值 (float)
  */
void Goertzel_Update(Goertzel_Handle* hg, float x);

/**
  * @brief  处理完 N 个样本后, 获取该频率分量的幅值
  * @param  hg : Goertzel 句柄
  * @return 幅值
  */
float Goertzel_GetMagnitude(Goertzel_Handle* hg);

/**
  * @brief  便捷函数: 对指定数据计算目标频率的幅值
  * @param  samples : 输入数据数组
  * @param  n       : 数组长度
  * @param  freq    : 目标频率
  * @param  fs      : 采样率
  * @return 幅值
  */
float Goertzel_Process(float* samples, uint32_t n, float freq, float fs);

/* ==================== IIR 滤波器 ==================== */

/**
  * @brief 二阶 IIR 滤波器句柄 (直接 I 型)
  *        差分方程: y[n] = b0*x + b1*x1 + b2*x2 - a1*y1 - a2*y2
  */
typedef struct {
    float b0, b1, b2;  /* 前馈系数 (分子) */
    float a1, a2;      /* 反馈系数 (分母, 不含a0) */
    float x1, x2;      /* 输入延迟线 */
    float y1, y2;      /* 输出延迟线 */
} IIR_Handle;

/**
  * @brief  初始化 IIR 滤波器, 清零延迟线
  * @param  hiir : IIR 句柄
  * @param  b    : 前馈系数 [b0, b1, b2]
  * @param  a    : 反馈系数 [a1, a2] (不含 a0)
  */
void IIR_Init(IIR_Handle* hiir, float* b, float* a);

/**
  * @brief  对单个样本进行 IIR 滤波
  * @param  hiir : IIR 句柄
  * @param  x    : 输入样本
  * @return 滤波后输出样本
  */
float IIR_Process(IIR_Handle* hiir, float x);

/**
  * @brief  清除 IIR 延迟线 (用于频率切换时)
  * @param  hiir : IIR 句柄
  */
void IIR_Reset(IIR_Handle* hiir);

/* ==================== IIR 系数设计 ==================== */

/**
  * @brief  基于双线性变换生成二阶 IIR 系数
  *         H(s) → 预畸变 → 双线性变换 → H(z)
  * @param  type : 滤波器类型 (0=LPF, 1=HPF, 2=BPF, 3=BSF)
  * @param  f0   : 截止频率 (LPF/HPF) 或中心频率 (BPF/BSF) (Hz)
  * @param  q    : 品质因数
  * @param  fs   : 数字滤波器采样率 (Hz, 与复现阶段 ADC 采样率一致)
  * @param  b    : 输出前馈系数 [b0, b1, b2] (长度 >= 3)
  * @param  a    : 输出反馈系数 [a1, a2] (长度 >= 2)
  */
void IIR_DesignBiquad(uint8_t type, float f0, float q, float fs,
                      float* b, float* a);

#ifdef __cplusplus
}
#endif

#endif /* __DSP_H__ */
