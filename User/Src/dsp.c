/**
  ******************************************************************************
  * @file    dsp.c
  * @brief   数字信号处理实现
  *          Goertzel 算法 + IIR 二阶滤波器 + 双线性变换系数设计
  ******************************************************************************
  */
#include "dsp.h"
#include <math.h>

/* ==================== Goertzel 算法 ==================== */

void Goertzel_Init(Goertzel_Handle* hg, float freq, float fs, uint32_t n)
{
    hg->n = n;
    hg->q1 = 0.0f;
    hg->q2 = 0.0f;

    /*
     * 计算 DFT bin 索引: k = N * f / fs
     * 系数: coeff = 2 * cos(2 * PI * k / N)
     */
    float k_n = freq / fs;           /* k/N 归一化频率 */
    hg->coeff = 2.0f * cosf(2.0f * 3.14159265f * k_n);
}

void Goertzel_Update(Goertzel_Handle* hg, float x)
{
    /*
     * Goertzel 迭代核心公式:
     *   Q0 = x[n] + coeff * Q1 - Q2
     *   Q2 = Q1
     *   Q1 = Q0
     */
    float q0 = x + hg->coeff * hg->q1 - hg->q2;
    hg->q2 = hg->q1;
    hg->q1 = q0;
}

float Goertzel_GetMagnitude(Goertzel_Handle* hg)
{
    /*
     * 处理完 N 个样本后, 从状态变量计算幅值:
     *   real   = Q1 - Q2 * cos(2*PI*k/N)
     *   imag   = Q2 * sin(2*PI*k/N)
     *   mag^2  = real^2 + imag^2
     *
     * 其中 cos(2*PI*k/N) = coeff / 2
     */
    float cos_coeff = hg->coeff * 0.5f;    /* cos(2*PI*k/N) */
    float sin_coeff = sinf(acosf(cos_coeff));  /* sin(2*PI*k/N) */

    float real = hg->q1 - hg->q2 * cos_coeff;
    float imag = hg->q2 * sin_coeff;

    /* 幅值 = sqrt(real^2 + imag^2) / N */
    float mag = sqrtf(real * real + imag * imag) / (float)hg->n;

    return mag;
}

float Goertzel_Process(float* samples, uint32_t n, float freq, float fs)
{
    Goertzel_Handle hg;
    Goertzel_Init(&hg, freq, fs, n);

    for (uint32_t i = 0; i < n; i++) {
        Goertzel_Update(&hg, samples[i]);
    }

    return Goertzel_GetMagnitude(&hg);
}

/* ==================== IIR 滤波器 ==================== */

void IIR_Init(IIR_Handle* hiir, float* b, float* a)
{
    hiir->b0 = b[0];
    hiir->b1 = b[1];
    hiir->b2 = b[2];
    hiir->a1 = a[0];
    hiir->a2 = a[1];

    /* 清零延迟线 */
    hiir->x1 = 0.0f;
    hiir->x2 = 0.0f;
    hiir->y1 = 0.0f;
    hiir->y2 = 0.0f;
}

float IIR_Process(IIR_Handle* hiir, float x)
{
    /*
     * 直接 I 型差分方程:
     *   y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2]
     *          - a1*y[n-1] - a2*y[n-2]
     */
    float y = hiir->b0 * x
            + hiir->b1 * hiir->x1
            + hiir->b2 * hiir->x2
            - hiir->a1 * hiir->y1
            - hiir->a2 * hiir->y2;

    /* 更新延迟线 */
    hiir->x2 = hiir->x1;
    hiir->x1 = x;
    hiir->y2 = hiir->y1;
    hiir->y1 = y;

    return y;
}

void IIR_Reset(IIR_Handle* hiir)
{
    hiir->x1 = 0.0f;
    hiir->x2 = 0.0f;
    hiir->y1 = 0.0f;
    hiir->y2 = 0.0f;
}

/* ==================== IIR 系数设计 ==================== */

void IIR_DesignBiquad(uint8_t type, float f0, float q, float fs,
                      float* b, float* a)
{
    /*
     * 模拟二阶节传递函数 H(s) → 双线性变换 → H(z)
     *
     * 双线性变换: s = (2/T) * (1 - z^-1) / (1 + z^-1)
     * 其中 T = 1/fs, 预畸变: omega_a = (2/T) * tan(omega_d * T / 2)
     *
     * 这里使用标准的 "RBJ Biquad" 系数计算公式:
     *   w0    = 2*PI*f0/fs
     *   alpha = sin(w0) / (2*Q)
     *   cos_w0 = cos(w0)
     *
     * 归一化分母 a0 = 1 + alpha
     */

    float w0 = 2.0f * 3.14159265f * f0 / fs;
    float alpha = sinf(w0) / (2.0f * q);

    float cos_w0 = cosf(w0);

    float b0, b1, b2;  /* 分子系数 (未归一化) */
    float a0 = 1.0f + alpha;          /* 分母归一化因子 */
    float a1 = -2.0f * cos_w0;        /* 分母  (未归一化) */
    float a2 = 1.0f - alpha;          /* 分母  (未归一化) */

    switch (type) {
    case 0: /* LPF — 低通滤波 */
        b0 = (1.0f - cos_w0) * 0.5f;
        b1 = 1.0f - cos_w0;
        b2 = (1.0f - cos_w0) * 0.5f;
        break;

    case 1: /* HPF — 高通滤波 */
        b0 = (1.0f + cos_w0) * 0.5f;
        b1 = -(1.0f + cos_w0);
        b2 = (1.0f + cos_w0) * 0.5f;
        break;

    case 2: /* BPF — 带通滤波 */
        b0 = alpha;
        b1 = 0.0f;
        b2 = -alpha;
        break;

    case 3: /* BSF — 带阻滤波 (陷波器) */
        b0 = 1.0f;
        b1 = -2.0f * cos_w0;
        b2 = 1.0f;
        break;

    default:
        /* 默认直通 */
        b0 = 1.0f;
        b1 = 0.0f;
        b2 = 0.0f;
        a1 = 0.0f;
        a2 = 0.0f;
        a0 = 1.0f;
        break;
    }

    /* 归一化: 除以 a0 */
    b[0] = b0 / a0;
    b[1] = b1 / a0;
    b[2] = b2 / a0;
    a[0] = a1 / a0;
    a[1] = a2 / a0;
}
