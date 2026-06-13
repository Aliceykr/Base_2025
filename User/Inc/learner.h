/**
  ******************************************************************************
  * @file    learner.h
  * @brief   学习算法头文件
  *          自适应扫频 + Goertzel 幅值测量 + 滤波类型识别
  ******************************************************************************
  */
#ifndef __LEARNER_H__
#define __LEARNER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "ad9833.h"
#include "adc_sampler.h"
#include "dsp.h"

/* 滤波类型枚举 */
typedef enum {
    FILTER_UNKNOWN  = 0,  /* 无法识别 */
    FILTER_LOWPASS  = 1,  /* 低通滤波 */
    FILTER_HIGHPASS = 2,  /* 高通滤波 */
    FILTER_BANDPASS = 3,  /* 带通滤波 */
    FILTER_BANDSTOP = 4   /* 带阻滤波 */
} FilterType;

/**
  * @brief 学习结果结构体
  */
typedef struct {
    FilterType type;        /* 滤波类型 */
    float f0;               /* 截止频率或中心频率 (Hz) */
    float q;                /* 品质因数 */
    float gain_dc;          /* DC 增益 (最低频增益) */
    float gain_peak;        /* 峰值增益 */
} LearnerResult;

/**
  * @brief 学习器句柄
  *        管理 "扫频 → 分析 → 识别" 全流程
  *        所有缓冲由调用者提供, 无全局变量
  */
typedef struct {
    AD9833_HandleTypeDef*   dds;        /* AD9833 DDS 句柄 */
    ADC_DriverHandle*       adc;        /* ADC 驱动句柄 */

    const float* freq_table;            /* 扫频频点表指针 (Hz) */
    uint32_t     freq_count;            /* 频点数 */
    float*       gain_table;            /* 增益结果表 (调用者提供) */

    uint16_t*    buf_vin;               /* Vin 采样缓冲 */
    uint16_t*    buf_vout;              /* Vout 采样缓冲 */
    uint32_t     buf_size;              /* 单个缓冲长度 */

    LearnerResult result;               /* 最终识别结果 */
} Learner_Handle;

/**
  * @brief  初始化学习器
  * @param  hl       : 学习器句柄
  * @param  dds      : 已初始化的 AD9833 句柄
  * @param  adc      : 已初始化的 ADC 驱动句柄
  * @param  freq_tab : 扫频频点表 (以 0.0f 标记结束)
  * @param  gain_tab : 增益表 (长度 >= freq_count)
  * @param  buf_vin  : Vin 采样缓冲
  * @param  buf_vout : Vout 采样缓冲
  * @param  buf_size : 缓冲长度
  */
void Learner_Init(Learner_Handle* hl,
                  AD9833_HandleTypeDef* dds,
                  ADC_DriverHandle* adc,
                  const float* freq_tab,
                  float* gain_tab,
                  uint16_t* buf_vin,
                  uint16_t* buf_vout,
                  uint32_t buf_size);

/**
  * @brief  执行扫频学习 (阻塞, 包含粗扫 + 加密扫)
  * @param  hl : 学习器句柄
  */
void Learner_Start(Learner_Handle* hl);

/**
  * @brief  获取学习结果
  * @param  hl     : 学习器句柄
  * @param  result : 输出结果
  */
void Learner_GetResult(Learner_Handle* hl, LearnerResult* result);

/**
  * @brief  将滤波类型转为中文显示字符串
  * @param  type : 滤波类型
  * @return 中文字符串 (如 "低通滤波")
  */
const char* Learner_TypeStr(FilterType type);

#ifdef __cplusplus
}
#endif

#endif /* __LEARNER_H__ */
