/**
  ******************************************************************************
  * @file    explore.h
  * @brief   电路探究模块
  *          阶段 1: 自主学习 + 建模 (扫频 → 识别 → IIR 公式)
  *          阶段 2: 实时模拟 (信号输入 → IIR 滤波 → DAC 输出)
  ******************************************************************************
  */
#ifndef __EXPLORE_H__
#define __EXPLORE_H__

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  初始化探究模块 (DWT、外设句柄等)
  */
void Explore_Init(void);

/**
  * @brief  运行探究状态机 (按键检测 + 阶段调度)
  *         在主循环中每轮调用一次
  */
void Explore_Run(void);

#ifdef __cplusplus
}
#endif

#endif /* __EXPLORE_H__ */
