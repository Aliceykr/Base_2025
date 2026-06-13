/**
  ******************************************************************************
  * @file    main.c
  * @brief   主入口 — 板级初始化后进入 explore 模块
  ******************************************************************************
  */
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

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
