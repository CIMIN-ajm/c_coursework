/**
 * @file    main.h
 * @brief   简易频率计 —— 主头文件：引入 STM32 HAL 接口并声明错误处理函数
 */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include "freq_core.h"

/** 错误处理（时钟/外设初始化失败时进入死循环） */
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */