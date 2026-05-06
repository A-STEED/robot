/**
  ****************************************************************************************************
  * @file        HCSR04.h
  * @version     V1.0
  * @brief       HCSR04超声波测距模块驱动头文件（简化版，不使用信号量）
  * @author      Waiken-Smart
  * @date        2026-05-02
  * @attention   基于外部中断+定时器实现精确测距
  *              引脚配置：Trig->PC8, Echo->PC13
  ****************************************************************************************************
  */

#ifndef __HCSR04_H
#define __HCSR04_H

#include "stm32h7xx_hal.h"

/* ==================== 引脚配置 ==================== */
#define Trig_Port          GPIOC           /* Trig引脚端口 */
#define Trig_Pin           GPIO_PIN_8      /* Trig引脚号：PC8 */

#define Echo_Port          GPIOC           /* Echo引脚端口 */
#define Echo_Pin           GPIO_PIN_13     /* Echo引脚号：PC13 */

/* ==================== TIM1定时器配置 ==================== */
#define HCSR04_TIM                  TIM1                    /* HCSR04专用定时器 */
#define HCSR04_TIM_IRQn             TIM1_UP_IRQn            /* TIM1更新中断号 */
#define HCSR04_TIM_CLK_ENABLE()     __HAL_RCC_TIM1_CLK_ENABLE()  /* TIM1时钟使能 */

/* ==================== EXTI外部中断配置 ==================== */
#define HCSR04_ECHO_EXTI_IRQn       EXTI15_10_IRQn          /* Echo引脚外部中断号（PC13->EXTI13） */

/* ==================== 测量状态枚举 ==================== */
typedef enum {
    HCSR04_STATE_IDLE = 0,           /* 空闲状态 */
    HCSR04_STATE_WAITING_ECHO,       /* 等待Echo上升沿 */
    HCSR04_STATE_MEASURING,          /* 正在测量（Echo高电平期间） */
    HCSR04_STATE_COMPLETE            /* 测量完成 */
} HCSR04_StateTypeDef;

/* ==================== 全局变量声明 ==================== */
extern TIM_HandleTypeDef g_hcsr04_tim_handle;    /* HCSR04专用定时器句柄 */
extern uint32_t g_hcsr04_time;                   /* 计时变量（单位：100us） */
extern uint16_t g_hcsr04_distance;               /* 测量距离（单位：cm） */
extern HCSR04_StateTypeDef g_hcsr04_state;       /* 当前测量状态 */

/* ==================== 函数声明 ==================== */
void HCSR04_Init(void);                          /* HCSR04模块初始化 */
uint16_t HCSR04_GetValue(void);                  /* 获取测量距离 */
void HCSR04_TIM_IRQCallback(void);               /* TIM1中断处理回调 */
void HCSR04_EXTI_IRQHandler(void);               /* EXTI中断处理函数 */

#endif