/**
  ****************************************************************************************************
  * @file        HCSR04.c
  * @version     V1.0
  * @brief       HCSR04超声波测距模块驱动（简化版，不使用信号量）
  * @author      Waiken-Smart
  * @date        2026-05-02
  * @attention   基于外部中断+定时器实现精确测距
  *              引脚配置：Trig->PC8, Echo->PC13
  ****************************************************************************************************
  */

#include "./SYSTEM/sys/sys.h"
#include "HCSR04.h"
#include "./SYSTEM/delay/delay.h"

/* 全局变量定义 */
TIM_HandleTypeDef g_hcsr04_tim_handle;       /* HCSR04专用定时器句柄（TIM1） */
uint32_t g_hcsr04_time = 0;                   /* 计时变量（单位：100us） */
uint16_t g_hcsr04_distance = 0;               /* 测量距离（单位：cm） */
HCSR04_StateTypeDef g_hcsr04_state = HCSR04_STATE_IDLE;  /* 当前测量状态 */

/* 函数声明 */
static void HCSR04_TIM_Init(void);            /* TIM1定时器初始化（100us中断） */
static void HCSR04_EXTI_Init(void);           /* EXTI外部中断初始化（Echo引脚） */
void HCSR04_TIM_IRQCallback(void);            /* TIM1中断处理回调 */
void HCSR04_EXTI_IRQHandler(void);            /* EXTI中断处理函数 */

/**
  * @brief       HCSR04模块初始化
  * @param       无
  * @retval      无
  */
void HCSR04_Init(void)
{
    /* 使能GPIOC时钟（Trig和Echo都在GPIOC端口） */
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* ==================== 初始化 Trig 引脚：推挽输出 ==================== */
    GPIO_InitStruct.Pin = Trig_Pin;           /* 引脚号：PC8 */
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;    /* 推挽输出模式 */
    GPIO_InitStruct.Pull = GPIO_NOPULL;            /* 无上下拉 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;  /* 高速 */
    HAL_GPIO_Init(Trig_Port, &GPIO_InitStruct);

    /* ==================== 初始化 Echo 引脚：外部中断模式 ==================== */
    GPIO_InitStruct.Pin = Echo_Pin;           /* 引脚号：PC13 */
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;  /* 上升沿+下降沿触发 */
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;     /* 下拉输入 */
    HAL_GPIO_Init(Echo_Port, &GPIO_InitStruct);

    /* 初始化完成后，拉低Trig引脚 */
    HAL_GPIO_WritePin(Trig_Port, Trig_Pin, GPIO_PIN_RESET);

    /* 初始化TIM1定时器和EXTI外部中断 */
    HCSR04_TIM_Init();
    HCSR04_EXTI_Init();
}

/**
  * @brief       TIM1定时器初始化（100us中断一次）
  * @note        系统时钟为260MHz，分频后定时器时钟为1MHz，周期100us
  * @param       无
  * @retval      无
  */
static void HCSR04_TIM_Init(void)
{
    /* 使能TIM1时钟 */
    HCSR04_TIM_CLK_ENABLE();

    /* 配置定时器参数 */
    g_hcsr04_tim_handle.Instance = HCSR04_TIM;
    g_hcsr04_tim_handle.Init.Prescaler = 259;        /* 预分频系数：259+1=260 */
    g_hcsr04_tim_handle.Init.CounterMode = TIM_COUNTERMODE_UP;  /* 向上计数 */
    g_hcsr04_tim_handle.Init.Period = 99;            /* 自动重装载值：99+1=100 */
    g_hcsr04_tim_handle.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    g_hcsr04_tim_handle.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&g_hcsr04_tim_handle);

    /* 配置TIM1中断优先级 */
    HAL_NVIC_SetPriority(HCSR04_TIM_IRQn, 5, 1);     /* 抢占优先级5，子优先级1（低于EXTI） */
    HAL_NVIC_EnableIRQ(HCSR04_TIM_IRQn);             /* 使能TIM1中断 */
}

/**
  * @brief       EXTI外部中断初始化（Echo引脚PC13）
  * @note        PC13对应EXTI13，属于EXTI15_10中断通道
  * @param       无
  * @retval      无
  */
static void HCSR04_EXTI_Init(void)
{
    /* 配置EXTI15_10中断优先级 */
    HAL_NVIC_SetPriority(HCSR04_ECHO_EXTI_IRQn, 5, 0);  /* 抢占优先级5，子优先级0（高于TIM1） */
    HAL_NVIC_EnableIRQ(HCSR04_ECHO_EXTI_IRQn);          /* 使能EXTI中断 */
}

/**
  * @brief       获取测量距离（优化版，添加超时保护）
  * @note        发送触发脉冲后，等待测量完成或超时
  * @param       无
  * @retval      测量距离（单位：cm），测量失败返回0
  */
uint16_t HCSR04_GetValue(void)
{
    /* 重置状态和计时 */
    g_hcsr04_state = HCSR04_STATE_WAITING_ECHO;
    g_hcsr04_time = 0;
    g_hcsr04_distance = 0;

    /* ==================== 发送触发脉冲 ==================== */
    HAL_GPIO_WritePin(Trig_Port, Trig_Pin, GPIO_PIN_SET);  /* Trig置高 */
    delay_us(10);                                           /* 持续10us */
    HAL_GPIO_WritePin(Trig_Port, Trig_Pin, GPIO_PIN_RESET); /* Trig置低 */

    /* 等待测量完成或超时（最大测量距离约400cm，对应时间约23.5ms） */
    /* 添加安全余量，超时时间设为30ms */
    uint32_t timeout = 30000;  /* 30ms超时（单位：1us） */
    while (g_hcsr04_state != HCSR04_STATE_COMPLETE && timeout--)
    {
        delay_us(1);
    }

    /* 停止定时器 */
    HAL_TIM_Base_Stop_IT(&g_hcsr04_tim_handle);

    /* 检查测量是否成功 */
    if (g_hcsr04_state != HCSR04_STATE_COMPLETE || g_hcsr04_time == 0)
    {
        g_hcsr04_distance = 0;  /* 测量失败返回0 */
    }
    /* 距离上限检查（HCSR04最大测量距离约400cm） */
    else if (g_hcsr04_distance > 400)
    {
        g_hcsr04_distance = 0;
    }

    /* 返回测量结果 */
    return g_hcsr04_distance;
}

/**
  * @brief       TIM1中断处理回调函数
  * @note        由 TIM1_UP_IRQHandler 调用
  * @param       无
  * @retval      无
  */
void HCSR04_TIM_IRQCallback(void)
{
    HAL_TIM_IRQHandler(&g_hcsr04_tim_handle);
}

/**
  * @brief       EXTI15_10中断处理函数（Echo引脚中断）
  * @note        处理Echo引脚的上升沿和下降沿
  *              上升沿：启动定时器开始计时
  *              下降沿：停止定时器，计算距离
  * @param       无
  * @retval      无
  */
void HCSR04_EXTI_IRQHandler(void)
{
    /* 判断Echo引脚电平状态 */
    if (HAL_GPIO_ReadPin(Echo_Port, Echo_Pin) == GPIO_PIN_SET)
    {
        /* ===== 上升沿处理 ===== */
        if (g_hcsr04_state == HCSR04_STATE_WAITING_ECHO)
        {
            g_hcsr04_time = 0;                             /* 清零计时 */
            g_hcsr04_state = HCSR04_STATE_MEASURING;       /* 进入测量状态 */
            HAL_TIM_Base_Start_IT(&g_hcsr04_tim_handle);   /* 启动定时器 */
        }
    }
    else
    {
        /* ===== 下降沿处理 ===== */
        if (g_hcsr04_state == HCSR04_STATE_MEASURING)
        {
            HAL_TIM_Base_Stop_IT(&g_hcsr04_tim_handle);    /* 停止定时器 */
            /* 计算距离：距离(cm) = (时间(s) × 声速(cm/s)) / 2 */
            /* g_hcsr04_time单位为100us，即0.0001s */
            /* 使用整数运算避免浮点数精度问题：距离 = time × 1.7 = (time × 17) / 10 */
            g_hcsr04_distance = (g_hcsr04_time * 17) / 10;
            g_hcsr04_state = HCSR04_STATE_COMPLETE;        /* 测量完成 */
        }
    }
}