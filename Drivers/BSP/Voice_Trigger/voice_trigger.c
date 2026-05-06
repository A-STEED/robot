/**
 ****************************************************************************************************
 * @file        voice_trigger.c
 * @version     V1.0
 * @brief       语音触发模块 - USART3通信协议解析
 ****************************************************************************************************
 * @attention   Waiken-Smart 慧勤智远
 *
 * 实验平台:    STM32H723ZGT6小系统板
 * 通信接口:    USART3 (PC10=TX, PC11=RX)
 * 通信参数:    波特率115200, 8数据位, 1停止位, 无校验位
 * 通信协议:    帧头AA 55, 数据字节, 帧尾55 AA
 *              例如: AA 55 01 55 AA 表示触发ID=1
 *
 ****************************************************************************************************
 */

#include "./BSP/Voice_Trigger/voice_trigger.h"
#include "stdio.h"

/* 全局变量定义 */
UART_HandleTypeDef g_voice_uart_handle;    /* USART3句柄 */
VoiceTrigger_t g_voice_trigger;             /* 语音触发状态 */

/**
 * @brief       语音触发模块GPIO初始化
 * @详细        配置USART3的TX和RX引脚
 * @param       无
 * @retval      无
 */
static void voice_trigger_gpio_init(void)
{
    GPIO_InitTypeDef gpio_init_struct = {0};

    /* 使能GPIO时钟 */
    VOICE_USART_TX_GPIO_CLK_ENABLE();
    VOICE_USART_RX_GPIO_CLK_ENABLE();

    /* 配置GPIO参数 */
    gpio_init_struct.Mode = GPIO_MODE_AF_PP;         /* 复用推挽输出 */
    gpio_init_struct.Pull = GPIO_PULLUP;             /* 上拉 */
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;   /* 高速 */
    gpio_init_struct.Alternate = VOICE_USART_TX_GPIO_AF;  /* 复用功能 */

    /* 配置TX引脚 */
    gpio_init_struct.Pin = VOICE_USART_TX_GPIO_PIN;
    HAL_GPIO_Init(VOICE_USART_TX_GPIO_PORT, &gpio_init_struct);

    /* 配置RX引脚 */
    gpio_init_struct.Alternate = VOICE_USART_RX_GPIO_AF;
    gpio_init_struct.Pin = VOICE_USART_RX_GPIO_PIN;
    HAL_GPIO_Init(VOICE_USART_RX_GPIO_PORT, &gpio_init_struct);
}

/**
 * @brief       语音触发模块USART初始化
 * @详细        配置USART3的通信参数
 * @param       无
 * @retval      无
 */
static void voice_trigger_uart_init(void)
{
    /* 使能USART3时钟 */
    VOICE_USART_CLK_ENABLE();

    /* 配置USART参数 */
    g_voice_uart_handle.Instance = VOICE_USART;
    g_voice_uart_handle.Init.BaudRate = VOICE_USART_BAUD_RATE;        /* 波特率 */
    g_voice_uart_handle.Init.WordLength = UART_WORDLENGTH_8B;          /* 8位数据 */
    g_voice_uart_handle.Init.StopBits = UART_STOPBITS_1;               /* 1位停止位 */
    g_voice_uart_handle.Init.Parity = UART_PARITY_NONE;                /* 无校验 */
    g_voice_uart_handle.Init.HwFlowCtl = UART_HWCONTROL_NONE;          /* 无硬件流控 */
    g_voice_uart_handle.Init.Mode = UART_MODE_TX_RX;                   /* 收发模式 */

    /* 初始化USART */
    HAL_UART_Init(&g_voice_uart_handle);
}

/**
 * @brief       语音触发模块初始化
 * @详细        初始化GPIO、USART和状态机
 * @param       无
 * @retval      无
 */
void voice_trigger_init(void)
{
    /* 初始化状态机 */
    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD1;    /* 初始状态：等待帧头1 */
    g_voice_trigger.data_byte = 0;                              /* 数据字节清零 */
    g_voice_trigger.valid_flag = VOICE_TRIGGER_INVALID;         /* 初始无效 */
    g_voice_trigger.trigger_id = 0;                             /* 触发ID清零 */
    g_voice_trigger.rx_data = 0;                                /* 接收缓冲区清零 */

    /* 初始化硬件 */
    voice_trigger_gpio_init();    /* GPIO初始化 */
    voice_trigger_uart_init();    /* USART初始化 */

    /* 配置中断 */
    HAL_NVIC_EnableIRQ(VOICE_USART_IRQn);                          /* 使能USART3中断 */
    HAL_NVIC_SetPriority(VOICE_USART_IRQn, 3, 3);                  /* 中断优先级 */

    /* 启动接收中断 */
    HAL_UART_Receive_IT(&g_voice_uart_handle, &g_voice_trigger.rx_data, 1);

}

/**
 * @brief       获取触发ID
 * @详细        返回当前的触发ID
 * @param       无
 * @retval      触发ID
 */
uint8_t voice_trigger_get_id(void)
{
    return g_voice_trigger.trigger_id;
}

/**
 * @brief       检查数据是否有效
 * @详细        检查是否接收到有效的触发数据
 * @param       无
 * @retval      1-有效，0-无效
 */
uint8_t voice_trigger_is_valid(void)
{
    return g_voice_trigger.valid_flag;
}

/**
 * @brief       清除触发状态
 * @详细        清除有效性标志和触发ID
 * @param       无
 * @retval      无
 */
void voice_trigger_clear(void)
{
    g_voice_trigger.valid_flag = VOICE_TRIGGER_INVALID;    /* 标记为无效 */
    g_voice_trigger.trigger_id = 0;                        /* 触发ID清零 */
}

/**
 * @brief       USART3中断处理函数
 * @详细        调用HAL库的中断处理函数
 * @param       无
 * @retval      无
 */
void VOICE_USART_IRQHandler(void)
{
    HAL_UART_IRQHandler(&g_voice_uart_handle);    /* 调用HAL中断处理 */
}
