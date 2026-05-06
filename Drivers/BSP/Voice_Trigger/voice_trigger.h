/**
 ****************************************************************************************************
 * @file        voice_trigger.h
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

#ifndef __VOICE_TRIGGER_H
#define __VOICE_TRIGGER_H

#include "./SYSTEM/sys/sys.h"
#include "stm32h7xx_hal_gpio.h"
#include "stm32h7xx_hal_uart.h"

/* USART3 硬件定义 */
#define VOICE_USART                        USART3                          /* 语音触发使用的USART外设 */
#define VOICE_USART_CLK_ENABLE()          do{ __HAL_RCC_USART3_CLK_ENABLE(); }while(0)  /* 使能USART3时钟 */
#define VOICE_USART_IRQn                  USART3_IRQn                     /* USART3中断编号 */
#define VOICE_USART_IRQHandler            USART3_IRQHandler               /* USART3中断处理函数 */

/* USART3 引脚定义 */
#define VOICE_USART_TX_GPIO_PORT          GPIOB                           /* TX引脚端口 */
#define VOICE_USART_TX_GPIO_PIN           GPIO_PIN_10                     /* TX引脚：PC10 */
#define VOICE_USART_TX_GPIO_AF            GPIO_AF7_USART3                 /* TX引脚复用功能 */
#define VOICE_USART_TX_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOC_CLK_ENABLE(); }while(0)  /* 使能GPIOC时钟 */

#define VOICE_USART_RX_GPIO_PORT          GPIOB                           /* RX引脚端口 */
#define VOICE_USART_RX_GPIO_PIN           GPIO_PIN_11                     /* RX引脚：PC11 */
#define VOICE_USART_RX_GPIO_AF            GPIO_AF7_USART3                 /* RX引脚复用功能 */
#define VOICE_USART_RX_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOC_CLK_ENABLE(); }while(0)  /* 使能GPIOC时钟 */

/* 通信参数 */
#define VOICE_USART_BAUD_RATE             115200                          /* 波特率：115200 */

/* 帧协议定义 */
#define VOICE_TRIGGER_FRAME_HEAD1         0xAA                            /* 帧头1 */
#define VOICE_USART_FRAME_HEAD2           0x55                            /* 帧头2 */
#define VOICE_USART_FRAME_TAIL1           0x55                            /* 帧尾1 */
#define VOICE_TRIGGER_FRAME_TAIL2         0xAA                            /* 帧尾2 */

/* 状态机状态定义 */
#define VOICE_TRIGGER_IDLE                0                               /* 空闲状态 */
#define VOICE_TRIGGER_WAIT_HEAD1          1                               /* 等待帧头1 */
#define VOICE_TRIGGER_WAIT_HEAD2          2                               /* 等待帧头2 */
#define VOICE_TRIGGER_WAIT_DATA           3                               /* 等待数据字节 */
#define VOICE_TRIGGER_WAIT_TAIL1          4                               /* 等待帧尾1 */
#define VOICE_TRIGGER_WAIT_TAIL2          5                               /* 等待帧尾2 */

/* 有效性标志 */
#define VOICE_TRIGGER_INVALID             0                               /* 无效数据 */
#define VOICE_TRIGGER_VALID               1                               /* 有效数据 */

/* 语音触发结构体 */
typedef struct {
    uint8_t frame_state;    /* 帧解析状态机状态 */
    uint8_t data_byte;      /* 接收到的数据字节 */
    uint8_t valid_flag;     /* 数据有效性标志 */
    uint8_t trigger_id;     /* 触发ID */
    uint8_t rx_data;        /* 接收数据缓冲区 */
} VoiceTrigger_t;

/* 外部变量声明 */
extern UART_HandleTypeDef g_voice_uart_handle;    /* USART3句柄 */
extern VoiceTrigger_t g_voice_trigger;             /* 语音触发状态 */

/* 函数声明 */
void voice_trigger_init(void);                     /* 语音触发模块初始化 */
uint8_t voice_trigger_get_id(void);                /* 获取触发ID */
uint8_t voice_trigger_is_valid(void);              /* 检查数据是否有效 */
void voice_trigger_clear(void);                    /* 清除触发状态 */

#endif
