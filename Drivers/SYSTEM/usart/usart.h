/**
 ****************************************************************************************************					 
 * @file        usart.h
 * @version     V1.1
 * @brief       串口初始化函数，支持printf            
 ****************************************************************************************************
 *
 * V1.1
 * 修改SYS_SUPPORT_OS定义，添加头文件:"os.h"
 * 删除USART_UX_IRQHandler()函数中的定时器中断，修改HAL_UART_RxCpltCallback()
 *
 ****************************************************************************************************
 */

#ifndef __USART_H
#define __USART_H

#include "stdio.h"
#include "./SYSTEM/sys/sys.h"


/*******************************************************************************************************/
/* 串口 1 配置 */

#define USART_TX_GPIO_PORT              GPIOA
#define USART_TX_GPIO_PIN               GPIO_PIN_9
#define USART_TX_GPIO_AF                GPIO_AF7_USART1
#define USART_TX_GPIO_CLK_ENABLE()      do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)   /* PA时钟使能 */

#define USART_RX_GPIO_PORT              GPIOA
#define USART_RX_GPIO_PIN               GPIO_PIN_10
#define USART_RX_GPIO_AF                GPIO_AF7_USART1
#define USART_RX_GPIO_CLK_ENABLE()      do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)   /* PA时钟使能 */

#define USART_UX                        USART1
#define USART_UX_IRQn                   USART1_IRQn
#define USART_UX_IRQHandler             USART1_IRQHandler
#define USART_UX_CLK_ENABLE()           do{ __HAL_RCC_USART1_CLK_ENABLE(); }while(0)  /* USART1 时钟使能 */

#define USART_REC_LEN   200                     /* 接收缓冲区最大字节数 200 */
#define USART_EN_RX     1                       /* 使能:1/禁止:0接收 */
#define RXBUFFERSIZE    1                       /* HAL库缓冲区大小 */

extern UART_HandleTypeDef g_uart1_handle;       /* UART句柄 */
extern UART_HandleTypeDef g_uart4_handle;         /* UART4句柄 */

extern uint8_t  g_usart_rx_buf[USART_REC_LEN];  /* 接收缓冲,最大USART_REC_LEN个字节.末字节为换行符 */
extern uint16_t g_usart_rx_sta;                 /* 接收状态标记 */
extern uint8_t g_rx_buffer[RXBUFFERSIZE];       /* HAL库USART接收Buffer */

/* 串口4相关变量 */
#define UART4_RX_BUF_SIZE   256                 /* 串口4接收缓冲区大小 */

typedef struct {
    char data[UART4_RX_BUF_SIZE];
    uint16_t length;
} Uart4Data_t;

extern uint8_t g_uart4_rx_buf[UART4_RX_BUF_SIZE];  /* 串口4接收缓冲区 */
extern uint16_t g_uart4_rx_count;                  /* 串口4接收数据计数 */
extern volatile uint8_t g_uart4_data_ready;        /* 串口4数据就绪标志 */

/*******************************************************************************************************/

void usart_init(uint32_t baudrate);             /* 串口初始化函数 */
void usart4_init(uint32_t baudrate);            /* 串口4初始化函数 */
HAL_StatusTypeDef usart4_send_data(uint8_t *data, uint16_t len);  /* 串口4发送数据 */
HAL_StatusTypeDef usart4_send_string(const char *str);            /* 串口4发送字符串 */
int fputc_uart4(int ch, FILE *f);               /* printf重定向到串口4 */

#endif


