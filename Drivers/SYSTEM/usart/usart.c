/**
 ****************************************************************************************************					 
 * @file        usart.c
 * @version     V1.1
 * @brief       串口初始化代�?支持printf            
 ****************************************************************************************************
 *
 * V1.1
 * 修改SYS_SUPPORT_OS相关代码, 去掉头文件包�?"os.h"
 * 删除USART_UX_IRQHandler()函数中的超时判断并修改HAL_UART_RxCpltCallback()
 *
 ****************************************************************************************************
 */
 
#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./BSP/LED/led.h"  /* 包含LED头文件用于调试指�?*/
#include "./BSP/STEPMOTOR/stepmotor.h" /* 步进电机控制 */
#include "./BSP/JY61P/jy61p.h"
#include "./BSP/Voice_Trigger/voice_trigger.h"
#include "FreeRTOS.h"       /* FreeRTOS */
#include "queue.h"          /* FreeRTOS队列 */
#include <string.h>

/* 如果使用os,则需要包含相关头文件. */
#if SYS_SUPPORT_OS
//#include "os.h"   /* os 使用 */
#endif

/******************************************************************************************/
/* 以下代码, 支持printf函数, 需要选择use MicroLIB */

#if 1
#if (__ARMCC_VERSION >= 6010050)            /* 使用AC6编译器时 */
__asm(".global __use_no_semihosting\n\t");  /* 声明不使用半主机模式 */
__asm(".global __ARM_use_no_argv \n\t");    /* AC6需要声明main函数为无参数形式否则部分程序可能出现半主机模�?*/

#else
/* 使用AC5编译器时, 要在这里定义__FILE �?使用半主机模�?*/
#pragma import(__use_no_semihosting)

struct __FILE
{
    int handle;
    /* Whatever you require here. If the only file you are using is */
    /* standard output using printf() for debugging, no file handling */
    /* is required. */
};

#endif

/* 在不使用半主机模式的情况�?需要重定义_ttywrch\_sys_exit\_sys_command_string函数,同时兼容AC6和AC5模式 */
int _ttywrch(int ch)
{
    ch = ch;
    return ch;
}

/* 定义_sys_exit()以避免使用半主机模式 */
void _sys_exit(int x)
{
    x = x;
}

char *_sys_command_string(char *cmd, int len)
{
    return NULL;
}

/* FILE �?stdio.h中规�?*/
FILE __stdout;

/* 重定义fputc函数, printf函数最终会调用fputc函数发送字符到串口 */
int fputc(int ch, FILE *f)
{
    while ((USART_UX->ISR & 0X40) == 0);    /* 等待上一个字符发送完�?*/

    USART_UX->TDR = (uint8_t)ch;            /* 将要发送的字符 ch 写入到TDR寄存�?*/
    return ch;
}
#endif

/******************************************************************************************/

#if USART_EN_RX     /* 如果使能了接�?*/

/* 接收缓冲, 最大USART_REC_LEN个字�? */
uint8_t g_usart_rx_buf[USART_REC_LEN];

/*  接收状�? *  bit15�?     接收完成标志
 *  bit14�?     接收�?x0d
 *  bit13~0�?   接收到的有效字节数目
 */
uint16_t g_usart_rx_sta = 0;

#endif

uint8_t g_rx_buffer[RXBUFFERSIZE];          /* HAL库使用的串口接收缓冲 */

UART_HandleTypeDef g_uart1_handle;          /* UART句柄 */

/* 串口4相关变量 */
UART_HandleTypeDef g_uart4_handle;          /* UART4句柄 */
#define UART4_RX_BUF_SIZE   256             /* 串口4接收缓冲区大�?*/
uint8_t g_uart4_rx_buf[UART4_RX_BUF_SIZE];  /* 串口4接收缓冲�?*/
uint16_t g_uart4_rx_count = 0;              /* 串口4接收数据计数 */
uint8_t g_uart4_rx_temp;                    /* 串口4临时接收字节 */
volatile uint8_t g_uart4_data_ready = 0;    /* 串口4数据就绪标志 */

/* 电机控制命令处理函数 */
void process_motor_command(const char* command)
{
    extern QueueHandle_t g_stepmotor_queue;  /* 电机控制队列 */

    if (g_stepmotor_queue == NULL)
    {
        printf("ERROR: Motor queue not initialized\n");
        return; /* 队列未初始化，直接返�?*/
    }

    MotorCom_t cmd;
    memset(&cmd, 0, sizeof(cmd));

/* 解析命令并设置对应的电机速度和方�?*/
    if (strcmp(command, "forward") == 0)
    {
        cmd.command = 2;      /* 速度控制命令 */
        cmd.speed_l = 20;     /* 左电机前进速度 */
        cmd.speed_r = 20;     /* 右电机前进速度 */
        printf("Parsing command: forward -> L:%d, R:%d\n", cmd.speed_l, cmd.speed_r);
    }
    else if (strcmp(command, "back") == 0)
    {
        cmd.command = 2;      /* 速度控制命令 */
        cmd.speed_l = -20;    /* 左电机后退速度 */
        cmd.speed_r = -20;    /* 右电机后退速度 */
        printf("Parsing command: back -> L:%d, R:%d\n", cmd.speed_l, cmd.speed_r);
    }
    else if (strcmp(command, "left") == 0)
    {
        cmd.command = 2;      /* 速度控制命令 */
        cmd.speed_l = -15;    /* 左电机后退 */
        cmd.speed_r = 15;     /* 右电机前�?*/
        printf("Parsing command: left -> L:%d, R:%d\n", cmd.speed_l, cmd.speed_r);
    }
    else if (strcmp(command, "right") == 0)
    {
        cmd.command = 2;      /* 速度控制命令 */
        cmd.speed_l = 15;     /* 左电机前�?*/
        cmd.speed_r = -15;    /* 右电机后退 */
        printf("Parsing command: right -> L:%d, R:%d\n", cmd.speed_l, cmd.speed_r);
    }
    else if (strcmp(command, "stop") == 0)
    {
        cmd.command = 1;      /* 停止命令 */
        cmd.speed_l = 0;      /* 左电机停�?*/
        cmd.speed_r = 0;      /* 右电机停�?*/
        printf("Parsing command: stop\n");
    }
    else
    {
        /* 未知命令，不处理 */
        printf("Unknown command: %s\n", command);
        return;
    }

    /* 发送命令到电机队列 - 使用阻塞方式，确保命令一定被发�?*/
    /* 在任务上下文中调用，可以安全使用portMAX_DELAY */
    if (xQueueSend(g_stepmotor_queue, &cmd, 0) == pdTRUE)
    {
       
    }
    else
    {
        
    }
}

/**
 * @brief       串口X初始化函�? * @param       baudrate: 波特�? 根据自己需要设置不同的�? * @note        注意: 请确保时钟源正确, 否则串口波特率就会异�?
 *              USART时钟源默认选择为rcc_pclk1或rcc_pclk2.
 * @retval      �? */
void usart_init(uint32_t baudrate)
{
    g_uart1_handle.Instance = USART_UX;                    /* USARTX */
    g_uart1_handle.Init.BaudRate = baudrate;               /* 设置波特�?*/
    g_uart1_handle.Init.WordLength = UART_WORDLENGTH_8B;   /* 字长�?位数据格�?*/
    g_uart1_handle.Init.StopBits = UART_STOPBITS_1;        /* 一个停止位 */
    g_uart1_handle.Init.Parity = UART_PARITY_NONE;         /* 无奇偶校验位 */
    g_uart1_handle.Init.HwFlowCtl = UART_HWCONTROL_NONE;   /* 无硬件流�?*/
    g_uart1_handle.Init.Mode = UART_MODE_TX_RX;            /* 收发模式 */
    HAL_UART_Init(&g_uart1_handle);                        /* HAL_UART_Init()会使能USART */
    
    /* 该函数会开启接收中断：标志位UART_IT_RXNE，并且设置接收缓冲以及接收缓冲接收最大数据量 */
    HAL_UART_Receive_IT(&g_uart1_handle, (uint8_t *)g_rx_buffer, RXBUFFERSIZE);
}

/**
 * @brief       UART底层初始化函�? * @param       huart: UART句柄指针
 * @note        此函数会被HAL_UART_Init()调用
 *              使能时钟，引脚配置，中断配置
 * @retval      �? */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio_init_struct;
  
    if (huart->Instance == USART_UX)                                /* 如果是串口X则进行串口X MSP初始�?*/
    {
        USART_UX_CLK_ENABLE();                                      /* USARTX 时钟使能 */
        USART_TX_GPIO_CLK_ENABLE();                                 /* 发送TX引脚时钟使能 */
        USART_RX_GPIO_CLK_ENABLE();                                 /* 接收RX引脚时钟使能 */

        gpio_init_struct.Pin = USART_TX_GPIO_PIN;                   /* USARTX TX引脚 */
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;                    /* 复用推挽输出 */
        gpio_init_struct.Pull = GPIO_PULLUP;                        /* 上拉 */
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;              /* 高�?*/
        gpio_init_struct.Alternate = USART_TX_GPIO_AF;              /* 复用为USARTX */
        HAL_GPIO_Init(USART_TX_GPIO_PORT, &gpio_init_struct);       /* 初始化发送引�?*/

        gpio_init_struct.Pin = USART_RX_GPIO_PIN;                   /* USARTX RX引脚 */
        gpio_init_struct.Alternate = USART_RX_GPIO_AF;              /* 复用为USARTX */
        HAL_GPIO_Init(USART_RX_GPIO_PORT, &gpio_init_struct);       /* 初始化接收引�?*/

#if USART_EN_RX                                                     /* 如果使能了接�?*/
        HAL_NVIC_EnableIRQ(USART_UX_IRQn);                          /* 使能USARTX中断通道 */
        HAL_NVIC_SetPriority(USART_UX_IRQn, 3, 3);                  /* 抢占优先�?，子优先�? */
#endif
    }
    
    /* 串口4的MSP初始�?*/
    if (huart->Instance == UART4)
    {
        __HAL_RCC_UART4_CLK_ENABLE();                               /* UART4 时钟使能 */
        __HAL_RCC_GPIOC_CLK_ENABLE();                               /* GPIOC 时钟使能 */
        
        /* UART4 TX引脚: PC10 */
        gpio_init_struct.Pin = GPIO_PIN_10;                         /* PC10 */
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;                    /* 复用推挽输出 */
        gpio_init_struct.Pull = GPIO_PULLUP;                        /* 上拉 */
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;              /* 高�?*/
        gpio_init_struct.Alternate = GPIO_AF8_UART4;                /* 复用为UART4 */
        HAL_GPIO_Init(GPIOC, &gpio_init_struct);                    /* 初始化PC10 */
        
        /* UART4 RX引脚: PC11 */
        gpio_init_struct.Pin = GPIO_PIN_11;                         /* PC11 */
        gpio_init_struct.Alternate = GPIO_AF8_UART4;                /* 复用为UART4 */
        HAL_GPIO_Init(GPIOC, &gpio_init_struct);                    /* 初始化PC11 */
        
        /* 使能UART4中断 */
        HAL_NVIC_SetPriority(UART4_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(UART4_IRQn);
    }
}

#if USART_EN_RX     /* 如果使能了接�?*/

/**
 * @brief       UART接收完成回调函数（统一回调�? * @param       huart: UART句柄指针
 * @retval      �? * @note        当接收到数据时，会自动将数据存入缓冲区并打印
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == JY61P_UART)
    {
        jy61p_uart_rx_cplt_callback(huart);
        return;
    }

    if (huart->Instance == VOICE_USART)    /* 如果是USART1 (语音触发) */
    {
        uint8_t data = g_voice_trigger.rx_data;    /* 读取接收到的数据 */

        /* 状态机解析 */
        switch (g_voice_trigger.frame_state)
        {
            case VOICE_TRIGGER_WAIT_HEAD1:    /* 等待帧头1 */
                if (data == VOICE_TRIGGER_FRAME_HEAD1)
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD2;    /* 接收到帧头1，等待帧头2 */
                }
                break;

            case VOICE_TRIGGER_WAIT_HEAD2:    /* 等待帧头2 */
                if (data == VOICE_USART_FRAME_HEAD2)
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_DATA;    /* 接收到帧头2，等待数据 */
                }
                else if (data == VOICE_TRIGGER_FRAME_HEAD1)
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD2;    /* 重新接收到帧头1，继续等待帧头2 */
                }
                else
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD1;    /* 其他数据，重新等待帧头1 */
                }
                break;

            case VOICE_TRIGGER_WAIT_DATA:    /* 等待数据字节 */
                g_voice_trigger.data_byte = data;                            /* 保存数据字节 */
                g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_TAIL1;      /* 等待帧尾1 */
                break;

            case VOICE_TRIGGER_WAIT_TAIL1:    /* 等待帧尾1 */
                if (data == VOICE_USART_FRAME_TAIL1)
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_TAIL2;    /* 接收到帧尾1，等待帧尾2 */
                }
                else if (data == VOICE_TRIGGER_FRAME_HEAD1)
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD2;    /* 重新接收到帧头1，继续等待帧头2 */
                }
                else
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD1;    /* 其他数据，重新等待帧头1 */
                }
                break;

            case VOICE_TRIGGER_WAIT_TAIL2:    /* 等待帧尾2 */
                if (data == VOICE_TRIGGER_FRAME_TAIL2)
                {
                    g_voice_trigger.trigger_id = g_voice_trigger.data_byte;    /* 接收到完整帧，保存触发ID */
                    g_voice_trigger.valid_flag = VOICE_TRIGGER_VALID;          /* 标记为有效 */
                    
                }
                else if (data == VOICE_TRIGGER_FRAME_HEAD1)
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD2;    /* 重新接收到帧头1，继续等待帧头2 */
                }
                else
                {
                    g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD1;    /* 其他数据，重新等待帧头1 */
                }
                break;

            default:
                g_voice_trigger.frame_state = VOICE_TRIGGER_WAIT_HEAD1;    /* 未知状态，重置 */
                break;
        }
        HAL_UART_Receive_IT(&g_voice_uart_handle, &g_voice_trigger.rx_data, 1);
    }
    
    /* 处理串口4的接�?*/
    if (huart->Instance == UART4)
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;

        /* LED1闪烁指示接收到数�?- 只在接收到换行符时闪烁，表示一条完整命�?*/
        /* 将接收到的数据存入缓冲区 */
        if (g_uart4_rx_count < UART4_RX_BUF_SIZE - 1)  /* 预留一个字节给'\0' */
        {
            /* 如果接收到\r,暂时不存�?等待下一个字�?*/
            if (g_uart4_rx_temp == '\r')
            {
                /* 不做任何操作,等待下一个字�?*/
            }
            /* 如果接收到\n,且前一个字符是\r,则将\r\n视为一个换行符 */
            else if (g_uart4_rx_temp == '\n')
            {
                /* 检查队列是否为�?如果不为空且最后一个是有效数据,则发�?*/
                if (g_uart4_rx_count > 0)
                {
                    extern QueueHandle_t g_uart4_queue;  /* 声明外部队列 */
                    extern QueueHandle_t g_uart4_display_queue;  /* 声明外部显示队列 */
                    Uart4Data_t uart_data;

                    /* 复制数据到结构体 */
                    strncpy(uart_data.data, (char *)g_uart4_rx_buf, sizeof(uart_data.data) - 1);
                    uart_data.data[sizeof(uart_data.data) - 1] = '\0';
                    uart_data.length = g_uart4_rx_count;

                    /* 发送数据到电机控制队列 - 非阻塞方�?*/
                    if ((g_uart4_queue != NULL) &&
                        (xQueueSendFromISR(g_uart4_queue, &uart_data, &xHigherPriorityTaskWoken) != pdTRUE))
                    {
                        /* 队列�?不闪烁LED,避免干扰 */
                    }

                    /* 发送数据到显示队列 - 非阻塞方�?*/
                    if ((g_uart4_display_queue == NULL) ||
                        (xQueueSendFromISR(g_uart4_display_queue, &uart_data, &xHigherPriorityTaskWoken) != pdTRUE))
                    {
                        /* 队列�?不闪烁LED,避免干扰 */
                    }
                    else
                    {
                        /* 成功发送到队列，闪烁LED指示 */
                        LED1_TOGGLE();
                    }

                    /* 注意：不再在中断中处理电机命令，改为在usart4_task中处�?*/
                    /* 这里不再直接调用process_motor_command，数据已发送到队列 */

                    /* 重置接收计数�?*/
                    g_uart4_rx_count = 0;
                }
            }
            /* 普通字�?直接存储 */
            else
            {
                g_uart4_rx_buf[g_uart4_rx_count] = g_uart4_rx_temp;
                g_uart4_rx_count++;
                
                /* 添加字符串结束符 */
                g_uart4_rx_buf[g_uart4_rx_count] = '\0';
                
                /* 如果缓冲区快�?强制发�?*/
                if (g_uart4_rx_count >= UART4_RX_BUF_SIZE - 2)
                {
                    extern QueueHandle_t g_uart4_queue;  /* 声明外部队列 */
                    extern QueueHandle_t g_uart4_display_queue;  /* 声明外部显示队列 */
                    Uart4Data_t uart_data;

                    /* 复制数据到结构体 */
                    strncpy(uart_data.data, (char *)g_uart4_rx_buf, sizeof(uart_data.data) - 1);
                    uart_data.data[sizeof(uart_data.data) - 1] = '\0';
                    uart_data.length = g_uart4_rx_count;

                    /* 发送数据到电机控制队列 - 非阻塞方�?*/
                    if ((g_uart4_queue != NULL) &&
                        (xQueueSendFromISR(g_uart4_queue, &uart_data, &xHigherPriorityTaskWoken) != pdTRUE))
                    {
                        /* 队列�?不闪烁LED,避免干扰 */
                    }

                    /* 发送数据到显示队列 - 非阻塞方�?*/
                    if ((g_uart4_display_queue == NULL) ||
                        (xQueueSendFromISR(g_uart4_display_queue, &uart_data, &xHigherPriorityTaskWoken) != pdTRUE))
                    {
                        /* 队列�?不闪烁LED,避免干扰 */
                    }
                    else
                    {
                        /* 成功发送到队列，闪烁LED指示 */
                        LED1_TOGGLE();
                    }

                    /* 注意：不再在中断中处理电机命令，改为在usart4_task中处�?*/
                    /* 这里不再直接调用process_motor_command，数据已发送到队列 */

                    /* 重置接收计数�?*/
                    g_uart4_rx_count = 0;
                }
            }
        }
        else
        {
            /* 缓冲区已满，重置 */
            g_uart4_rx_count = 0;
            g_uart4_rx_buf[0] = '\0';
        }

        HAL_UART_Receive_IT(&g_uart4_handle, &g_uart4_rx_temp, 1);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}



#endif

/******************************************************************************************/
/* 串口4相关配置 */

/**
 * @brief       串口4初始化函�? * @param       baudrate: 波特�? 根据自己需要设置不同的�? * @note        串口4使用PC10(TX)和PC11(RX)引脚
 * @retval      �? */
void usart4_init(uint32_t baudrate)
{
    g_uart4_handle.Instance = UART4;                       /* UART4 */
    g_uart4_handle.Init.BaudRate = baudrate;               /* 设置波特�?*/
    g_uart4_handle.Init.WordLength = UART_WORDLENGTH_8B;   /* 字长�?位数据格�?*/
    g_uart4_handle.Init.StopBits = UART_STOPBITS_1;        /* 一个停止位 */
    g_uart4_handle.Init.Parity = UART_PARITY_NONE;         /* 无奇偶校验位 */
    g_uart4_handle.Init.HwFlowCtl = UART_HWCONTROL_NONE;   /* 无硬件流�?*/
    g_uart4_handle.Init.Mode = UART_MODE_TX_RX;            /* 收发模式 */
    HAL_UART_Init(&g_uart4_handle);                        /* HAL_UART_Init()会使能UART4 */
    
    /* 开启串�?接收中断 */
    HAL_UART_Receive_IT(&g_uart4_handle, &g_uart4_rx_temp, 1);
}

/**
 * @brief       串口4发送数据函�? * @param       data: 要发送的数据指针
 * @param       len: 要发送的数据长度
 * @retval      HAL状�? */
HAL_StatusTypeDef usart4_send_data(uint8_t *data, uint16_t len)
{
    return HAL_UART_Transmit(&g_uart4_handle, data, len, 1000);
}

/**
 * @brief       串口4发送字符串函数
 * @param       str: 要发送的字符�? * @retval      HAL状�? */
HAL_StatusTypeDef usart4_send_string(const char *str)
{
    uint16_t len = strlen(str);
    return HAL_UART_Transmit(&g_uart4_handle, (uint8_t *)str, len, 1000);
}

/**
 * @brief       重定义fputc函数到串�?, 实现printf重定向到串口4
 * @param       ch: 要发送的字符
 * @param       f: 文件指针
 * @retval      发送的字符
 * @note        如果需要将printf输出到串�?, 可以调用此函�? */
int fputc_uart4(int ch, FILE *f)
{
    while ((UART4->ISR & 0X40) == 0);    /* 等待上一个字符发送完�?*/
    UART4->TDR = (uint8_t)ch;            /* 将要发送的字符 ch 写入到TDR寄存�?*/
    return ch;
}
