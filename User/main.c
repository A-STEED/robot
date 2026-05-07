/**
 ****************************************************************************************************
 * @file        main.c
 * @version     V1.0
 * @brief       LVGL lv_list(列表) 实现
 ****************************************************************************************************
 * @attention   Waiken-Smart 版权所�?
 *
 * 实现平台:    STM32H723ZGT6系统
 *
 ****************************************************************************************************
 */
 
#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LED/led.h"
#include "./BSP/MPU/mpu.h"
#include "./BSP/SDRAM/sdram.h"
#include "./USMART/usmart.h"
#include "./BSP/KEY/key.h"
#include "./MALLOC/malloc.h"
#include "./BSP/STEPMOTOR/stepmotor.h"  /* 包含步进电机驱动 */
#include "./BSP/JY61P/jy61p.h"          /* JY61P IMU */

#include "./BSP/Voice_Module/voice_module.h"
//#include "./BSP/Voice_Trigger/voice_trigger.h"
#include "./BSP/NRF24L01/NRF24L01.h"
#include "./BSP/HCSR04/HCSR04.h"

#include "lvgl_demo.h"

/**
 * @brief  错误处理函数
 * @param  �?
 * @return �?
 */
void Error_Handler(void)
{
    /* 用户可以在这里添加错误处理代�?*/
    /* 例如:点亮LED指示错误,打印错误信息�?*/
    while (1)
    {
        /* 进入死循�?指示发生错误 */
        LED1_TOGGLE();  /* 闪烁LED指示错误 */
        delay_ms(200);
    }
}
int main(void)
{
    sys_cache_enable();                     /* 用L1-Cache */
    HAL_Init();                             /* 初始化HAL */
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4); /* FreeRTOS 要求中断优先级全部用于抢占优先级，不能再分子优先�?*/
    sys_stm32_clock_init(104, 5, 1, 2);     /* 时钟, 520Mhz */
    delay_init(520);                        /* 延时初始�?*/
    usart_init(115200);                     /* 初始化USART */
    usart4_init(115200);                    /* 初始化UART4 (PC10=TX, PC11=RX) */
    usmart_init(260);	                      /* 初始化USMART */
    led_init();                             /* 初始化LED */
    mpu_memory_protection();                /* 内存 */
    sdram_init();                           /* 初始化SDRAM */
    key_init();                             /* 初始�?*/

    voice_init();                          // 医嘱语音模块驱动  
    //voice_trigger_init();                // 语音触发器
    NRF24L01_Init();
    HCSR04_Init();  // 超声波

    

    my_mem_init(SRAMIN);                    /* 初始化内部内�?AXI) */
    my_mem_init(SRAMEX);                    /* 初始化外部内�?SDRAM) */
    my_mem_init(SRAMDTCM);                  /* 初始化DTCM内存(DTCM) */
    my_mem_init(SRAMITCM);                  /* 初始化ITCM内存(ITCM) */
    lvgl_demo();                            /* LVGL */
    //   while (1)
    // { 
    //     LED0(0);
        

        
    // }
}

