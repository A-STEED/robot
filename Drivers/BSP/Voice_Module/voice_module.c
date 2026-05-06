/**
 ****************************************************************************************************
 * @file        voice_module.c
 * @version     V1.0
 * @brief       语音驱动
 ****************************************************************************************************
 * @attention   Waiken-Smart 慧勤智远
 *
 * 实验平台:    STM32H723ZGT6小系统板
 * 语音模块配置:  低电平触发，连接到PD2
 *
 ****************************************************************************************************
 */

#include "./BSP/Voice_Module/voice_module.h"
#include "./SYSTEM/delay/delay.h"

/**
 * @brief       语音模块初始化
 * @详细        初始化PD2引脚为推挽输出
 * @param       无
 * @retval      无
 */
void voice_init(void)
{
    GPIO_InitTypeDef gpio_init_struct = {0};
    
    /* 使能GPIOD时钟 */
    VOICE_GPIO_CLK_ENABLE();
    VOICE_REC_KEY_CLK_ENABLE();
    
    /* 配置PD2为推挽输出 */
    gpio_init_struct.Pin = VOICE_GPIO_PIN;
    gpio_init_struct.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init_struct.Pull = GPIO_PULLUP;  /* 上拉，默认高电平（关闭） */
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
    
    HAL_GPIO_Init(VOICE_GPIO_PORT, &gpio_init_struct);
    
    /* 初始状态：关闭语音模块 */
    VOICE_OFF();

    /* 配置PC0为推挽输出，默认低电平 */
    gpio_init_struct.Pin = VOICE_REC_KEY_PIN;
    gpio_init_struct.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init_struct.Pull = GPIO_PULLDOWN;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(VOICE_REC_KEY_PORT, &gpio_init_struct);

    HAL_GPIO_WritePin(VOICE_REC_KEY_PORT, VOICE_REC_KEY_PIN, GPIO_PIN_RESET);
}

/**
 * @brief       开始录音
 * @详细        PC0拉高启动录音
 * @param       无
 * @retval      无
 */
void voice_record_start(void)
{
    HAL_GPIO_WritePin(VOICE_REC_KEY_PORT, VOICE_REC_KEY_PIN, GPIO_PIN_SET);
}

/**
 * @brief       停止录音
 * @详细        PC0拉低停止录音
 * @param       无
 * @retval      无
 */
void voice_record_stop(void)
{
    HAL_GPIO_WritePin(VOICE_REC_KEY_PORT, VOICE_REC_KEY_PIN, GPIO_PIN_RESET);
}



/**
 * @brief       开启语音模块
 * @param       无
 * @retval      无
 */
void voice_on(void)
{
    VOICE_ON();
}

/**
 * @brief       关闭语音模块
 * @param       无
 * @retval      无
 */
void voice_off(void)
{
    VOICE_OFF();
}

/**
 * @brief       语音模块鸣叫指定时间
 * @详细        开启语音模块，延时指定时间后关闭
 * @param       duration: 鸣叫时间(ms)
 * @retval      无
 */
void voice_beep(uint16_t duration)
{
    VOICE_ON();
    delay_ms(duration);
    VOICE_OFF();
}
