/**
 ****************************************************************************************************
 * @file        voice_module.h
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

#ifndef __VOICE_MODULE_H
#define __VOICE_MODULE_H

#include "./SYSTEM/sys/sys.h"
#include "stm32h7xx_hal_gpio.h"

/* 启动一次播放引脚定义 */
#define VOICE_GPIO_PORT     GPIOD
#define VOICE_GPIO_PIN      GPIO_PIN_2
#define VOICE_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOD_CLK_ENABLE(); }while(0)

/* 录音引脚定义：PB13 */
#define VOICE_REC_KEY_PORT           GPIOB
#define VOICE_REC_KEY_PIN            GPIO_PIN_13
#define VOICE_REC_KEY_CLK_ENABLE()   do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)


/* 语音模块控制宏 */
#define VOICE_ON()     do{ HAL_GPIO_WritePin(VOICE_GPIO_PORT, VOICE_GPIO_PIN, GPIO_PIN_SET); }while(0)  /* 高电平触发 */
#define VOICE_OFF()    do{ HAL_GPIO_WritePin(VOICE_GPIO_PORT, VOICE_GPIO_PIN, GPIO_PIN_RESET); }while(0)   /* 低电平关闭 */

//
typedef struct {
    uint8_t command;
} VoiceCom_t;

/* Medical Reminder数据结构体 */
typedef struct {
    int8_t hours;        /* 小时 */
    int8_t minutes;      /* 分钟 */
    uint8_t command;     /* 命令：1-设置提醒时间，2-启动录音，3-停止录音 */
} MedicalReminderData_t;

/* 函数声明 */
void voice_init(void);          /* 语音模块初始化 */
void voice_on(void);            /* 语音模块开启 */
void voice_off(void);           /* 语音模块关闭 */
void voice_beep(uint16_t duration);  /* 语音模块鸣叫指定时间(ms) */
/* 录音函数 */
void voice_record_start(void);
void voice_record_stop(void);
#endif