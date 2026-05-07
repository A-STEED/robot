/**
 ****************************************************************************************************
 * @file        lv_mainstart.h
 * @version     V1.0
 * @brief       LVGL 主界面和子界�?
 ****************************************************************************************************
 * @attention   Waiken-Smart 自动�?
 *
 * 实验平台:    STM32H723ZGT6小系统板
 *
 ****************************************************************************************************
 */
#include "./SYSTEM/sys/sys.h"
#include "lvgl.h"

/* 前向声明FreeRTOS队列类型 */
struct QueueDefinition;
typedef struct QueueDefinition* QueueHandle_t;

#ifndef __LV_MAINSTART_H
#define __LV_MAINSTART_H

void lv_mainstart(void);          /* 主界面入�?*/
void lv_motor_control(void);      /* 电机控制界面 */
void lv_uart4_display(void);      /* UART4数据显示界面 */
void lv_medical_reminder(void);   /* medical voice screen */
void lv_emergency_alarm_screen(void);
void lv_emergency_alarm_request_show(void);
/* 紧急报警界面全局变量 */
extern lv_obj_t *emergency_alarm_scr;

/* 外部队列和变量声�?*/
extern uint8_t g_motor_running;   /* 电机运行状�?*/
extern QueueHandle_t g_medical_reminder_queue; /* 医疗提醒队列 */

#endif
