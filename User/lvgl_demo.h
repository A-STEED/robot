/**
 ****************************************************************************************************
 * @file        lvgl_demo.h
 * @version     V1.0
 * @brief       LVGL lv_list(列表) 实现
 ****************************************************************************************************
 * @attention   Waiken-Smart 版权所�?
 *
 * 实现平台:    STM32H723ZGT6系统�?
 *
 ****************************************************************************************************
 */
 
#ifndef __LVGL_DEMO_H
#define __LVGL_DEMO_H

#include "./SYSTEM/sys/sys.h"
#include "./BSP/INERTIAL_NAV/inertial_nav.h"
/* 注意：不能在这里直接包含queue.h，因为需要先包含FreeRTOS.h */
/* 改为使用前向声明 */

struct QueueDefinition; /* FreeRTOS队列结构体前向声�?*/
typedef struct QueueDefinition* QueueHandle_t;

/* 全局队列声明 */
extern QueueHandle_t g_stepmotor_queue;        /* 电机控制队列 */
extern QueueHandle_t g_uart4_queue;            /* UART4数据队列 */
extern QueueHandle_t g_uart4_display_queue;    /* UART4显示数据队列 */


typedef struct {
    float yaw;
    float pitch;
    float roll;
    float temperature;
    uint32_t timestamp;
} IMUDisplayData_t;

uint8_t lvgl_demo_get_latest_imu(IMUDisplayData_t *data);
float lvgl_demo_get_latest_yaw(void);
void lvgl_demo_set_latest_imu(const IMUDisplayData_t *data);
uint8_t lvgl_demo_get_latest_nav_pose(InertialNavPose_t *pose);
void lvgl_demo_start_fixed_route(void);
void lvgl_demo_stop_fixed_route(void);
uint8_t lvgl_demo_fixed_route_is_running(void);
void lvgl_demo(void);   /* lvgl演示 */

#endif
