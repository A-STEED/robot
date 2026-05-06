/**
 ****************************************************************************************************
 * @file        stepmotor_test.c
 * @version     V1.0
 * @brief       步进电机驱动测试程序
 ****************************************************************************************************
 * @attention   Waiken-Smart 慧勤智远
 *
 * 实验平台:    STM32H723ZGT6小系统板
 *
 ****************************************************************************************************
 */

#include "./BSP/STEPMOTOR/stepmotor.h"
#include "FreeRTOS.h"
#include "task.h"

/**
 * @brief       步进电机测试任务
 * @detail      测试新的步进电机驱动接口
 * @param       pvParameters : 任务参数(未使用)
 * @retval      无
 */
void stepmotor_test_task(void *pvParameters)
{
    printf("Starting stepmotor test...\n");

    /* 初始化步进电机 */
    stepmotor_init();

    /* 使能电机 */
    stepmotor_enable();

    printf("Stepmotor initialized and enabled\n");

    while (1)
    {
        printf("Testing motor functions...\n");

        /* 测试1: 转动90度 */
        printf("Test 1: Rotating 90 degrees\n");
        stepmotor_move_angle(90);
        vTaskDelay(2000);

        /* 测试2: 转动-90度（反向）*/
        printf("Test 2: Rotating -90 degrees (reverse)\n");
        stepmotor_move_angle(-90);
        vTaskDelay(2000);

        /* 测试3: 左右电机不同速度 */
        printf("Test 3: Left motor speed 50, Right motor speed 30\n");
        stepmotor_move_speed(50, 30);
        vTaskDelay(3000);

        /* 停止电机 */
        printf("Test 4: Stopping motors\n");
        stepmotor_move_speed(0, 0);
        vTaskDelay(2000);

        /* 测试5: 左右电机反向 */
        printf("Test 5: Left motor reverse, Right motor forward\n");
        stepmotor_move_speed(-40, 40);
        vTaskDelay(3000);

        /* 停止电机 */
        stepmotor_move_speed(0, 0);
        vTaskDelay(2000);

        printf("Test cycle completed\n");
    }
}

/**
 * @brief       创建步进电机测试任务
 * @param       无
 * @retval      无
 */
void stepmotor_test_create(void)
{
    TaskHandle_t TestTask_Handler;

    xTaskCreate((TaskFunction_t)stepmotor_test_task,
                (const char *)"stepmotor_test",
                (uint16_t)512,
                (void *)NULL,
                (UBaseType_t)5,
                (TaskHandle_t *)&TestTask_Handler);

    printf("Stepmotor test task created\n");
}