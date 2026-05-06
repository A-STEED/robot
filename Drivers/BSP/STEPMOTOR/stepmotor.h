/**
 ****************************************************************************************************
 * @file        stepmotor.h
 * @version     V2.0
 * @brief       57步进电机驱动（TB6600驱动器）- 四电机独立PWM控制
 ****************************************************************************************************
 * @attention   Waiken-Smart 慧勤智远
 *
 * 实验平台:    STM32H723ZGT6小系统板
 * 电机配置:    4个57步进电机，TB6600驱动器，16细分
 * 定时器配置:  4个独立定时器生成PWM脉冲
 *
 ****************************************************************************************************
 */

#ifndef __STEPMOTOR_H
#define __STEPMOTOR_H

#include "./SYSTEM/sys/sys.h"
#include "stm32h7xx_hal_gpio.h"
#include "stm32h7xx_hal_gpio_ex.h"

/* 电机数量定义 */
#define MOTOR_COUNT 4

/* 电机编号定义 */
#define MOTOR_LEFT_FRONT    0    /* 左前电机 */
#define MOTOR_LEFT_REAR     1    /* 左后电机 */
#define MOTOR_RIGHT_FRONT   2    /* 右前电机 */
#define MOTOR_RIGHT_REAR    3    /* 右后电机 */

/* 电机参数定义 */
#define STEPMOTOR_STEPS_PER_REV      200     /* 电机固有步距角1.8度，每圈200步 */
#define STEPMOTOR_MICROSTEPS         16      /* 16细分 */
#define STEPMOTOR_PULSES_PER_REV     (STEPMOTOR_STEPS_PER_REV * STEPMOTOR_MICROSTEPS)  /* 每圈脉冲数 */

/*
 * 四电机引脚配置（避免与LCD屏幕冲突）
 * PUL引脚使用：左侧两轮共用PB3，右侧两轮共用PB4
 * DIR引脚使用：左前PE2，左后PC8，右侧两轮共用PE3
 */

/* 左前电机控制引脚 - PUL使用PB3 */
#define MOTOR0_DIR_GPIO_PORT     GPIOE
#define MOTOR0_DIR_GPIO_PIN      GPIO_PIN_2  /* 使用PE2，开发板引出 */
#define MOTOR0_DIR_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOE_CLK_ENABLE(); }while(0)
#define MOTOR0_PUL_GPIO_PORT     GPIOB
#define MOTOR0_PUL_GPIO_PIN      GPIO_PIN_3  /* PB3 for PWM */
#define MOTOR0_PUL_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

/* 左后电机控制引脚 - PUL使用PB3 */
#define MOTOR1_DIR_GPIO_PORT     GPIOC
#define MOTOR1_DIR_GPIO_PIN      GPIO_PIN_8  /* left rear DIR uses PC8 */
#define MOTOR1_DIR_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOC_CLK_ENABLE(); }while(0)
#define MOTOR1_PUL_GPIO_PORT     GPIOB
#define MOTOR1_PUL_GPIO_PIN      GPIO_PIN_3  /* PB3 for PWM */
#define MOTOR1_PUL_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

/* 右前电机控制引脚 - PUL使用PB4 */
#define MOTOR2_DIR_GPIO_PORT     GPIOE
#define MOTOR2_DIR_GPIO_PIN      GPIO_PIN_3  /* right side shares PE3 */
#define MOTOR2_DIR_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOE_CLK_ENABLE(); }while(0)
#define MOTOR2_PUL_GPIO_PORT     GPIOB  /* PB4 for PWM */
#define MOTOR2_PUL_GPIO_PIN      GPIO_PIN_4
#define MOTOR2_PUL_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

/* 右后电机控制引脚 - PUL使用PB4 */
#define MOTOR3_DIR_GPIO_PORT     GPIOE
#define MOTOR3_DIR_GPIO_PIN      GPIO_PIN_3  /* right side shares PE3 */
#define MOTOR3_DIR_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOE_CLK_ENABLE(); }while(0)
#define MOTOR3_PUL_GPIO_PORT     GPIOB  /* PB4 for PWM */
#define MOTOR3_PUL_GPIO_PIN      GPIO_PIN_4
#define MOTOR3_PUL_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

/* 通用使能引脚 */
#define STEPMOTOR_ENA_GPIO_PORT     GPIOB
#define STEPMOTOR_ENA_GPIO_PIN      GPIO_PIN_12
#define STEPMOTOR_ENA_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

/* 引脚操作宏定义 */
#define MOTOR0_DIR(x)    do{ x ? HAL_GPIO_WritePin(MOTOR0_DIR_GPIO_PORT, MOTOR0_DIR_GPIO_PIN, GPIO_PIN_SET) : \
                                      HAL_GPIO_WritePin(MOTOR0_DIR_GPIO_PORT, MOTOR0_DIR_GPIO_PIN, GPIO_PIN_RESET); }while(0)
#define MOTOR1_DIR(x)    do{ x ? HAL_GPIO_WritePin(MOTOR1_DIR_GPIO_PORT, MOTOR1_DIR_GPIO_PIN, GPIO_PIN_SET) : \
                                      HAL_GPIO_WritePin(MOTOR1_DIR_GPIO_PORT, MOTOR1_DIR_GPIO_PIN, GPIO_PIN_RESET); }while(0)
#define MOTOR2_DIR(x)    do{ x ? HAL_GPIO_WritePin(MOTOR2_DIR_GPIO_PORT, MOTOR2_DIR_GPIO_PIN, GPIO_PIN_SET) : \
                                      HAL_GPIO_WritePin(MOTOR2_DIR_GPIO_PORT, MOTOR2_DIR_GPIO_PIN, GPIO_PIN_RESET); }while(0)
#define MOTOR3_DIR(x)    do{ x ? HAL_GPIO_WritePin(MOTOR3_DIR_GPIO_PORT, MOTOR3_DIR_GPIO_PIN, GPIO_PIN_SET) : \
                                      HAL_GPIO_WritePin(MOTOR3_DIR_GPIO_PORT, MOTOR3_DIR_GPIO_PIN, GPIO_PIN_RESET); }while(0)

#define STEPMOTOR_ENA(x)    do{ x ? HAL_GPIO_WritePin(STEPMOTOR_ENA_GPIO_PORT, STEPMOTOR_ENA_GPIO_PIN, GPIO_PIN_SET) : \
                                      HAL_GPIO_WritePin(STEPMOTOR_ENA_GPIO_PORT, STEPMOTOR_ENA_GPIO_PIN, GPIO_PIN_RESET); }while(0)

/* 定时器定义 */
#define MOTOR0_TIM                  TIM2
#define MOTOR0_TIM_CHANNEL          TIM_CHANNEL_2  /* PB3: TIM2_CH2 */
#define MOTOR0_TIM_CLK_ENABLE()     __HAL_RCC_TIM2_CLK_ENABLE()
#define MOTOR0_TIM_GPIO_AF          GPIO_AF1_TIM2

#define MOTOR1_TIM                  TIM2
#define MOTOR1_TIM_CHANNEL          TIM_CHANNEL_2  /* PB3: TIM2_CH2 */
#define MOTOR1_TIM_CLK_ENABLE()     __HAL_RCC_TIM2_CLK_ENABLE()
#define MOTOR1_TIM_GPIO_AF          GPIO_AF1_TIM2

/* TIM2寄存器地址，用于调试 */
#define TIM2_BASE_ADDR              TIM2

#define MOTOR2_TIM                  TIM3
#define MOTOR2_TIM_CHANNEL          TIM_CHANNEL_1  /* PB4: TIM3_CH1 */
#define MOTOR2_TIM_CLK_ENABLE()     __HAL_RCC_TIM3_CLK_ENABLE()
#define MOTOR2_TIM_GPIO_AF          GPIO_AF2_TIM3

#define MOTOR3_TIM                  TIM3
#define MOTOR3_TIM_CHANNEL          TIM_CHANNEL_1  /* PB4: TIM3_CH1 */
#define MOTOR3_TIM_CLK_ENABLE()     __HAL_RCC_TIM3_CLK_ENABLE()
#define MOTOR3_TIM_GPIO_AF          GPIO_AF2_TIM3

/* 电机状态结构体 */
typedef struct {
    uint8_t motor_id;           /* 电机ID */
    uint8_t direction;          /* 转动方向：0=顺时针，1=逆时针 */
    uint32_t target_pulses;     /* 目标脉冲数 */
    uint32_t current_pulses;    /* 当前脉冲数 */
    uint32_t pulse_frequency;   /* 脉冲频率(Hz) */
    uint8_t is_running;         /* 运行状态 */
    TIM_HandleTypeDef *htim;    /* 定时器句柄 */
    uint32_t tim_channel;       /* 定时器通道 */
} MotorStatus_t;

typedef struct {
    uint8_t command;
    int16_t speed_l;              /* 左电机速度（-100到100）*/
    int16_t speed_r;              /* 右电机速度（-100到100）*/
    float target_yaw;             /* Target yaw angle in degrees */
    uint8_t use_yaw_pid;          /* 1=enable yaw PID, 0=manual speed without PID */
} MotorCom_t;

/* 函数声明 */
void stepmotor_init(void);                                      /* 步进电机初始化 */
void stepmotor_enable(void);                                    /* 使能所有电机 */
void stepmotor_disable(void);                                   /* 失能所有电机 */

/* 核心功能函数 */
void stepmotor_move_angle(int angle);                           /* 转动指定角度 */
void stepmotor_move_speed(int16_t left_speed, int16_t right_speed);     /* 左右电机分别控制速度 (-100到100) */

/* 辅助函数 */
void stepmotor_set_direction(uint8_t motor_id, uint8_t direction); /* 设置单个电机方向 */
void stepmotor_stop_motor(uint8_t motor_id);                    /* 停止指定电机 */
void stepmotor_stop_all(void);                                  /* 停止所有电机 */
void stepmotor_stop_all_smooth(void);                           /* 平滑停止所有电机（先减速到0再失能）*/
uint8_t stepmotor_is_running(uint8_t motor_id);                /* 检查电机是否运行 */
void stepmotor_update_pulses(void);                             /* 更新电机脉冲计数（任务循环中调用） */

void stepmotor_odometry_update(float dt_s);
void stepmotor_get_side_pulses(int64_t *left_pulses, int64_t *right_pulses);
void stepmotor_reset_side_pulses(void);
void stepmotor_timer_period_elapsed(TIM_TypeDef *tim);
void stepmotor_tim2_irq_handler(void);
void stepmotor_tim3_irq_handler(void);

#endif
