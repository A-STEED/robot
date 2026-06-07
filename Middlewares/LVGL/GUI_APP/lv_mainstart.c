/**
 ****************************************************************************************************
 * @file        lv_mainstart.c
 * @version     V1.0
 * @brief       LVGL lv_list(列表) 实验
 ****************************************************************************************************
 * @attention   Waiken-Smart 慧勤智远
 *
 * 实验平台:    STM32H723ZGT6小系统板
 *
 ****************************************************************************************************
 */
 
#include "LVGL/GUI_APP/lv_mainstart.h"
#include "LVGL/GUI_APP/lv_logo.h"
#include "LVGL/GUI_APP/robot_start_log.c"
#include "lvgl.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "./BSP/STEPMOTOR/stepmotor.h"  /* 包含步进电机驱动头文�?*/
#include "./SYSTEM/usart/usart.h"      /* 包含串口头文�?*/
#include "./BSP/Voice_Module/voice_module.h"
#include "FreeRTOS.h"                      /* FreeRTOS核心头文件 */
#include "queue.h"                         /* FreeRTOS队列 */
#include "event_groups.h"                   /* FreeRTOS事件标志组：用于控制点滴任务启停 */
extern QueueHandle_t g_stepmotor_queue;    /* 电机控制队列 */
extern QueueHandle_t g_uart4_queue;        /* UART4数据队列 */
extern QueueHandle_t g_uart4_display_queue; /* UART4显示数据队列 */
extern QueueHandle_t g_voice_trigger_queue; /* 语音触发队列 */
extern EventGroupHandle_t g_drip_event_group; /* 点滴状态事件标志组（来自lvgl_demo.c） */
extern volatile uint8_t g_drip_status;         /* 当前点滴状态（来自lvgl_demo.c） */
extern volatile uint8_t g_drip_rate;           /* 当前点滴滴速（来自lvgl_demo.c） */
#define DRIP_STATUS_ACTIVE    (1 << 0)      /* 点滴状态激活标志位：与lvgl_demo.c中定义保持一致 */

/* JY61P显示数据结构�?- 与其他文件保持一�?*/
typedef struct {
    float yaw;           /* 偏航�?*/
    float pitch;         /* 俯仰�?*/
    float roll;          /* 横滚�?*/
    float temperature;   /* 温度 */
    uint32_t timestamp;  /* 时间�?*/
} IMUDisplayData_t;
extern uint8_t lvgl_demo_get_latest_imu(IMUDisplayData_t *data);



/* 获取当前活动屏幕的宽�?*/
#define scr_act_width() lv_obj_get_width(lv_scr_act())
#define scr_act_height() lv_obj_get_height(lv_scr_act())

static lv_obj_t *list;              /* 定义列表 */
static lv_obj_t *list_label;        /* 定义标签 */
static lv_obj_t *motor_btn;         /* 定义电机控制按钮 */
static lv_obj_t *control_panel;      /* 电机控制面板 */
static lv_obj_t *left_speed_label;   /* 左电机速度标签 */
static lv_obj_t *left_speed_input;   /* 左电机速度输入�?*/
static lv_obj_t *right_speed_label;  /* 右电机速度标签 */
static lv_obj_t *right_speed_input;  /* 右电机速度输入�?*/
static lv_obj_t *target_yaw_input;   /* Target yaw input */
static lv_obj_t *value_label;        /* 数值显示标�?*/
static lv_obj_t *start_btn;          /* 开始按�?*/
static lv_obj_t *stop_btn;           /* 停止按钮 */
static const lv_font_t *font;       /* 定义字体 */
static lv_obj_t *kb;                 /* 键盘对象 */

/* UART4显示界面全局变量 */
lv_obj_t *g_uart_data_label = NULL;
lv_obj_t *g_uart_status_label = NULL;
static lv_timer_t *g_uart_timer = NULL;  /* UART数据定时器句�?*/

/* 电机控制界面全局变量 */
static lv_timer_t *g_motor_timer = NULL;  /* 电机状态定时器句柄 */

/* JY61P显示界面全局变量 */
lv_obj_t *g_imu_yaw_label = NULL;
lv_obj_t *g_imu_pitch_label = NULL;
lv_obj_t *g_imu_roll_label = NULL;
lv_obj_t *g_imu_temp_label = NULL;
lv_obj_t *g_imu_status_label = NULL;
static lv_timer_t *g_imu_timer = NULL;  /* JY61P数据定时器句�?*/

/* Medical Reminder 相关变量 */
static lv_obj_t *g_medical_status_label = NULL;
static lv_obj_t *g_hour_input = NULL;
static lv_obj_t *g_minute_input = NULL;
static lv_obj_t *g_medical_kb = NULL;  /* 医疗提醒独立键盘 */
int8_t g_reminder_hours = 0;
int8_t g_reminder_minutes = 0;
static lv_timer_t *g_medical_timer = NULL;

/* 点滴状态界面全局变量 */
lv_obj_t *g_drip_status_label = NULL;   /* 点滴状态标签 */
lv_obj_t *g_drip_rate_label = NULL;     /* 点滴滴速标签 */
static lv_timer_t *g_drip_timer = NULL; /* 点滴数据更新定时器 */

/* 点滴状态定义 */
#define DROP_NONE    0  /* 无点滴 */
#define DROP_SLOW    1  /* 慢速点滴 */
#define DROP_NORMAL  2  /* 正常点滴 */
#define DROP_FAST    3  /* 快速点滴 */

/* 函数前向声明 */
static void motor_btn_home_event_cb(lv_event_t *e);
static void motor_btn_developer_event_cb(lv_event_t *e);
static void uart_btn_home_event_cb(lv_event_t *e);
static void uart_btn_developer_event_cb(lv_event_t *e);
static void imu_btn_home_event_cb(lv_event_t *e);
static void imu_btn_developer_event_cb(lv_event_t *e);
static void medical_btn_home_event_cb(lv_event_t *e);
static void drip_btn_home_event_cb(lv_event_t *e);
static void lv_motor_control(void);
void lv_uart4_display(void);
void lv_imu_display(void);
void lv_medical_reminder(void);
void lv_drip_status(void);
static void lv_home_screen(void);
void lv_developer_screen(void);

/* 导航来源枚举 */
typedef enum {
    FROM_HOME = 0,      /* 来自主界面 */
    FROM_DEVELOPER      /* 来自开发者界面 */
} screen_source_t;

/* 全局变量 */
int16_t g_left_speed = 5;           /* left motor speed */
int16_t g_right_speed = 5;          /* right motor speed */
screen_source_t g_screen_source = FROM_HOME;  /* 当前界面来源 */
float g_target_yaw = 0.0f;          /* Target yaw angle */
uint8_t g_motor_running = 0;        /* 电机运行状�?*/
static lv_obj_t *status_label;      /* 状态标�?*/

static void motor_update_value_label(void)
{
    if (value_label != NULL)
    {
        char value_buf[96];
        snprintf(value_buf, sizeof(value_buf), "L %d | R %d | Yaw %.1f",
                 g_left_speed, g_right_speed, g_target_yaw);
        lv_label_set_text(value_label, value_buf);
    }
}


/**
 * @brief  列表按钮事件回调
 * @param  *e ：事件相关参数的集合，它包含了该事件的所有数�?
 * @return �?
 */
static void list_btn_event_cb(lv_event_t *e)
{
    lv_obj_t *list_btn = lv_event_get_target(e);                                   /* 获取触发�?*/

    lv_label_set_text(list_label, lv_list_get_btn_text(list, list_btn));           /* 获取按钮文本并显�?*/

    lv_obj_add_state(list_btn, LV_STATE_FOCUS_KEY);                                /* 添加状态（聚焦�?*/
}

/**
 * @brief  电机控制按钮事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void motor_btn_event_cb(lv_event_t *e)
{
    lv_motor_control();  /* 进入电机控制界面 */
}

/**
 * @brief  串口显示按钮事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void uart_btn_event_cb(lv_event_t *e)
{
    lv_uart4_display();  /* 进入串口显示界面 */
}

/**
 * @brief  返回主界面按钮事件回�?
 * @param  *e: 事件参数
 * @return �?
 */
static void back_to_home_event_cb(lv_event_t *e)
{
    /* 删除电机状态定时器 */
    if (g_motor_timer != NULL)
    {
        lv_timer_del(g_motor_timer);
        g_motor_timer = NULL;
    }

    /* 删除UART数据定时�?*/
    if (g_uart_timer != NULL)
    {
        lv_timer_del(g_uart_timer);
        g_uart_timer = NULL;
    }

    /* 删除JY61P数据定时�?*/
    if (g_imu_timer != NULL)
    {
        lv_timer_del(g_imu_timer);
        g_imu_timer = NULL;
    }

    /* 删除点滴状态定时器 */
    if (g_drip_timer != NULL)
    {
        lv_timer_del(g_drip_timer);
        g_drip_timer = NULL;
    }

    /* 清除全局UI对象指针,防止野指�?*/
    g_uart_data_label = NULL;
    g_uart_status_label = NULL;
    g_imu_yaw_label = NULL;
    g_imu_pitch_label = NULL;
    g_imu_roll_label = NULL;
    g_imu_temp_label = NULL;
    g_imu_status_label = NULL;
    g_drip_status_label = NULL;
    g_drip_rate_label = NULL;
    g_medical_status_label = NULL;
    g_hour_input = NULL;
    g_minute_input = NULL;
    g_medical_kb = NULL;
    kb = NULL;

    /* 根据来源返回相应界面 */
    if (g_screen_source == FROM_DEVELOPER)
    {
        lv_developer_screen();
    }
    else
    {
        lv_home_screen();
    }
    
    /* 重置来源为默认值 */
    g_screen_source = FROM_HOME;
    
    /* 清除DRIP_STATUS_ACTIVE标志位，使drip_task退出工作循环并进入阻塞等待状态 */
    /* 使用临界区保护，避免任务调度干扰UI更新 */
    if (g_drip_event_group != NULL)
    {
        taskENTER_CRITICAL();
        xEventGroupClearBits(g_drip_event_group, DRIP_STATUS_ACTIVE);
        taskEXIT_CRITICAL();
    }
}

/**
 * @brief  电机控制主页按钮事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void motor_btn_home_event_cb(lv_event_t *e)
{
    lv_motor_control();
}

/**
 * @brief  开发者界面电机控制按钮事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void motor_btn_developer_event_cb(lv_event_t *e)
{
    g_screen_source = FROM_DEVELOPER;
    lv_motor_control();
}

/**
 * @brief  串口显示主页按钮事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void uart_btn_home_event_cb(lv_event_t *e)
{
    lv_uart4_display();
}

/**
 * @brief  开发者界面UART按钮事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void uart_btn_developer_event_cb(lv_event_t *e)
{
    g_screen_source = FROM_DEVELOPER;
    lv_uart4_display();
}

/**
 * @brief  JY61P传感器主页按钮事件回�?
 * @param  *e: 事件参数
 * @return �?
 */
static void imu_btn_home_event_cb(lv_event_t *e)
{
    lv_imu_display();
}

/**
 * @brief  开发者界面IMU按钮事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void imu_btn_developer_event_cb(lv_event_t *e)
{
    g_screen_source = FROM_DEVELOPER;
    lv_imu_display();
}

static void medical_btn_home_event_cb(lv_event_t *e)
{
    lv_medical_reminder();
}

/**
 * @brief  点滴状态界面按钮回调函数
 * @detail 点击点滴状态卡片时触发：
 *         1. 创建点滴状态界面
 *         2. 设置事件标志位，唤醒drip_task执行任务
 * @param  e: 事件参数（未使用）
 * @return 无
 */
static void drip_btn_home_event_cb(lv_event_t *e)
{
    (void)e;
    
    /* 创建点滴状态界面 */
    lv_drip_status();
    
    /* 设置DRIP_STATUS_ACTIVE标志位，唤醒drip_task从阻塞态进入工作态 */
    /* 使用临界区保护，避免任务调度干扰UI更新 */
    if (g_drip_event_group != NULL)
    {
        taskENTER_CRITICAL();
        xEventGroupSetBits(g_drip_event_group, DRIP_STATUS_ACTIVE);
        taskEXIT_CRITICAL();
    }
}

/**
 * @brief  左电机速度输入框事件回�?
 * @param  *e: 事件参数
 * @return �?
 */
static void left_speed_input_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *input = lv_event_get_target(e);

    /* 只在键盘点击确定或输入框失焦时更新数�?*/
    if (code != LV_EVENT_READY && code != LV_EVENT_DEFOCUSED)
    {
        return;
    }

    const char *text = lv_textarea_get_text(input);

    if (text != NULL && strlen(text) > 0)
    {
        int speed = atoi(text);

        /* 限制速度范围-100�?00 */
        if (speed > 100) speed = 100;
        if (speed < -100) speed = -100;

        g_left_speed = speed;

        printf("Left speed input confirmed: text=%s, speed=%d\n", text, g_left_speed);
        motor_update_value_label();
    }
}

/**
 * @brief  右电机速度输入框事件回�?
 * @param  *e: 事件参数
 * @return �?
 */
static void right_speed_input_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *input = lv_event_get_target(e);

    /* 只在键盘点击确定或输入框失焦时更新数�?*/
    if (code != LV_EVENT_READY && code != LV_EVENT_DEFOCUSED)
    {
        return;
    }

    const char *text = lv_textarea_get_text(input);

    if (text != NULL && strlen(text) > 0)
    {
        int speed = atoi(text);

        /* 限制速度范围-100�?00 */
        if (speed > 100) speed = 100;
        if (speed < -100) speed = -100;

        g_right_speed = speed;

        printf("Right speed input confirmed: text=%s, speed=%d\n", text, g_right_speed);
        motor_update_value_label();
    }
}

/**
 * @brief  开始按钮事件回�?
 * @param  *e: 事件参数
 * @return �?
 */

static void target_yaw_input_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *input = lv_event_get_target(e);

    if (code != LV_EVENT_READY && code != LV_EVENT_DEFOCUSED)
    {
        return;
    }

    const char *text = lv_textarea_get_text(input);

    if (text != NULL && strlen(text) > 0)
    {
        float yaw = (float)atof(text);
        char yaw_buf[24];

        while (yaw > 180.0f)
        {
            yaw -= 360.0f;
        }

        while (yaw < -180.0f)
        {
            yaw += 360.0f;
        }

        g_target_yaw = yaw;
        snprintf(yaw_buf, sizeof(yaw_buf), "%.1f", g_target_yaw);
        lv_textarea_set_text(input, yaw_buf);
        motor_update_value_label();

        printf("Target yaw input confirmed: text=%s, yaw=%.1f\n", text, g_target_yaw);
    }
}

static void start_btn_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED)
    {
        /* 双重检查防止重复点�?*/
        if (g_motor_running)
        {
            printf("Motor already running, ignore click\n");
            return;
        }

        g_motor_running = 1;

        /* 显示启动信息 */
        char status_buf[64];
        snprintf(status_buf, sizeof(status_buf), "Running: L %d R %d Yaw %.1f", g_left_speed, g_right_speed, g_target_yaw);
        lv_label_set_text(list_label, status_buf);
        printf("Start button: left_speed=%d, right_speed=%d, target_yaw=%.1f\n", g_left_speed, g_right_speed, g_target_yaw);

        /* 发送电机控制命令到队列 */
        MotorCom_t cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.command = 2;  /* 左右电机速度控制命令 */
        cmd.speed_l = g_left_speed;     /* 左电机速度 */
        cmd.speed_r = g_right_speed;    /* 右电机速度 */
        cmd.target_yaw = g_target_yaw;
        cmd.use_yaw_pid = 1;            /* UI keeps yaw PID enabled. */

        if (g_stepmotor_queue != NULL)
        {
            /* 使用portMAX_DELAY等待队列有空�?确保命令一定发送成�?*/
            if (xQueueSend(g_stepmotor_queue, &cmd, portMAX_DELAY) == pdPASS)
            {
                /* 发送成功，更新按钮状�?*/
                lv_obj_set_style_bg_color(start_btn, lv_color_hex(0xFF9800), LV_PART_MAIN);
                lv_obj_add_state(start_btn, LV_STATE_DISABLED);
                lv_obj_clear_state(stop_btn, LV_STATE_DISABLED);
                printf("Motor speed command sent successfully\n");
            }
            else
            {
                /* 发送失败（理论上不会发生），恢复状�?*/
                g_motor_running = 0;
                lv_label_set_text(list_label, "Failed to start");
                printf("Failed to send motor command\n");
            }
        }
        else
        {
            /* 队列为空，恢复状�?*/
            g_motor_running = 0;
            lv_label_set_text(list_label, "Queue not available");
            printf("Motor queue is NULL\n");
        }
    }
}

/**
 * @brief  停止按钮事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void stop_btn_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED)
    {
        g_motor_running = 0;
        lv_label_set_text(list_label, "Stopped");

        /* 立即恢复按钮状�?*/
        lv_obj_set_style_bg_color(start_btn, lv_color_hex(0x4CAF50), LV_PART_MAIN);
        lv_obj_clear_state(start_btn, LV_STATE_DISABLED);
        lv_obj_add_state(stop_btn, LV_STATE_DISABLED);

        /* 发送停止命令到队列 */
        MotorCom_t cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.command = 1;  /* 停止命令 */

        if (g_stepmotor_queue != NULL)
        {
            xQueueSend(g_stepmotor_queue, &cmd, portMAX_DELAY);
            printf("Stop command sent to motor task\n");
        }

        /* 使用新的电机驱动接口停止所有电�?*/
        stepmotor_stop_all();
    }
}

/**
 * @brief  电机状态检查定时器回调
 * @param  timer: 定时器句�?
 * @return �?
 */
static void motor_status_timer_cb(lv_timer_t *timer)
{
    uint8_t i;
    
    /* 安全检�?如果UI对象已被销�?则删除定时器 */
    if (start_btn == NULL || stop_btn == NULL || status_label == NULL)
    {
        if (g_motor_timer != NULL)
        {
            lv_timer_del(g_motor_timer);
            g_motor_timer = NULL;
        }
        return;
    }

    /* 检查是否有任何电机在运�?- 直接使用g_motor_running判断 */
    for (i = 0; i < 4; i++)  /* 4个电�?*/
    {
        if (stepmotor_is_running(i))
        {
            break;
        }
    }

    /* 优先使用软件运行状态，只有在软件状态为停止且硬件也为停止时才更新UI */
    if (!g_motor_running)
    {
        /* 软件状态为停止 */
        lv_obj_clear_state(start_btn, LV_STATE_DISABLED);
        lv_obj_set_style_bg_color(start_btn, lv_color_hex(0x4CAF50), LV_PART_MAIN);
        lv_obj_add_state(stop_btn, LV_STATE_DISABLED);

        if (status_label != NULL)
        {
            lv_label_set_text(status_label, "Ready");
        }
    }
    else
    {
        /* 软件状态为运行�?*/
        lv_obj_add_state(start_btn, LV_STATE_DISABLED);
        lv_obj_clear_state(stop_btn, LV_STATE_DISABLED);

        if (status_label != NULL)
        {
            lv_label_set_text(status_label, "Running");
        }
    }
}

/**
 * @brief  文本输入框事件回�?
 * @param  *e: 事件参数
 * @return �?
 */
static void textarea_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *ta = lv_event_get_target(e);

    if (code == LV_EVENT_FOCUSED)
    {
        /* 输入框获得焦点时显示键盘 */
        lv_keyboard_set_textarea(kb, ta);
        lv_obj_clear_flag(kb, LV_OBJ_FLAG_HIDDEN);
    }
    else if (code == LV_EVENT_DEFOCUSED)
    {
        /* 输入框失去焦点时隐藏键盘 */
        lv_obj_add_flag(kb, LV_OBJ_FLAG_HIDDEN);
    }
}

/**
 * @brief  键盘事件回调
 * @param  *e: 事件参数
 * @return �?
 */
static void keyboard_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *kb = lv_event_get_target(e);

    if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL)
    {
        /* 键盘确定或取消时隐藏键盘 */
        lv_obj_add_flag(kb, LV_OBJ_FLAG_HIDDEN);

        /* 清除焦点 */
        lv_obj_t *ta = lv_keyboard_get_textarea(kb);
        if (ta != NULL)
        {
            lv_obj_clear_state(ta, LV_STATE_FOCUSED);
        }
    }
}

/**
 * @brief  医疗提醒键盘事件回调（独立）
 * @param  *e: 事件参数
 * @return 无
 */
static void medical_keyboard_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *kb = lv_event_get_target(e);

    if (code == LV_EVENT_READY || code == LV_EVENT_CANCEL)
    {
        lv_obj_add_flag(kb, LV_OBJ_FLAG_HIDDEN);

        lv_obj_t *ta = lv_keyboard_get_textarea(kb);
        if (ta != NULL)
        {
            lv_obj_clear_state(ta, LV_STATE_FOCUSED);
        }
    }
}

/**
 * @brief  医疗提醒输入框事件回调（独立）
 * @param  *e: 事件参数
 * @return 无
 */
static void medical_textarea_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *ta = lv_event_get_target(e);

    if (code == LV_EVENT_FOCUSED)
    {
        lv_keyboard_set_textarea(g_medical_kb, ta);
        lv_obj_clear_flag(g_medical_kb, LV_OBJ_FLAG_HIDDEN);
    }
    else if (code == LV_EVENT_DEFOCUSED)
    {
        lv_obj_add_flag(g_medical_kb, LV_OBJ_FLAG_HIDDEN);
    }
}

/**
 * @brief  电机控制界面
 * @param  �?
 * @return �?
 */
static void lv_motor_control(void)
{
    /* 清除当前屏幕的所有对�?- 确保干净切换 */
    lv_obj_clean(lv_scr_act());
    
    /* 根据屏幕大小设置字体 */
    if (scr_act_width() <= 320)
    {
        font = &lv_font_montserrat_14;
    }
    else if (scr_act_width() <= 480)
    {
        font = &lv_font_montserrat_16;
    }
    else
    {
        font = &lv_font_montserrat_18;
    }

    /* 创建渐变背景 */
    lv_obj_t *bg = lv_obj_create(lv_scr_act());
    lv_obj_set_size(bg, LV_HOR_RES, LV_VER_RES);
    lv_obj_align(bg, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(bg, lv_color_hex(0x0f0c29), 0);
    lv_obj_set_style_border_width(bg, 0, 0);
    lv_obj_set_style_radius(bg, 0, 0);
    
    /* 创建顶部标题�?- 现代化设�?*/
    lv_obj_t *header = lv_obj_create(lv_scr_act());
    lv_obj_set_size(header, LV_HOR_RES, 65);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, lv_color_hex(0x302b63), 0);
    lv_obj_set_style_bg_opa(header, 240, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_radius(header, 0, 0);
    lv_obj_set_style_shadow_width(header, 10, 0);
    lv_obj_set_style_shadow_color(header, lv_color_hex(0x000000), 0);
    lv_obj_set_style_shadow_opa(header, 100, 0);
    
    /* 返回按钮 - 圆形设计 */
    lv_obj_t *back_btn = lv_btn_create(header);
    lv_obj_set_size(back_btn, 50, 50);
    lv_obj_align(back_btn, LV_ALIGN_LEFT_MID, 15, 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0xc73e54), LV_STATE_PRESSED);
    lv_obj_set_style_radius(back_btn, 25, 0);
    lv_obj_set_style_shadow_width(back_btn, 8, 0);
    lv_obj_set_style_shadow_color(back_btn, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_shadow_opa(back_btn, LV_OPA_50, 0);
    
    lv_obj_t *back_icon = lv_label_create(back_btn);
    lv_label_set_text(back_icon, LV_SYMBOL_LEFT);
    lv_obj_set_style_text_font(back_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(back_icon, lv_color_hex(0xffffff), 0);
    lv_obj_center(back_icon);
    
    lv_obj_add_event_cb(back_btn, back_to_home_event_cb, LV_EVENT_CLICKED, NULL);
    
    /* 标题 */
    lv_obj_t *title_label = lv_label_create(header);
    lv_label_set_text(title_label, "Motor Control");
    lv_obj_set_style_text_font(title_label, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xffffff), 0);
    lv_obj_set_style_text_opa(title_label, LV_OPA_100, 0);
    lv_obj_align(title_label, LV_ALIGN_CENTER, 0, 0);
    
    /* 状态指示器 */
    lv_obj_t *status_indicator = lv_obj_create(header);
    lv_obj_set_size(status_indicator, 12, 12);
    lv_obj_align(status_indicator, LV_ALIGN_RIGHT_MID, -60, 0);
    lv_obj_set_style_bg_color(status_indicator, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(status_indicator, 6, 0);
    lv_obj_set_style_border_width(status_indicator, 2, 0);
    lv_obj_set_style_border_color(status_indicator, lv_color_hex(0xffffff), 0);

    /* 创建主控制面板容�?*/
    lv_obj_t *main_panel = lv_obj_create(lv_scr_act());
    lv_obj_set_width(main_panel, scr_act_width() - 30);
    lv_obj_set_height(main_panel, scr_act_height() - 100);
    lv_obj_align(main_panel, LV_ALIGN_TOP_MID, 0, 75);
    lv_obj_set_style_bg_color(main_panel, lv_color_hex(0x24243e), 0);
    lv_obj_set_style_bg_opa(main_panel, LV_OPA_90, 0);
    lv_obj_set_style_border_width(main_panel, 2, 0);
    lv_obj_set_style_border_color(main_panel, lv_color_hex(0x302b63), 0);
    lv_obj_set_style_radius(main_panel, 20, 0);
    lv_obj_set_style_pad_all(main_panel, 20, 0);
    lv_obj_set_style_shadow_width(main_panel, 20, 0);
    lv_obj_set_style_shadow_color(main_panel, lv_color_hex(0x000000), 0);
    lv_obj_set_style_shadow_opa(main_panel, LV_OPA_40, 0);

    /* 左电机速度卡片 */
    lv_obj_t *left_card = lv_obj_create(main_panel);
    lv_obj_set_size(left_card, lv_pct(45), 120);
    lv_obj_align(left_card, LV_ALIGN_TOP_LEFT, 0, 10);
    lv_obj_set_style_bg_color(left_card, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_border_width(left_card, 2, 0);
    lv_obj_set_style_border_color(left_card, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(left_card, 15, 0);
    lv_obj_set_style_pad_all(left_card, 12, 0);
    
    /* 左电机动车图�?*/
    lv_obj_t *left_icon = lv_label_create(left_card);
    lv_label_set_text(left_icon, LV_SYMBOL_GPS);
    lv_obj_set_style_text_font(left_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(left_icon, lv_color_hex(0x4ecca3), 0);
    lv_obj_align(left_icon, LV_ALIGN_TOP_LEFT, 5, 5);
    
    /* 左电机标�?*/
    left_speed_label = lv_label_create(left_card);
    lv_label_set_text(left_speed_label, "Left Motor");
    lv_obj_align(left_speed_label, LV_ALIGN_TOP_LEFT, 35, 8);
    lv_obj_set_style_text_font(left_speed_label, font, 0);
    lv_obj_set_style_text_color(left_speed_label, lv_color_hex(0x4ecca3), 0);

    /* 左电机速度输入�?*/
    left_speed_input = lv_textarea_create(left_card);
    lv_textarea_set_text(left_speed_input, "5");
    lv_textarea_set_accepted_chars(left_speed_input, "-0123456789");
    lv_textarea_set_one_line(left_speed_input, true);
    lv_textarea_set_placeholder_text(left_speed_input, "-100 ~ 100");
    lv_obj_set_width(left_speed_input, lv_pct(90));
    lv_obj_set_height(left_speed_input, 45);
    lv_obj_align(left_speed_input, LV_ALIGN_BOTTOM_MID, 0, -5);
    lv_obj_set_style_text_font(left_speed_input, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(left_speed_input, lv_color_hex(0xffffff), 0);
    lv_obj_set_style_bg_color(left_speed_input, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_border_width(left_speed_input, 2, 0);
    lv_obj_set_style_border_color(left_speed_input, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(left_speed_input, 10, 0);
    lv_obj_set_style_pad_ver(left_speed_input, 8, 0);
    lv_obj_set_style_pad_hor(left_speed_input, 10, 0);
    lv_obj_add_event_cb(left_speed_input, left_speed_input_event_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(left_speed_input, left_speed_input_event_cb, LV_EVENT_DEFOCUSED, NULL);
    lv_obj_add_event_cb(left_speed_input, textarea_event_cb, LV_EVENT_FOCUSED, NULL);

    /* 右电机速度卡片 */
    lv_obj_t *right_card = lv_obj_create(main_panel);
    lv_obj_set_size(right_card, lv_pct(45), 120);
    lv_obj_align(right_card, LV_ALIGN_TOP_RIGHT, 0, 10);
    lv_obj_set_style_bg_color(right_card, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_border_width(right_card, 2, 0);
    lv_obj_set_style_border_color(right_card, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_radius(right_card, 15, 0);
    lv_obj_set_style_pad_all(right_card, 12, 0);
    
    /* 右电机动车图�?*/
    lv_obj_t *right_icon = lv_label_create(right_card);
    lv_label_set_text(right_icon, LV_SYMBOL_GPS);
    lv_obj_set_style_text_font(right_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(right_icon, lv_color_hex(0xe94560), 0);
    lv_obj_align(right_icon, LV_ALIGN_TOP_LEFT, 5, 5);
    
    /* 右电机标�?*/
    right_speed_label = lv_label_create(right_card);
    lv_label_set_text(right_speed_label, "Right Motor");
    lv_obj_align(right_speed_label, LV_ALIGN_TOP_LEFT, 35, 8);
    lv_obj_set_style_text_font(right_speed_label, font, 0);
    lv_obj_set_style_text_color(right_speed_label, lv_color_hex(0xe94560), 0);

    /* 右电机速度输入�?*/
    right_speed_input = lv_textarea_create(right_card);
    lv_textarea_set_text(right_speed_input, "5");
    lv_textarea_set_accepted_chars(right_speed_input, "-0123456789");
    lv_textarea_set_one_line(right_speed_input, true);
    lv_textarea_set_placeholder_text(right_speed_input, "-100 ~ 100");
    lv_obj_set_width(right_speed_input, lv_pct(90));
    lv_obj_set_height(right_speed_input, 45);
    lv_obj_align(right_speed_input, LV_ALIGN_BOTTOM_MID, 0, -5);
    lv_obj_set_style_text_font(right_speed_input, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(right_speed_input, lv_color_hex(0xffffff), 0);
    lv_obj_set_style_bg_color(right_speed_input, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_border_width(right_speed_input, 2, 0);
    lv_obj_set_style_border_color(right_speed_input, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_radius(right_speed_input, 10, 0);
    lv_obj_set_style_pad_ver(right_speed_input, 8, 0);
    lv_obj_set_style_pad_hor(right_speed_input, 10, 0);
    lv_obj_add_event_cb(right_speed_input, right_speed_input_event_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(right_speed_input, right_speed_input_event_cb, LV_EVENT_DEFOCUSED, NULL);
    lv_obj_add_event_cb(right_speed_input, textarea_event_cb, LV_EVENT_FOCUSED, NULL);

    /* 当前速度显示面板 */
    lv_obj_t *speed_panel = lv_obj_create(main_panel);
    lv_obj_set_size(speed_panel, lv_pct(95), 86);
    lv_obj_align(speed_panel, LV_ALIGN_TOP_MID, 0, 145);
    lv_obj_set_style_bg_color(speed_panel, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_border_width(speed_panel, 2, 0);
    lv_obj_set_style_border_color(speed_panel, lv_color_hex(0x0f3460), 0);
    lv_obj_set_style_radius(speed_panel, 15, 0);
    lv_obj_set_style_pad_all(speed_panel, 10, 0);
    
    value_label = lv_label_create(speed_panel);
    char value_buf[64];
    snprintf(value_buf, sizeof(value_buf), "L %d | R %d | Yaw %.1f", g_left_speed, g_right_speed, g_target_yaw);
    lv_label_set_text(value_label, value_buf);
    lv_obj_align(value_label, LV_ALIGN_LEFT_MID, 8, 0);
    lv_obj_set_style_text_font(value_label, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(value_label, lv_color_hex(0xffd700), 0);

    lv_obj_t *target_yaw_label = lv_label_create(speed_panel);
    lv_label_set_text(target_yaw_label, "Yaw");
    lv_obj_set_style_text_font(target_yaw_label, font, 0);
    lv_obj_set_style_text_color(target_yaw_label, lv_color_hex(0x38bdf8), 0);
    lv_obj_align(target_yaw_label, LV_ALIGN_RIGHT_MID, -128, 0);

    target_yaw_input = lv_textarea_create(speed_panel);
    lv_textarea_set_text(target_yaw_input, "0.0");
    lv_textarea_set_accepted_chars(target_yaw_input, "-0123456789.");
    lv_textarea_set_one_line(target_yaw_input, true);
    lv_textarea_set_placeholder_text(target_yaw_input, "-180~180");
    lv_obj_set_size(target_yaw_input, 88, 40);
    lv_obj_align(target_yaw_input, LV_ALIGN_RIGHT_MID, -8, 0);
    lv_obj_set_style_text_font(target_yaw_input, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(target_yaw_input, lv_color_hex(0xffffff), 0);
    lv_obj_set_style_bg_color(target_yaw_input, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_border_width(target_yaw_input, 2, 0);
    lv_obj_set_style_border_color(target_yaw_input, lv_color_hex(0x38bdf8), 0);
    lv_obj_set_style_radius(target_yaw_input, 8, 0);
    lv_obj_set_style_pad_ver(target_yaw_input, 7, 0);
    lv_obj_set_style_pad_hor(target_yaw_input, 8, 0);
    lv_obj_add_event_cb(target_yaw_input, target_yaw_input_event_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(target_yaw_input, target_yaw_input_event_cb, LV_EVENT_DEFOCUSED, NULL);
    lv_obj_add_event_cb(target_yaw_input, textarea_event_cb, LV_EVENT_FOCUSED, NULL);

    /* 状态显示卡�?*/
    lv_obj_t *status_card = lv_obj_create(main_panel);
    lv_obj_set_size(status_card, lv_pct(95), 50);
    lv_obj_align(status_card, LV_ALIGN_TOP_MID, 0, 240);
    lv_obj_set_style_bg_color(status_card, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_border_width(status_card, 2, 0);
    lv_obj_set_style_border_color(status_card, lv_color_hex(0x533483), 0);
    lv_obj_set_style_radius(status_card, 12, 0);
    lv_obj_set_style_pad_all(status_card, 8, 0);
    
    /* 状态标�?*/
    lv_obj_t *status_label = lv_label_create(status_card);
    lv_label_set_text(status_label, "* Listening...");
    lv_obj_align(status_label, LV_ALIGN_LEFT_MID, 30, 0);
    lv_obj_set_style_text_font(status_label, font, 0);
    lv_obj_set_style_text_color(status_label, lv_color_hex(0x4ecca3), 0);

    list_label = status_label;

    /* 创建键盘 */
    kb = lv_keyboard_create(lv_scr_act());
    lv_obj_add_flag(kb, LV_OBJ_FLAG_HIDDEN);
    lv_keyboard_set_mode(kb, LV_KEYBOARD_MODE_NUMBER);
    lv_obj_add_event_cb(kb, keyboard_event_cb, LV_EVENT_ALL, NULL);

    /* 创建定时器检查电机状�?*/
    if (g_motor_timer == NULL)
    {
        g_motor_timer = lv_timer_create(motor_status_timer_cb, 500, NULL);
    }

    /* 开始按�?- 现代化设�?*/
    start_btn = lv_btn_create(main_panel);
    lv_obj_set_size(start_btn, lv_pct(42), 65);
    lv_obj_align(start_btn, LV_ALIGN_BOTTOM_LEFT, 5, -10);
    lv_obj_set_style_bg_color(start_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_bg_color(start_btn, lv_color_hex(0x3db892), LV_STATE_PRESSED);
    lv_obj_set_style_bg_color(start_btn, lv_color_hex(0x2a9d7a), LV_STATE_DISABLED);
    lv_obj_set_style_radius(start_btn, 15, 0);
    lv_obj_set_style_shadow_width(start_btn, 10, 0);
    lv_obj_set_style_shadow_color(start_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_shadow_opa(start_btn, LV_OPA_40, 0);
    
    lv_obj_t *start_label = lv_label_create(start_btn);
    lv_label_set_text(start_label, LV_SYMBOL_PLAY " Start");
    lv_obj_set_style_text_font(start_label, font, 0);
    lv_obj_set_style_text_color(start_label, lv_color_hex(0xffffff), 0);
    lv_obj_center(start_label);
    lv_obj_add_event_cb(start_btn, start_btn_event_cb, LV_EVENT_CLICKED, NULL);

    /* 停止按钮 - 现代化设�?*/
    stop_btn = lv_btn_create(main_panel);
    lv_obj_set_size(stop_btn, lv_pct(42), 65);
    lv_obj_align(stop_btn, LV_ALIGN_BOTTOM_RIGHT, -5, -10);
    lv_obj_set_style_bg_color(stop_btn, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_bg_color(stop_btn, lv_color_hex(0xd63d56), LV_STATE_PRESSED);
    lv_obj_set_style_bg_color(stop_btn, lv_color_hex(0xb83549), LV_STATE_DISABLED);
    lv_obj_set_style_radius(stop_btn, 15, 0);
    lv_obj_set_style_shadow_width(stop_btn, 10, 0);
    lv_obj_set_style_shadow_color(stop_btn, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_shadow_opa(stop_btn, LV_OPA_40, 0);
    
    lv_obj_t *stop_label = lv_label_create(stop_btn);
    lv_label_set_text(stop_label, LV_SYMBOL_STOP " Stop");
    lv_obj_set_style_text_font(stop_label, font, 0);
    lv_obj_set_style_text_color(stop_label, lv_color_hex(0xffffff), 0);
    lv_obj_center(stop_label);
    lv_obj_add_event_cb(stop_btn, stop_btn_event_cb, LV_EVENT_CLICKED, NULL);
}

/**
 * @brief  LVGL主界�?- 包含两个按钮进入子界�?
 * @param  �?
 * @return �?
 */
static void lv_home_screen(void)
{
    /* 清除当前屏幕的所有对�?- 确保干净切换 */
    lv_obj_clean(lv_scr_act());
    
    lv_obj_t *scr = lv_scr_act();
    const lv_font_t *title_font = &lv_font_montserrat_22;
    const lv_font_t *btn_font = &lv_font_montserrat_20;
    
    /* 创建渐变背景容器 */
    lv_obj_t *bg_container = lv_obj_create(scr);
    lv_obj_set_size(bg_container, LV_HOR_RES, LV_VER_RES);
    lv_obj_align(bg_container, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(bg_container, lv_color_hex(0x111827), 0);
    lv_obj_set_style_border_width(bg_container, 0, 0);
    lv_obj_set_style_radius(bg_container, 0, 0);
    
    /* 创建装饰性顶部条 */
    lv_obj_t *top_bar = lv_obj_create(scr);
    lv_obj_set_size(top_bar, LV_HOR_RES, 74);
    lv_obj_align(top_bar, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(top_bar, lv_color_hex(0x1f2937), 0);
    lv_obj_set_style_border_width(top_bar, 0, 0);
    lv_obj_set_style_radius(top_bar, 0, 0);
    
    /* 顶部装饰�?*/
    lv_obj_t *accent_line = lv_obj_create(scr);
    lv_obj_set_size(accent_line, LV_HOR_RES, 3);
    lv_obj_align(accent_line, LV_ALIGN_TOP_MID, 0, 74);
    lv_obj_set_style_bg_color(accent_line, lv_color_hex(0x22c55e), 0);
    lv_obj_set_style_border_width(accent_line, 0, 0);
    lv_obj_set_style_radius(accent_line, 0, 0);
    
    /* 创建标题 - 带阴影效�?*/
    lv_obj_t *title_label = lv_label_create(scr);
    lv_label_set_text(title_label, "Smart Medical Care Robot");
    lv_obj_set_style_text_font(title_label, title_font, 0);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xf9fafb), 0);
    lv_obj_align(title_label, LV_ALIGN_TOP_MID, 0, 12);
    lv_obj_set_style_text_opa(title_label, LV_OPA_100, 0);
    
    /* 创建医嘱提醒卡片 */
    lv_obj_t *medical_card = lv_obj_create(scr);
    lv_obj_set_size(medical_card, 300, 74);
    lv_obj_align(medical_card, LV_ALIGN_TOP_MID, 0, 120);
    lv_obj_set_style_bg_color(medical_card, lv_color_hex(0x1f2937), 0);
    lv_obj_set_style_bg_color(medical_card, lv_color_hex(0x263244), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(medical_card, LV_OPA_100, 0);
    lv_obj_set_style_border_width(medical_card, 1, 0);
    lv_obj_set_style_border_color(medical_card, lv_color_hex(0x374151), 0);
    lv_obj_set_style_radius(medical_card, 8, 0);
    lv_obj_set_style_shadow_width(medical_card, 0, 0);
    lv_obj_set_style_shadow_opa(medical_card, LV_OPA_0, 0);
    lv_obj_set_style_pad_all(medical_card, 12, 0);
    lv_obj_clear_flag(medical_card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *medical_icon = lv_label_create(medical_card);
    lv_label_set_text(medical_icon, LV_SYMBOL_BELL);
    lv_obj_set_style_text_font(medical_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(medical_icon, lv_color_hex(0xa78bfa), 0);
    lv_obj_align(medical_icon, LV_ALIGN_LEFT_MID, 8, 0);

    lv_obj_t *medical_title = lv_label_create(medical_card);
    lv_label_set_text(medical_title, "Medical Reminder");
    lv_obj_set_style_text_font(medical_title, btn_font, 0);
    lv_obj_set_style_text_color(medical_title, lv_color_hex(0xf9fafb), 0);
    lv_obj_align(medical_title, LV_ALIGN_LEFT_MID, 58, -12);

    lv_obj_t *medical_desc = lv_label_create(medical_card);
    lv_label_set_text(medical_desc, "Voice record and reminders");
    lv_obj_set_style_text_font(medical_desc, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(medical_desc, lv_color_hex(0x9ca3af), 0);
    lv_obj_align(medical_desc, LV_ALIGN_LEFT_MID, 58, 14);

    lv_obj_t *medical_arrow = lv_label_create(medical_card);
    lv_label_set_text(medical_arrow, LV_SYMBOL_RIGHT);
    lv_obj_set_style_text_font(medical_arrow, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(medical_arrow, lv_color_hex(0xa78bfa), 0);
    lv_obj_align(medical_arrow, LV_ALIGN_RIGHT_MID, -8, 0);

    lv_obj_add_flag(medical_card, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(medical_card, medical_btn_home_event_cb, LV_EVENT_CLICKED, NULL);
    
    /* 创建点滴状态卡片 */
    lv_obj_t *drip_card = lv_obj_create(scr);
    lv_obj_set_size(drip_card, 300, 74);
    lv_obj_align(drip_card, LV_ALIGN_TOP_MID, 0, 200);
    lv_obj_set_style_bg_color(drip_card, lv_color_hex(0x1f2937), 0);
    lv_obj_set_style_bg_color(drip_card, lv_color_hex(0x263244), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(drip_card, LV_OPA_100, 0);
    lv_obj_set_style_border_width(drip_card, 1, 0);
    lv_obj_set_style_border_color(drip_card, lv_color_hex(0x374151), 0);
    lv_obj_set_style_radius(drip_card, 8, 0);
    lv_obj_set_style_shadow_width(drip_card, 0, 0);
    lv_obj_set_style_shadow_opa(drip_card, LV_OPA_0, 0);
    lv_obj_set_style_pad_all(drip_card, 12, 0);
    lv_obj_clear_flag(drip_card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *drip_icon = lv_label_create(drip_card);
    lv_label_set_text(drip_icon, LV_SYMBOL_TINT);
    lv_obj_set_style_text_font(drip_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(drip_icon, lv_color_hex(0x3b82f6), 0);
    lv_obj_align(drip_icon, LV_ALIGN_LEFT_MID, 8, 0);

    lv_obj_t *drip_title = lv_label_create(drip_card);
    lv_label_set_text(drip_title, "IV Drip Status");
    lv_obj_set_style_text_font(drip_title, btn_font, 0);
    lv_obj_set_style_text_color(drip_title, lv_color_hex(0xf9fafb), 0);
    lv_obj_align(drip_title, LV_ALIGN_LEFT_MID, 58, -12);

    lv_obj_t *drip_desc = lv_label_create(drip_card);
    lv_label_set_text(drip_desc, "Real-time monitoring");
    lv_obj_set_style_text_font(drip_desc, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(drip_desc, lv_color_hex(0x9ca3af), 0);
    lv_obj_align(drip_desc, LV_ALIGN_LEFT_MID, 58, 14);

    lv_obj_t *drip_arrow = lv_label_create(drip_card);
    lv_label_set_text(drip_arrow, LV_SYMBOL_RIGHT);
    lv_obj_set_style_text_font(drip_arrow, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(drip_arrow, lv_color_hex(0x3b82f6), 0);
    lv_obj_align(drip_arrow, LV_ALIGN_RIGHT_MID, -8, 0);

    lv_obj_add_flag(drip_card, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(drip_card, drip_btn_home_event_cb, LV_EVENT_CLICKED, NULL);
    
    /* 显示Logo（支持连续点击进入开发者模式） */
    lv_logo_show(lv_scr_act(), 15, 15);
}




/**
 * @brief  小时输入框事件回调
 * @param  *e: 事件参数
 * @return 无
 */
static void hour_input_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *input = lv_event_get_target(e);

    if (code != LV_EVENT_READY && code != LV_EVENT_DEFOCUSED)
    {
        return;
    }

    const char *text = lv_textarea_get_text(input);

    if (text != NULL && strlen(text) > 0)
    {
        int hours = atoi(text);
        if (hours > 23) hours = 23;
        if (hours < 0) hours = 0;
        g_reminder_hours = hours;

        // 将限幅后的值写回输入框显示
        char buf[10];
        snprintf(buf, sizeof(buf), "%d", g_reminder_hours);
        lv_textarea_set_text(input, buf);

        // 发送到队列
        MedicalReminderData_t data;
        data.hours = g_reminder_hours;
        data.minutes = g_reminder_minutes;
        data.command = 1; // 设置提醒时间
        if (g_medical_reminder_queue != NULL)
        {
            xQueueSend(g_medical_reminder_queue, &data, pdMS_TO_TICKS(100));
            
        }
    }
}

/**
 * @brief  分钟输入框事件回调
 * @param  *e: 事件参数
 * @return 无
 */
static void minute_input_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *input = lv_event_get_target(e);

    if (code != LV_EVENT_READY && code != LV_EVENT_DEFOCUSED)
    {
        return;
    }

    const char *text = lv_textarea_get_text(input);

    if (text != NULL && strlen(text) > 0)
    {
        int minutes = atoi(text);
        if (minutes > 59) minutes = 59;
        if (minutes < 0) minutes = 0;
        g_reminder_minutes = minutes;

        // 将限幅后的值写回输入框显示
        char buf[10];
        snprintf(buf, sizeof(buf), "%d", g_reminder_minutes);
        lv_textarea_set_text(input, buf);

        // 发送到队列
        MedicalReminderData_t data;
        data.hours = g_reminder_hours;
        data.minutes = g_reminder_minutes;
        data.command = 1; // 设置提醒时间
        if (g_medical_reminder_queue != NULL)
        {
            xQueueSend(g_medical_reminder_queue, &data, pdMS_TO_TICKS(100));
            
        }
    }
}

/**
 * @brief  启动录音按钮事件回调
 * @param  *e: 事件参数
 * @return 无
 */
static void start_record_btn_event_cb(lv_event_t *e)
{
    // 更新界面状态
    if (g_medical_status_label != NULL)
    {
        lv_label_set_text(g_medical_status_label, "* Recording started");
    }

    // 发送到队列（只发命令，不执行硬件操作）
    MedicalReminderData_t data;
    data.hours = 0;
    data.minutes = 0;
    data.command = 2; // 启动录音
    
    if (g_medical_reminder_queue != NULL)
        {
            
            xQueueSend(g_medical_reminder_queue, &data, pdMS_TO_TICKS(100));
        }
}

/**
 * @brief  停止录音按钮事件回调
 * @param  *e: 事件参数
 * @return 无
 */
static void stop_record_btn_event_cb(lv_event_t *e)
{
    // 更新界面状态
    if (g_medical_status_label != NULL)
    {
        lv_label_set_text(g_medical_status_label, "* Recording stopped");
    }

    // 发送到队列（只发命令，不执行硬件操作）
    MedicalReminderData_t data;
    data.hours = 0;
    data.minutes = 0;
    data.command = 3; // 停止录音
    if (g_medical_reminder_queue != NULL)
    {
        xQueueSend(g_medical_reminder_queue, &data, pdMS_TO_TICKS(100));
    }
}

/**
 * @brief  清零按钮事件回调
 * @param  *e: 事件参数
 * @return 无
 */
static void reset_btn_event_cb(lv_event_t *e)
{
    /* 清空队列 */
    if (g_medical_reminder_queue != NULL)
    {
        xQueueReset(g_medical_reminder_queue);
    }
    
    /* 重置全局变量 */
    g_reminder_hours = 0;
    g_reminder_minutes = 0;
    
    /* 更新界面显示 */
    if (g_hour_input != NULL)
    {
        lv_textarea_set_text(g_hour_input, "0");
    }
    if (g_minute_input != NULL)
    {
        lv_textarea_set_text(g_minute_input, "0");
    }
    if (g_medical_status_label != NULL)
    {
        lv_label_set_text(g_medical_status_label, "Ready");
    }
}

/**
 * @brief  Medical Reminder 数据定时器回调函数
 * @param  timer: LVGL定时器对象
 * @return 无
 */
/**
 * @brief  点滴数据更新定时器回调函数
 * @detail 定期从全局变量读取点滴状态和滴速，并更新界面显示
 * @param  timer: LVGL定时器对象
 * @return 无
 */
static void drip_data_timer_cb(lv_timer_t *timer)
{
    char rate_str[20];
    
    if (g_drip_status_label == NULL || g_drip_rate_label == NULL)
    {
        if (g_drip_timer != NULL)
        {
            lv_timer_del(g_drip_timer);
            g_drip_timer = NULL;
        }
        return;
    }

    /* 根据状态值转换为状态字符串 */
    switch (g_drip_status)
    {
        case DROP_NONE:
            lv_label_set_text(g_drip_status_label, "None");
            lv_obj_set_style_text_color(g_drip_status_label, lv_color_hex(0x94a3b8), 0);
            break;
        case DROP_SLOW:
            lv_label_set_text(g_drip_status_label, "Slow");
            lv_obj_set_style_text_color(g_drip_status_label, lv_color_hex(0x3b82f6), 0);
            break;
        case DROP_NORMAL:
            lv_label_set_text(g_drip_status_label, "Normal");
            lv_obj_set_style_text_color(g_drip_status_label, lv_color_hex(0x22c55e), 0);
            break;
        case DROP_FAST:
            lv_label_set_text(g_drip_status_label, "Fast");
            lv_obj_set_style_text_color(g_drip_status_label, lv_color_hex(0xef4444), 0);
            break;
        default:
            lv_label_set_text(g_drip_status_label, "Unknown");
            lv_obj_set_style_text_color(g_drip_status_label, lv_color_hex(0x94a3b8), 0);
            break;
    }

    /* 更新滴速显示 */
    sprintf(rate_str, "%d", g_drip_rate);
    lv_label_set_text(g_drip_rate_label, rate_str);
}

static void medical_data_timer_cb(lv_timer_t *timer)
{
    if (g_medical_status_label == NULL)
    {
        if (g_medical_timer != NULL)
        {
            lv_timer_del(g_medical_timer);
            g_medical_timer = NULL;
        }
        return;
    }
}


/**
 * @brief  Medical Reminder 界面
 * @param  无
 * @return 无
 */
void lv_medical_reminder(void)
{
    /* 清除当前屏幕的所有对象 - 确保干净切换 */
    lv_obj_clean(lv_scr_act());

    lv_obj_t *scr = lv_scr_act();
    const lv_font_t *font = &lv_font_montserrat_16;

    /* 创建深色背景 */
    lv_obj_t *bg = lv_obj_create(scr);
    lv_obj_set_size(bg, LV_HOR_RES, LV_VER_RES);
    lv_obj_align(bg, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(bg, lv_color_hex(0x0a0e27), 0);
    lv_obj_set_style_border_width(bg, 0, 0);
    lv_obj_set_style_radius(bg, 0, 0);

    /* 创建顶部标题栏 */
    lv_obj_t *header = lv_obj_create(scr);
    lv_obj_set_size(header, LV_HOR_RES, 70);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_bg_opa(header, 240, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_radius(header, 0, 0);
    lv_obj_set_style_shadow_width(header, 12, 0);
    lv_obj_set_style_shadow_color(header, lv_color_hex(0x0f3460), 0);
    lv_obj_set_style_shadow_opa(header, 150, 0);

    /* 返回按钮 */
    lv_obj_t *back_btn = lv_btn_create(header);
    lv_obj_set_size(back_btn, 50, 50);
    lv_obj_align(back_btn, LV_ALIGN_LEFT_MID, 15, 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x3db892), LV_STATE_PRESSED);
    lv_obj_set_style_radius(back_btn, 25, 0);
    lv_obj_set_style_shadow_width(back_btn, 8, 0);
    lv_obj_set_style_shadow_color(back_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_shadow_opa(back_btn, LV_OPA_50, 0);

    lv_obj_t *back_icon = lv_label_create(back_btn);
    lv_label_set_text(back_icon, LV_SYMBOL_LEFT);
    lv_obj_set_style_text_font(back_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(back_icon, lv_color_hex(0xffffff), 0);
    lv_obj_center(back_icon);

    lv_obj_add_event_cb(back_btn, back_to_home_event_cb, LV_EVENT_CLICKED, NULL);

    /* 标题 */
    lv_obj_t *title_label = lv_label_create(header);
    lv_label_set_text(title_label, "Medical Reminder");
    lv_obj_set_style_text_font(title_label, &lv_font_montserrat_22, 0);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xffffff), 0);
    lv_obj_align(title_label, LV_ALIGN_CENTER, 0, 0);

    /* 状态容器 */
    lv_obj_t *status_container = lv_obj_create(scr);
    lv_obj_set_size(status_container, scr_act_width() - 30, 55);
    lv_obj_align(status_container, LV_ALIGN_TOP_MID, 0, 80);
    lv_obj_set_style_bg_color(status_container, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_border_width(status_container, 2, 0);
    lv_obj_set_style_border_color(status_container, lv_color_hex(0x0f3460), 0);
    lv_obj_set_style_radius(status_container, 12, 0);
    lv_obj_set_style_pad_all(status_container, 10, 0);
    lv_obj_set_style_shadow_width(status_container, 8, 0);
    lv_obj_set_style_shadow_color(status_container, lv_color_hex(0x000000), 0);
    lv_obj_set_style_shadow_opa(status_container, LV_OPA_30, 0);

    /* 状态指示灯 */
    lv_obj_t *status_led = lv_obj_create(status_container);
    lv_obj_set_size(status_led, 10, 10);
    lv_obj_align(status_led, LV_ALIGN_LEFT_MID, 10, 0);
    lv_obj_set_style_bg_color(status_led, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(status_led, 5, 0);
    lv_obj_set_style_border_width(status_led, 2, 0);
    lv_obj_set_style_border_color(status_led, lv_color_hex(0xffffff), 0);

    /* 状态标签 */
    g_medical_status_label = lv_label_create(status_container);
    lv_label_set_text(g_medical_status_label, "* Ready");
    lv_obj_align(g_medical_status_label, LV_ALIGN_LEFT_MID, 30, 0);
    lv_obj_set_style_text_font(g_medical_status_label, font, 0);
    lv_obj_set_style_text_color(g_medical_status_label, lv_color_hex(0x4ecca3), 0);

    /* 创建主控制面板容器 */
    lv_obj_t *main_panel = lv_obj_create(scr);
    lv_obj_set_width(main_panel, scr_act_width() - 30);
    lv_obj_set_height(main_panel, scr_act_height() - 180);
    lv_obj_align(main_panel, LV_ALIGN_TOP_MID, 0, 145);
    lv_obj_set_style_bg_color(main_panel, lv_color_hex(0x0d1117), 0);
    lv_obj_set_style_bg_opa(main_panel, LV_OPA_90, 0);
    lv_obj_set_style_border_width(main_panel, 2, 0);
    lv_obj_set_style_border_color(main_panel, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(main_panel, 15, 0);
    lv_obj_set_style_pad_all(main_panel, 20, 0);
    lv_obj_set_style_shadow_width(main_panel, 15, 0);
    lv_obj_set_style_shadow_color(main_panel, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_shadow_opa(main_panel, LV_OPA_20, 0);

    /* 录音控制卡片 */
    lv_obj_t *record_card = lv_obj_create(main_panel);
    lv_obj_set_size(record_card, lv_pct(95), 140);
    lv_obj_align(record_card, LV_ALIGN_TOP_MID, 0, 10);
    lv_obj_set_style_bg_color(record_card, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_border_width(record_card, 2, 0);
    lv_obj_set_style_border_color(record_card, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(record_card, 15, 0);
    lv_obj_set_style_pad_all(record_card, 15, 0);

    /* 录音控制标题 */
    lv_obj_t *record_title = lv_label_create(record_card);
    lv_label_set_text(record_title, "Voice Recording");
    lv_obj_align(record_title, LV_ALIGN_TOP_LEFT, 15, 10);
    lv_obj_set_style_text_font(record_title, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(record_title, lv_color_hex(0x4ecca3), 0);

    /* 启动录音按钮 */
    lv_obj_t *start_record_btn = lv_btn_create(record_card);
    lv_obj_set_size(start_record_btn, lv_pct(45), 50);
    lv_obj_align(start_record_btn, LV_ALIGN_BOTTOM_LEFT, 10, -10);
    lv_obj_set_style_bg_color(start_record_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_bg_color(start_record_btn, lv_color_hex(0x3db892), LV_STATE_PRESSED);
    lv_obj_set_style_radius(start_record_btn, 12, 0);
    lv_obj_set_style_shadow_width(start_record_btn, 8, 0);
    lv_obj_set_style_shadow_color(start_record_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_shadow_opa(start_record_btn, LV_OPA_40, 0);

    lv_obj_t *start_record_label = lv_label_create(start_record_btn);
    lv_label_set_text(start_record_label, LV_SYMBOL_VOLUME_MAX " Start Record");
    lv_obj_set_style_text_font(start_record_label, font, 0);
    lv_obj_set_style_text_color(start_record_label, lv_color_hex(0xffffff), 0);
    lv_obj_center(start_record_label);
    lv_obj_add_event_cb(start_record_btn, start_record_btn_event_cb, LV_EVENT_CLICKED, NULL);

    /* 停止录音按钮 */
    lv_obj_t *stop_record_btn = lv_btn_create(record_card);
    lv_obj_set_size(stop_record_btn, lv_pct(45), 50);
    lv_obj_align(stop_record_btn, LV_ALIGN_BOTTOM_RIGHT, -10, -10);
    lv_obj_set_style_bg_color(stop_record_btn, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_bg_color(stop_record_btn, lv_color_hex(0xd63d56), LV_STATE_PRESSED);
    lv_obj_set_style_radius(stop_record_btn, 12, 0);
    lv_obj_set_style_shadow_width(stop_record_btn, 8, 0);
    lv_obj_set_style_shadow_color(stop_record_btn, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_shadow_opa(stop_record_btn, LV_OPA_40, 0);

    lv_obj_t *stop_record_label = lv_label_create(stop_record_btn);
    lv_label_set_text(stop_record_label, LV_SYMBOL_STOP " Stop Record");
    lv_obj_set_style_text_font(stop_record_label, font, 0);
    lv_obj_set_style_text_color(stop_record_label, lv_color_hex(0xffffff), 0);
    lv_obj_center(stop_record_label);
    lv_obj_add_event_cb(stop_record_btn, stop_record_btn_event_cb, LV_EVENT_CLICKED, NULL);

    /* 提醒时间设置卡片 */
    lv_obj_t *reminder_card = lv_obj_create(main_panel);
    lv_obj_set_size(reminder_card, lv_pct(95), 180);
    lv_obj_align(reminder_card, LV_ALIGN_TOP_MID, 0, 170);
    lv_obj_set_style_bg_color(reminder_card, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_border_width(reminder_card, 2, 0);
    lv_obj_set_style_border_color(reminder_card, lv_color_hex(0xff9800), 0);
    lv_obj_set_style_radius(reminder_card, 15, 0);
    lv_obj_set_style_pad_all(reminder_card, 15, 0);

    /* 提醒时间标题 */
    lv_obj_t *reminder_title = lv_label_create(reminder_card);
    lv_label_set_text(reminder_title, "Reminder Time");
    lv_obj_align(reminder_title, LV_ALIGN_TOP_LEFT, 15, 10);
    lv_obj_set_style_text_font(reminder_title, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(reminder_title, lv_color_hex(0xff9800), 0);

    /* 小时输入框 */
    lv_obj_t *hour_label = lv_label_create(reminder_card);
    lv_label_set_text(hour_label, "Hours:");
    lv_obj_align(hour_label, LV_ALIGN_LEFT_MID, 15, -5);
    lv_obj_set_style_text_font(hour_label, font, 0);
    lv_obj_set_style_text_color(hour_label, lv_color_hex(0xffffff), 0);

    g_hour_input = lv_textarea_create(reminder_card);
    char hour_buf[10];
    snprintf(hour_buf, sizeof(hour_buf), "%d", g_reminder_hours);
    lv_textarea_set_text(g_hour_input, hour_buf);
    lv_textarea_set_accepted_chars(g_hour_input, "0123456789");
    lv_textarea_set_one_line(g_hour_input, true);
    lv_textarea_set_placeholder_text(g_hour_input, "0-23");
    lv_obj_set_width(g_hour_input, 90);
    lv_obj_set_height(g_hour_input, 50);
    lv_obj_align(g_hour_input, LV_ALIGN_LEFT_MID, 85, -5);
    lv_obj_set_style_text_font(g_hour_input, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(g_hour_input, lv_color_hex(0xffffff), 0);
    lv_obj_set_style_bg_color(g_hour_input, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_border_width(g_hour_input, 2, 0);
    lv_obj_set_style_border_color(g_hour_input, lv_color_hex(0xff9800), 0);
    lv_obj_set_style_radius(g_hour_input, 10, 0);
    lv_obj_set_style_pad_ver(g_hour_input, 8, 0);
    lv_obj_set_style_pad_hor(g_hour_input, 10, 0);
    lv_obj_add_event_cb(g_hour_input, hour_input_event_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(g_hour_input, hour_input_event_cb, LV_EVENT_DEFOCUSED, NULL);
    lv_obj_add_event_cb(g_hour_input, medical_textarea_event_cb, LV_EVENT_FOCUSED, NULL);
    lv_obj_add_event_cb(g_hour_input, medical_textarea_event_cb, LV_EVENT_DEFOCUSED, NULL);

    /* 分钟输入框 */
    lv_obj_t *minute_label = lv_label_create(reminder_card);
    lv_label_set_text(minute_label, "Minutes:");
    lv_obj_align(minute_label, LV_ALIGN_LEFT_MID, 195, -5);
    lv_obj_set_style_text_font(minute_label, font, 0);
    lv_obj_set_style_text_color(minute_label, lv_color_hex(0xffffff), 0);

    g_minute_input = lv_textarea_create(reminder_card);
    char minute_buf[10];
    snprintf(minute_buf, sizeof(minute_buf), "%d", g_reminder_minutes);
    lv_textarea_set_text(g_minute_input, minute_buf);
    lv_textarea_set_accepted_chars(g_minute_input, "0123456789");
    lv_textarea_set_one_line(g_minute_input, true);
    lv_textarea_set_placeholder_text(g_minute_input, "0-59");
    lv_obj_set_width(g_minute_input, 90);
    lv_obj_set_height(g_minute_input, 50);
    lv_obj_align(g_minute_input, LV_ALIGN_LEFT_MID, 275, -5);
    lv_obj_set_style_text_font(g_minute_input, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(g_minute_input, lv_color_hex(0xffffff), 0);
    lv_obj_set_style_bg_color(g_minute_input, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_border_width(g_minute_input, 2, 0);
    lv_obj_set_style_border_color(g_minute_input, lv_color_hex(0xff9800), 0);
    lv_obj_set_style_radius(g_minute_input, 10, 0);
    lv_obj_set_style_pad_ver(g_minute_input, 8, 0);
    lv_obj_set_style_pad_hor(g_minute_input, 10, 0);
    lv_obj_add_event_cb(g_minute_input, minute_input_event_cb, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(g_minute_input, minute_input_event_cb, LV_EVENT_DEFOCUSED, NULL);
    lv_obj_add_event_cb(g_minute_input, medical_textarea_event_cb, LV_EVENT_FOCUSED, NULL);
    lv_obj_add_event_cb(g_minute_input, medical_textarea_event_cb, LV_EVENT_DEFOCUSED, NULL);

    /* 清零按钮 */
    lv_obj_t *reset_btn = lv_btn_create(main_panel);
    lv_obj_set_size(reset_btn, 150, 50);
    lv_obj_align(reset_btn, LV_ALIGN_TOP_MID, 0, 360);
    lv_obj_set_style_bg_color(reset_btn, lv_color_hex(0xff9800), 0);
    lv_obj_set_style_border_width(reset_btn, 2, 0);
    lv_obj_set_style_border_color(reset_btn, lv_color_hex(0xff5722), 0);
    lv_obj_set_style_radius(reset_btn, 10, 0);
    lv_obj_add_event_cb(reset_btn, reset_btn_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *reset_label = lv_label_create(reset_btn);
    lv_label_set_text(reset_label, LV_SYMBOL_REFRESH " Reset");
    lv_obj_set_style_text_font(reset_label, font, 0);
    lv_obj_set_style_text_color(reset_label, lv_color_hex(0xffffff), 0);
    lv_obj_center(reset_label);

    /* 创建医疗提醒独立键盘 */
    g_medical_kb = lv_keyboard_create(lv_scr_act());
    lv_obj_add_flag(g_medical_kb, LV_OBJ_FLAG_HIDDEN);
    lv_keyboard_set_mode(g_medical_kb, LV_KEYBOARD_MODE_NUMBER);
    lv_obj_add_event_cb(g_medical_kb, medical_keyboard_event_cb, LV_EVENT_ALL, NULL);

    /* 创建定时器定期更新数据 */
    if (g_medical_timer == NULL)
    {
        g_medical_timer = lv_timer_create(medical_data_timer_cb, 1000, NULL);
    }
}

/**
 * @brief  点滴状态界面
 * @detail 显示点滴状态监控界面，只有一个返回按钮
 * @param  无
 * @return 无
 */
void lv_drip_status(void)
{
    lv_obj_clean(lv_scr_act());

    lv_obj_t *scr = lv_scr_act();

    lv_obj_t *bg = lv_obj_create(scr);
    lv_obj_set_size(bg, LV_HOR_RES, LV_VER_RES);
    lv_obj_align(bg, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(bg, lv_color_hex(0x0a0e27), 0);
    lv_obj_set_style_border_width(bg, 0, 0);
    lv_obj_set_style_radius(bg, 0, 0);

    lv_obj_t *header = lv_obj_create(scr);
    lv_obj_set_size(header, LV_HOR_RES, 70);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_bg_opa(header, 240, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_radius(header, 0, 0);
    lv_obj_set_style_shadow_width(header, 12, 0);
    lv_obj_set_style_shadow_color(header, lv_color_hex(0x0f3460), 0);
    lv_obj_set_style_shadow_opa(header, 150, 0);

    lv_obj_t *back_btn = lv_btn_create(header);
    lv_obj_set_size(back_btn, 50, 50);
    lv_obj_align(back_btn, LV_ALIGN_LEFT_MID, 15, 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x3b82f6), 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x2563eb), LV_STATE_PRESSED);
    lv_obj_set_style_radius(back_btn, 25, 0);
    lv_obj_set_style_shadow_width(back_btn, 8, 0);
    lv_obj_set_style_shadow_color(back_btn, lv_color_hex(0x3b82f6), 0);
    lv_obj_set_style_shadow_opa(back_btn, LV_OPA_50, 0);

    lv_obj_t *back_icon = lv_label_create(back_btn);
    lv_label_set_text(back_icon, LV_SYMBOL_LEFT);
    lv_obj_set_style_text_font(back_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(back_icon, lv_color_hex(0xffffff), 0);
    lv_obj_center(back_icon);

    lv_obj_add_event_cb(back_btn, back_to_home_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *title_label = lv_label_create(header);
    lv_label_set_text(title_label, "Drip Status");
    lv_obj_set_style_text_font(title_label, &lv_font_montserrat_22, 0);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xffffff), 0);
    lv_obj_align(title_label, LV_ALIGN_CENTER, 0, 0);

    /* 创建状态显示卡片 */
    lv_obj_t *status_card = lv_obj_create(scr);
    lv_obj_set_size(status_card, LV_HOR_RES - 40, 120);
    lv_obj_align(status_card, LV_ALIGN_TOP_MID, 0, 100);
    lv_obj_set_style_bg_color(status_card, lv_color_hex(0x1e3a5f), 0);
    lv_obj_set_style_border_width(status_card, 2, 0);
    lv_obj_set_style_border_color(status_card, lv_color_hex(0x3b82f6), 0);
    lv_obj_set_style_radius(status_card, 15, 0);
    lv_obj_set_style_shadow_width(status_card, 10, 0);
    lv_obj_set_style_shadow_color(status_card, lv_color_hex(0x3b82f6), 0);
    lv_obj_set_style_shadow_opa(status_card, LV_OPA_30, 0);

    lv_obj_t *status_title = lv_label_create(status_card);
    lv_label_set_text(status_title, "Status");
    lv_obj_set_style_text_font(status_title, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(status_title, lv_color_hex(0x94a3b8), 0);
    lv_obj_align(status_title, LV_ALIGN_TOP_LEFT, 20, 15);

    g_drip_status_label = lv_label_create(status_card);
    lv_label_set_text(g_drip_status_label, "None");
    lv_obj_set_style_text_font(g_drip_status_label, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(g_drip_status_label, lv_color_hex(0xffffff), 0);
    lv_obj_align(g_drip_status_label, LV_ALIGN_BOTTOM_LEFT, 20, -15);

    /* 创建滴速显示卡片 */
    lv_obj_t *rate_card = lv_obj_create(scr);
    lv_obj_set_size(rate_card, LV_HOR_RES - 40, 120);
    lv_obj_align(rate_card, LV_ALIGN_TOP_MID, 0, 240);
    lv_obj_set_style_bg_color(rate_card, lv_color_hex(0x1e3a5f), 0);
    lv_obj_set_style_border_width(rate_card, 2, 0);
    lv_obj_set_style_border_color(rate_card, lv_color_hex(0x22c55e), 0);
    lv_obj_set_style_radius(rate_card, 15, 0);
    lv_obj_set_style_shadow_width(rate_card, 10, 0);
    lv_obj_set_style_shadow_color(rate_card, lv_color_hex(0x22c55e), 0);
    lv_obj_set_style_shadow_opa(rate_card, LV_OPA_30, 0);

    lv_obj_t *rate_title = lv_label_create(rate_card);
    lv_label_set_text(rate_title, "Rate (drops/min)");
    lv_obj_set_style_text_font(rate_title, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(rate_title, lv_color_hex(0x94a3b8), 0);
    lv_obj_align(rate_title, LV_ALIGN_TOP_LEFT, 20, 15);

    g_drip_rate_label = lv_label_create(rate_card);
    lv_label_set_text(g_drip_rate_label, "0");
    lv_obj_set_style_text_font(g_drip_rate_label, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(g_drip_rate_label, lv_color_hex(0xffffff), 0);
    lv_obj_align(g_drip_rate_label, LV_ALIGN_BOTTOM_LEFT, 20, -15);

    /* 创建定时器定期更新数据 */
    if (g_drip_timer == NULL)
    {
        g_drip_timer = lv_timer_create(drip_data_timer_cb, 100, NULL);
    }
}


/* 紧急报警界面全局变量 */
lv_obj_t *emergency_alarm_scr = NULL;

/* 数据类型定义 */
#define DATA_TYPE_VOICE_TRIGGER    0
#define DATA_TYPE_EMERGENCY_ALARM  1

/* 队列数据结构体 */
typedef struct {
    uint8_t type;  // 数据类型
    uint8_t data;  // 数据内容
} QueueData_t;

/* 声明外部队列 */
extern QueueHandle_t g_voice_trigger_queue;

/* 紧急报警按钮回调函数 */
static void emergency_alarm_btn_event_cb(lv_event_t *e)
{
    QueueData_t queue_data;
    queue_data.type = DATA_TYPE_EMERGENCY_ALARM;
    queue_data.data = 1;
    
    if (g_voice_trigger_queue != NULL)
    {
        xQueueSend(g_voice_trigger_queue, &queue_data, pdMS_TO_TICKS(100));
    }
}

/* 创建紧急报警界面 */
void lv_emergency_alarm_screen(void)
{
    /* 创建紧急报警界面 */
    emergency_alarm_scr = lv_obj_create(NULL);
    
    /* 设置背景颜色为深色 */
    lv_obj_set_style_bg_color(emergency_alarm_scr, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_bg_opa(emergency_alarm_scr, LV_OPA_COVER, 0);
    
    /* 创建紧急报警按钮 - 红色大按钮 */
    lv_obj_t *emergency_btn = lv_btn_create(emergency_alarm_scr);
    lv_obj_set_size(emergency_btn, lv_pct(80), lv_pct(40));
    lv_obj_align(emergency_btn, LV_ALIGN_CENTER, 0, 0);
    
    /* 设置按钮样式 - 红色背景 */
    lv_obj_set_style_bg_color(emergency_btn, lv_color_hex(0xff2d55), 0);
    lv_obj_set_style_bg_color(emergency_btn, lv_color_hex(0xcc1a42), LV_STATE_PRESSED);
    lv_obj_set_style_radius(emergency_btn, 16, 0);
    lv_obj_set_style_shadow_width(emergency_btn, 10, 0);
    lv_obj_set_style_shadow_color(emergency_btn, lv_color_hex(0xff2d55), 0);
    lv_obj_set_style_shadow_opa(emergency_btn, LV_OPA_50, 0);
    
    /* 创建按钮上的标签 */
    lv_obj_t *btn_label = lv_label_create(emergency_btn);
    lv_label_set_text(btn_label, "EMERGENCY");
    lv_obj_center(btn_label);
    lv_obj_set_style_text_font(btn_label, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(btn_label, lv_color_hex(0xffffff), 0);
    
    /* 绑定回调函数 */
    lv_obj_add_event_cb(emergency_btn, emergency_alarm_btn_event_cb, LV_EVENT_CLICKED, NULL);
}
/**
 * @brief  LVGL演示
 * @param  无
 * @return 无
 */
void lv_mainstart(void)
{
    robot_start_logo_show();
    lv_home_screen();  /* 显示主界面 */
    lv_emergency_alarm_screen();  /* 预创建紧急报警界面 */
}

/**
 * @brief  UART4数据定时器回调函�?- 定期从队列接收数据并更新显示
 * @param  timer: LVGL定时器对�?
 * @return �?
 */
static void uart_data_timer_cb(lv_timer_t *timer)
{
    /* 安全检�?如果UI对象已被销�?则删除定时器 */
    if (g_uart_data_label == NULL || g_uart_status_label == NULL)
    {
        if (g_uart_timer != NULL)
        {
            lv_timer_del(g_uart_timer);
            g_uart_timer = NULL;
        }
        return;
    }

    Uart4Data_t uart_data;

    /* 非阻塞方式从显示队列接收数据 */
    if (xQueueReceive(g_uart4_display_queue, &uart_data, 0) == pdTRUE)
    {
        /* 使用静态变量保存显示状�?*/
        static char display_buf[512];
        static int msg_count = 0;

        /* 追加新数据到显示缓冲�?*/
        char new_msg[300];
        snprintf(new_msg, sizeof(new_msg), "[%d] RX(%d): %s\n",
                 msg_count, uart_data.length, uart_data.data);
        msg_count++;

        /* 如果缓冲区太�?清空重新开�?*/
        if (strlen(display_buf) + strlen(new_msg) > 400)
        {
            strncpy(display_buf, new_msg, sizeof(display_buf) - 1);
            display_buf[sizeof(display_buf) - 1] = '\0';
        }
        else
        {
            strcat(display_buf, new_msg);
        }

        /* 更新数据显示 */
        if (g_uart_data_label != NULL)
        {
            lv_label_set_text(g_uart_data_label, display_buf);
        }

        /* 更新状�?*/
        if (g_uart_status_label != NULL)
        {
            char status_buf[50];
            snprintf(status_buf, sizeof(status_buf), "* Received %d msgs", msg_count);
            lv_label_set_text(g_uart_status_label, status_buf);
        }

        /* 滚动到底部显示最新数�?*/
        if (g_uart_data_label != NULL)
        {
            lv_obj_scroll_to_view(g_uart_data_label, LV_ANIM_ON);
        }
    }
}

/**
 * @brief  JY61P数据定时器回调函�?- 定期从队列接收数据并更新显示
 * @param  timer: LVGL定时器对�?
 * @return �?
 */
static void imu_data_timer_cb(lv_timer_t *timer)
{
    /* 安全检�?如果UI对象已被销�?则删除定时器 */
    if (g_imu_yaw_label == NULL || g_imu_status_label == NULL)
    {
        if (g_imu_timer != NULL)
        {
            lv_timer_del(g_imu_timer);
            g_imu_timer = NULL;
        }
        return;
    }

    IMUDisplayData_t imu_data;

    if (lvgl_demo_get_latest_imu(&imu_data) != 0)
    {
        char buffer[64];

        /* 更新Yaw角度显示 */
        if (g_imu_yaw_label != NULL)
        {
            snprintf(buffer, sizeof(buffer), "Yaw: %.2f°", imu_data.yaw);
            lv_label_set_text(g_imu_yaw_label, buffer);
        }

        /* 更新Pitch角度显示 */
        if (g_imu_pitch_label != NULL)
        {
            snprintf(buffer, sizeof(buffer), "Pitch: %.2f°", imu_data.pitch);
            lv_label_set_text(g_imu_pitch_label, buffer);
        }

        /* 更新Roll角度显示 */
        if (g_imu_roll_label != NULL)
        {
            snprintf(buffer, sizeof(buffer), "Roll: %.2f°", imu_data.roll);
            lv_label_set_text(g_imu_roll_label, buffer);
        }

        /* 更新温度显示 */
        if (g_imu_temp_label != NULL)
        {
            snprintf(buffer, sizeof(buffer), "Temp: %.1f°C", imu_data.temperature);
            lv_label_set_text(g_imu_temp_label, buffer);
        }

        /* 更新状�?*/
        if (g_imu_status_label != NULL)
        {
            snprintf(buffer, sizeof(buffer), "* Data received at %lu ms", imu_data.timestamp);
            lv_label_set_text(g_imu_status_label, buffer);
        }
    }
    else
    {
        /* 没有新数据时显示等待状�?*/
        if (g_imu_status_label != NULL)
        {
            lv_label_set_text(g_imu_status_label, "* Waiting for sensor data...");
        }
    }
}

/**
 * @brief  JY61P数据显示界面
 * @detail 显示JY61P的陀螺仪和加速度计数�?
 * @param  �?
 * @return �?
 */
void lv_imu_display(void)
{
    /* 清除当前屏幕的所有对�?- 确保干净切换 */
    lv_obj_clean(lv_scr_act());

    lv_obj_t *scr = lv_scr_act();
    const lv_font_t *font = &lv_font_montserrat_16;

    /* 创建深色背景 */
    lv_obj_t *bg = lv_obj_create(scr);
    lv_obj_set_size(bg, LV_HOR_RES, LV_VER_RES);
    lv_obj_align(bg, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(bg, lv_color_hex(0x0a0e27), 0);
    lv_obj_set_style_border_width(bg, 0, 0);
    lv_obj_set_style_radius(bg, 0, 0);

    /* 创建顶部标题�?*/
    lv_obj_t *header = lv_obj_create(scr);
    lv_obj_set_size(header, LV_HOR_RES, 70);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_bg_opa(header, 240, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_radius(header, 0, 0);
    lv_obj_set_style_shadow_width(header, 12, 0);
    lv_obj_set_style_shadow_color(header, lv_color_hex(0x0f3460), 0);
    lv_obj_set_style_shadow_opa(header, 150, 0);

    /* 返回按钮 */
    lv_obj_t *back_btn = lv_btn_create(header);
    lv_obj_set_size(back_btn, 50, 50);
    lv_obj_align(back_btn, LV_ALIGN_LEFT_MID, 15, 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x3db892), LV_STATE_PRESSED);
    lv_obj_set_style_radius(back_btn, 25, 0);
    lv_obj_set_style_shadow_width(back_btn, 8, 0);
    lv_obj_set_style_shadow_color(back_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_shadow_opa(back_btn, LV_OPA_50, 0);

    lv_obj_t *back_icon = lv_label_create(back_btn);
    lv_label_set_text(back_icon, LV_SYMBOL_LEFT);
    lv_obj_set_style_text_font(back_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(back_icon, lv_color_hex(0xffffff), 0);
    lv_obj_center(back_icon);

    lv_obj_add_event_cb(back_btn, back_to_home_event_cb, LV_EVENT_CLICKED, NULL);

    /* 标题 */
    lv_obj_t *title_label = lv_label_create(header);
    lv_label_set_text(title_label, "JY61P IMU");
    lv_obj_set_style_text_font(title_label, &lv_font_montserrat_22, 0);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xffffff), 0);
    lv_obj_align(title_label, LV_ALIGN_CENTER, 0, 0);

    /* 状态容�?*/
    lv_obj_t *status_container = lv_obj_create(scr);
    lv_obj_set_size(status_container, scr_act_width() - 30, 55);
    lv_obj_align(status_container, LV_ALIGN_TOP_MID, 0, 80);
    lv_obj_set_style_bg_color(status_container, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_border_width(status_container, 2, 0);
    lv_obj_set_style_border_color(status_container, lv_color_hex(0x0f3460), 0);
    lv_obj_set_style_radius(status_container, 12, 0);
    lv_obj_set_style_pad_all(status_container, 10, 0);
    lv_obj_set_style_shadow_width(status_container, 8, 0);
    lv_obj_set_style_shadow_color(status_container, lv_color_hex(0x000000), 0);
    lv_obj_set_style_shadow_opa(status_container, LV_OPA_30, 0);

    /* 状态指示灯 */
    lv_obj_t *status_led = lv_obj_create(status_container);
    lv_obj_set_size(status_led, 10, 10);
    lv_obj_align(status_led, LV_ALIGN_LEFT_MID, 10, 0);
    lv_obj_set_style_bg_color(status_led, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(status_led, 5, 0);
    lv_obj_set_style_border_width(status_led, 2, 0);
    lv_obj_set_style_border_color(status_led, lv_color_hex(0xffffff), 0);

    /* 状态标�?*/
    g_imu_status_label = lv_label_create(status_container);
    lv_label_set_text(g_imu_status_label, "[*] Initializing sensor...");
    lv_obj_align(g_imu_status_label, LV_ALIGN_LEFT_MID, 30, 0);
    lv_obj_set_style_text_font(g_imu_status_label, font, 0);
    lv_obj_set_style_text_color(g_imu_status_label, lv_color_hex(0x4ecca3), 0);

    /* 创建数据展示容器 */
    lv_obj_t *data_container = lv_obj_create(scr);
    lv_obj_set_width(data_container, scr_act_width() - 30);
    lv_obj_set_height(data_container, scr_act_height() - 180);
    lv_obj_align(data_container, LV_ALIGN_TOP_MID, 0, 145);
    lv_obj_set_style_bg_color(data_container, lv_color_hex(0x0d1117), 0);
    lv_obj_set_style_bg_opa(data_container, LV_OPA_90, 0);
    lv_obj_set_style_border_width(data_container, 2, 0);
    lv_obj_set_style_border_color(data_container, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(data_container, 15, 0);
    lv_obj_set_style_pad_all(data_container, 20, 0);
    lv_obj_set_style_shadow_width(data_container, 15, 0);
    lv_obj_set_style_shadow_color(data_container, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_shadow_opa(data_container, LV_OPA_20, 0);

    /* 创建角度数据显示标签 */
    g_imu_yaw_label = lv_label_create(data_container);
    lv_label_set_text(g_imu_yaw_label, "Yaw: --.--°");
    lv_obj_align(g_imu_yaw_label, LV_ALIGN_TOP_LEFT, 10, 20);
    lv_obj_set_style_text_font(g_imu_yaw_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(g_imu_yaw_label, lv_color_hex(0x4ecca3), 0);

    g_imu_pitch_label = lv_label_create(data_container);
    lv_label_set_text(g_imu_pitch_label, "Pitch: --.--°");
    lv_obj_align(g_imu_pitch_label, LV_ALIGN_TOP_LEFT, 10, 60);
    lv_obj_set_style_text_font(g_imu_pitch_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(g_imu_pitch_label, lv_color_hex(0xffd700), 0);

    g_imu_roll_label = lv_label_create(data_container);
    lv_label_set_text(g_imu_roll_label, "Roll: --.--°");
    lv_obj_align(g_imu_roll_label, LV_ALIGN_TOP_LEFT, 10, 100);
    lv_obj_set_style_text_font(g_imu_roll_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(g_imu_roll_label, lv_color_hex(0xe94560), 0);

    g_imu_temp_label = lv_label_create(data_container);
    lv_label_set_text(g_imu_temp_label, "Temperature: --.--°C");
    lv_obj_align(g_imu_temp_label, LV_ALIGN_TOP_LEFT, 10, 140);
    lv_obj_set_style_text_font(g_imu_temp_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(g_imu_temp_label, lv_color_hex(0xff9800), 0);

    /* 创建定时器定期更新数�?*/
    if (g_imu_timer == NULL)
    {
        g_imu_timer = lv_timer_create(imu_data_timer_cb, 100, NULL);
    }
}

/**
 * @brief  UART4数据显示界面
 * @detail 显示从串�?接收到的数据,支持返回主界�?
 * @param  �?
 * @return �?
 */
void lv_uart4_display(void)
{
    /* 清除当前屏幕的所有对�?- 确保干净切换 */
    lv_obj_clean(lv_scr_act());
    
    lv_obj_t *scr = lv_scr_act();
    const lv_font_t *font = &lv_font_montserrat_16;

    /* 创建深色背景 */
    lv_obj_t *bg = lv_obj_create(scr);
    lv_obj_set_size(bg, LV_HOR_RES, LV_VER_RES);
    lv_obj_align(bg, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(bg, lv_color_hex(0x0a0e27), 0);
    lv_obj_set_style_border_width(bg, 0, 0);
    lv_obj_set_style_radius(bg, 0, 0);
    
    /* 创建顶部标题�?- 科技感设�?*/
    lv_obj_t *header = lv_obj_create(scr);
    lv_obj_set_size(header, LV_HOR_RES, 70);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, lv_color_hex(0x16213e), 0);
    lv_obj_set_style_bg_opa(header, 240, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_radius(header, 0, 0);
    lv_obj_set_style_shadow_width(header, 12, 0);
    lv_obj_set_style_shadow_color(header, lv_color_hex(0x0f3460), 0);
    lv_obj_set_style_shadow_opa(header, 150, 0);
    
    /* 装饰�?*/
    lv_obj_t *accent_line = lv_obj_create(header);
    lv_obj_set_size(accent_line, 80, 3);
    lv_obj_align(accent_line, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(accent_line, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_border_width(accent_line, 0, 0);
    lv_obj_set_style_radius(accent_line, 2, 0);
    
    /* 返回按钮 - 圆形科技�?*/
    lv_obj_t *back_btn = lv_btn_create(header);
    lv_obj_set_size(back_btn, 50, 50);
    lv_obj_align(back_btn, LV_ALIGN_LEFT_MID, 15, 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0xc73e54), LV_STATE_PRESSED);
    lv_obj_set_style_radius(back_btn, 25, 0);
    lv_obj_set_style_shadow_width(back_btn, 8, 0);
    lv_obj_set_style_shadow_color(back_btn, lv_color_hex(0xe94560), 0);
    lv_obj_set_style_shadow_opa(back_btn, LV_OPA_50, 0);
    
    lv_obj_t *back_icon = lv_label_create(back_btn);
    lv_label_set_text(back_icon, LV_SYMBOL_LEFT);
    lv_obj_set_style_text_font(back_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(back_icon, lv_color_hex(0xffffff), 0);
    lv_obj_center(back_icon);
    
    lv_obj_add_event_cb(back_btn, back_to_home_event_cb, LV_EVENT_CLICKED, NULL);
    
    /* 标题 - 带图�?*/
    lv_obj_t *title_container = lv_obj_create(header);
    lv_obj_set_size(title_container, 200, 50);
    lv_obj_align(title_container, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(title_container, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(title_container, LV_OPA_0, 0);
    lv_obj_set_style_border_width(title_container, 0, 0);
    
    lv_obj_t *uart_icon = lv_label_create(title_container);
    lv_label_set_text(uart_icon, LV_SYMBOL_WIFI);
    lv_obj_set_style_text_font(uart_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(uart_icon, lv_color_hex(0x4ecca3), 0);
    lv_obj_align(uart_icon, LV_ALIGN_LEFT_MID, 0, 0);
    
    lv_obj_t *title_label = lv_label_create(title_container);
    lv_label_set_text(title_label, "UART Monitor");
    lv_obj_set_style_text_font(title_label, &lv_font_montserrat_22, 0);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xffffff), 0);
    lv_obj_align(title_label, LV_ALIGN_LEFT_MID, 35, 0);
    
    /* 状态指示器容器 */
    lv_obj_t *status_container = lv_obj_create(scr);
    lv_obj_set_size(status_container, scr_act_width() - 30, 55);
    lv_obj_align(status_container, LV_ALIGN_TOP_MID, 0, 80);
    lv_obj_set_style_bg_color(status_container, lv_color_hex(0x1a1a2e), 0);
    lv_obj_set_style_border_width(status_container, 2, 0);
    lv_obj_set_style_border_color(status_container, lv_color_hex(0x0f3460), 0);
    lv_obj_set_style_radius(status_container, 12, 0);
    lv_obj_set_style_pad_all(status_container, 10, 0);
    lv_obj_set_style_shadow_width(status_container, 8, 0);
    lv_obj_set_style_shadow_color(status_container, lv_color_hex(0x000000), 0);
    lv_obj_set_style_shadow_opa(status_container, LV_OPA_30, 0);
    
    /* 状态指示灯 */
    lv_obj_t *status_led = lv_obj_create(status_container);
    lv_obj_set_size(status_led, 10, 10);
    lv_obj_align(status_led, LV_ALIGN_LEFT_MID, 10, 0);
    lv_obj_set_style_bg_color(status_led, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(status_led, 5, 0);
    lv_obj_set_style_border_width(status_led, 2, 0);
    lv_obj_set_style_border_color(status_led, lv_color_hex(0xffffff), 0);
    
    /* 状态标�?*/
    lv_obj_t *status_label = lv_label_create(status_container);
    lv_label_set_text(status_label, "[*] Listening...");
    lv_obj_align(status_label, LV_ALIGN_LEFT_MID, 30, 0);
    lv_obj_set_style_text_font(status_label, font, 0);
    lv_obj_set_style_text_color(status_label, lv_color_hex(0x4ecca3), 0);
    
    /* 消息计数�?*/
    lv_obj_t *counter_label = lv_label_create(status_container);
    lv_label_set_text(counter_label, "Msg: 0");
    lv_obj_align(counter_label, LV_ALIGN_RIGHT_MID, -10, 0);
    lv_obj_set_style_text_font(counter_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(counter_label, lv_color_hex(0xffd700), 0);
    
    g_uart_status_label = status_label;

    /* 创建数据显示区域容器 - 终端风格 */
    lv_obj_t *data_container = lv_obj_create(scr);
    lv_obj_set_width(data_container, scr_act_width() - 30);
    lv_obj_set_height(data_container, scr_act_height() - 180);
    lv_obj_align(data_container, LV_ALIGN_TOP_MID, 0, 145);
    lv_obj_set_style_bg_color(data_container, lv_color_hex(0x0d1117), 0);
    lv_obj_set_style_bg_opa(data_container, LV_OPA_90, 0);
    lv_obj_set_style_border_width(data_container, 2, 0);
    lv_obj_set_style_border_color(data_container, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_radius(data_container, 15, 0);
    lv_obj_set_style_pad_all(data_container, 12, 0);
    lv_obj_set_style_shadow_width(data_container, 15, 0);
    lv_obj_set_style_shadow_color(data_container, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_shadow_opa(data_container, LV_OPA_20, 0);
    
    /* 终端提示�?*/
    lv_obj_t *prompt_label = lv_label_create(data_container);
    lv_label_set_text(prompt_label, "$ uart4_monitor --realtime");
    lv_obj_set_style_text_font(prompt_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(prompt_label, lv_color_hex(0x8b949e), 0);
    lv_obj_align(prompt_label, LV_ALIGN_TOP_LEFT, 5, 5);
    
    /* 分隔�?*/
    lv_obj_t *separator = lv_obj_create(data_container);
    lv_obj_set_size(separator, lv_pct(95), 1);
    lv_obj_align(separator, LV_ALIGN_TOP_MID, 0, 25);
    lv_obj_set_style_bg_color(separator, lv_color_hex(0x30363d), 0);
    lv_obj_set_style_border_width(separator, 0, 0);
    
    /* 数据显示标签 - 等宽字体风格 */
    lv_obj_t *data_label = lv_label_create(data_container);
    lv_label_set_text(data_label, "> Waiting for incoming data...\n");
    lv_label_set_long_mode(data_label, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(data_label, lv_pct(95));
    lv_obj_set_height(data_label, lv_pct(85));
    lv_obj_align(data_label, LV_ALIGN_TOP_MID, 0, 30);
    lv_obj_set_style_text_font(data_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(data_label, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_text_letter_space(data_label, 1, 0);
    lv_obj_set_style_bg_color(data_label, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(data_label, LV_OPA_20, 0);
    lv_obj_set_style_radius(data_label, 8, 0);
    lv_obj_set_style_pad_all(data_label, 8, 0);

    /* 将UI对象指针保存到全局变量 */
    g_uart_data_label = data_label;

    /* 创建定时器定期检查界面状�?- 保存句柄并防止重复创�?*/
    if (g_uart_timer == NULL)
    {
        g_uart_timer = lv_timer_create(uart_data_timer_cb, 100, NULL);
    }
}

/* 返回主界面按钮回调函数 */
static void developer_back_event_cb(lv_event_t *e);

/* 开发者界面 */
void lv_developer_screen(void)
{
    /* 清除当前屏幕所有对象 */
    lv_obj_clean(lv_scr_act());
    
    /* 设置背景色 */
    lv_obj_t *scr = lv_scr_act();
    const lv_font_t *btn_font = &lv_font_montserrat_20;
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x1a1a2e), 0);
    
    /* 创建标题 */
    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "Developer Mode");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0x4ecca3), 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 70);
    
    /* 创建电机控制卡片 */
    lv_obj_t *motor_card = lv_obj_create(scr);
    lv_obj_set_size(motor_card, 300, 86);
    lv_obj_align(motor_card, LV_ALIGN_TOP_MID, 0, 120);
    lv_obj_set_style_bg_color(motor_card, lv_color_hex(0x1f2937), 0);
    lv_obj_set_style_bg_color(motor_card, lv_color_hex(0x263244), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(motor_card, LV_OPA_100, 0);
    lv_obj_set_style_border_width(motor_card, 1, 0);
    lv_obj_set_style_border_color(motor_card, lv_color_hex(0x374151), 0);
    lv_obj_set_style_radius(motor_card, 8, 0);
    lv_obj_set_style_shadow_width(motor_card, 0, 0);
    lv_obj_set_style_shadow_opa(motor_card, LV_OPA_0, 0);
    lv_obj_set_style_pad_all(motor_card, 12, 0);
    lv_obj_clear_flag(motor_card, LV_OBJ_FLAG_SCROLLABLE);
    
    lv_obj_t *motor_icon = lv_label_create(motor_card);
    lv_label_set_text(motor_icon, LV_SYMBOL_SETTINGS);
    lv_obj_set_style_text_font(motor_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(motor_icon, lv_color_hex(0x22c55e), 0);
    lv_obj_align(motor_icon, LV_ALIGN_LEFT_MID, 8, 0);
    
    lv_obj_t *motor_title = lv_label_create(motor_card);
    lv_label_set_text(motor_title, "Motor Control");
    lv_obj_set_style_text_font(motor_title, btn_font, 0);
    lv_obj_set_style_text_color(motor_title, lv_color_hex(0xf9fafb), 0);
    lv_obj_align(motor_title, LV_ALIGN_LEFT_MID, 58, -14);
    
    lv_obj_t *motor_desc = lv_label_create(motor_card);
    lv_label_set_text(motor_desc, "Speed and direction");
    lv_obj_set_style_text_font(motor_desc, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(motor_desc, lv_color_hex(0x9ca3af), 0);
    lv_obj_align(motor_desc, LV_ALIGN_LEFT_MID, 58, 15);
    
    lv_obj_t *motor_arrow = lv_label_create(motor_card);
    lv_label_set_text(motor_arrow, LV_SYMBOL_RIGHT);
    lv_obj_set_style_text_font(motor_arrow, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(motor_arrow, lv_color_hex(0x22c55e), 0);
    lv_obj_align(motor_arrow, LV_ALIGN_RIGHT_MID, -8, 0);
    
    lv_obj_add_flag(motor_card, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(motor_card, motor_btn_developer_event_cb, LV_EVENT_CLICKED, NULL);
    
    /* 创建JY61P传感器卡片 */
    lv_obj_t *imu_card = lv_obj_create(scr);
    lv_obj_set_size(imu_card, 300, 86);
    lv_obj_align(imu_card, LV_ALIGN_TOP_MID, 0, 218);
    lv_obj_set_style_bg_color(imu_card, lv_color_hex(0x1f2937), 0);
    lv_obj_set_style_bg_color(imu_card, lv_color_hex(0x263244), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(imu_card, LV_OPA_100, 0);
    lv_obj_set_style_border_width(imu_card, 1, 0);
    lv_obj_set_style_border_color(imu_card, lv_color_hex(0x374151), 0);
    lv_obj_set_style_radius(imu_card, 8, 0);
    lv_obj_set_style_shadow_width(imu_card, 0, 0);
    lv_obj_set_style_shadow_opa(imu_card, LV_OPA_0, 0);
    lv_obj_set_style_pad_all(imu_card, 12, 0);
    lv_obj_clear_flag(imu_card, LV_OBJ_FLAG_SCROLLABLE);
    
    lv_obj_t *imu_icon = lv_label_create(imu_card);
    lv_label_set_text(imu_icon, LV_SYMBOL_CHARGE);
    lv_obj_set_style_text_font(imu_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(imu_icon, lv_color_hex(0xf59e0b), 0);
    lv_obj_align(imu_icon, LV_ALIGN_LEFT_MID, 8, 0);
    
    lv_obj_t *imu_title = lv_label_create(imu_card);
    lv_label_set_text(imu_title, "JY61P Sensor");
    lv_obj_set_style_text_font(imu_title, btn_font, 0);
    lv_obj_set_style_text_color(imu_title, lv_color_hex(0xf9fafb), 0);
    lv_obj_align(imu_title, LV_ALIGN_LEFT_MID, 58, -14);
    
    lv_obj_t *imu_desc = lv_label_create(imu_card);
    lv_label_set_text(imu_desc, "Attitude and temperature");
    lv_obj_set_style_text_font(imu_desc, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(imu_desc, lv_color_hex(0x9ca3af), 0);
    lv_obj_align(imu_desc, LV_ALIGN_LEFT_MID, 58, 15);
    
    lv_obj_t *imu_arrow = lv_label_create(imu_card);
    lv_label_set_text(imu_arrow, LV_SYMBOL_RIGHT);
    lv_obj_set_style_text_font(imu_arrow, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(imu_arrow, lv_color_hex(0xf59e0b), 0);
    lv_obj_align(imu_arrow, LV_ALIGN_RIGHT_MID, -8, 0);
    
    lv_obj_add_flag(imu_card, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(imu_card, imu_btn_developer_event_cb, LV_EVENT_CLICKED, NULL);
    
    /* 创建UART监控卡片 */
    lv_obj_t *uart_card = lv_obj_create(scr);
    lv_obj_set_size(uart_card, 300, 86);
    lv_obj_align(uart_card, LV_ALIGN_TOP_MID, 0, 316);
    lv_obj_set_style_bg_color(uart_card, lv_color_hex(0x1f2937), 0);
    lv_obj_set_style_bg_color(uart_card, lv_color_hex(0x263244), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(uart_card, LV_OPA_100, 0);
    lv_obj_set_style_border_width(uart_card, 1, 0);
    lv_obj_set_style_border_color(uart_card, lv_color_hex(0x374151), 0);
    lv_obj_set_style_radius(uart_card, 8, 0);
    lv_obj_set_style_shadow_width(uart_card, 0, 0);
    lv_obj_set_style_shadow_opa(uart_card, LV_OPA_0, 0);
    lv_obj_set_style_pad_all(uart_card, 12, 0);
    lv_obj_clear_flag(uart_card, LV_OBJ_FLAG_SCROLLABLE);
    
    lv_obj_t *uart_icon = lv_label_create(uart_card);
    lv_label_set_text(uart_icon, LV_SYMBOL_LIST);
    lv_obj_set_style_text_font(uart_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(uart_icon, lv_color_hex(0x38bdf8), 0);
    lv_obj_align(uart_icon, LV_ALIGN_LEFT_MID, 8, 0);
    
    lv_obj_t *uart_title = lv_label_create(uart_card);
    lv_label_set_text(uart_title, "UART Monitor");
    lv_obj_set_style_text_font(uart_title, btn_font, 0);
    lv_obj_set_style_text_color(uart_title, lv_color_hex(0xf9fafb), 0);
    lv_obj_align(uart_title, LV_ALIGN_LEFT_MID, 58, -14);
    
    lv_obj_t *uart_desc = lv_label_create(uart_card);
    lv_label_set_text(uart_desc, "Command and data log");
    lv_obj_set_style_text_font(uart_desc, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(uart_desc, lv_color_hex(0x9ca3af), 0);
    lv_obj_align(uart_desc, LV_ALIGN_LEFT_MID, 58, 15);
    
    lv_obj_t *uart_arrow = lv_label_create(uart_card);
    lv_label_set_text(uart_arrow, LV_SYMBOL_RIGHT);
    lv_obj_set_style_text_font(uart_arrow, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(uart_arrow, lv_color_hex(0x38bdf8), 0);
    lv_obj_align(uart_arrow, LV_ALIGN_RIGHT_MID, -8, 0);
    
    lv_obj_add_flag(uart_card, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(uart_card, uart_btn_developer_event_cb, LV_EVENT_CLICKED, NULL);
    
    /* 创建返回按钮 */
    lv_obj_t *back_btn = lv_btn_create(scr);
    lv_obj_set_size(back_btn, 50, 50);
    lv_obj_align(back_btn, LV_ALIGN_TOP_LEFT, 15, 15);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x3db892), LV_STATE_PRESSED);
    lv_obj_set_style_radius(back_btn, 25, 0);
    lv_obj_set_style_shadow_width(back_btn, 8, 0);
    lv_obj_set_style_shadow_color(back_btn, lv_color_hex(0x4ecca3), 0);
    lv_obj_set_style_shadow_opa(back_btn, LV_OPA_50, 0);
    
    /* 创建返回图标 */
    lv_obj_t *back_icon = lv_label_create(back_btn);
    lv_label_set_text(back_icon, LV_SYMBOL_LEFT);
    lv_obj_set_style_text_font(back_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(back_icon, lv_color_hex(0xffffff), 0);
    lv_obj_center(back_icon);
    
    /* 添加点击事件回调 */
    lv_obj_add_event_cb(back_btn, developer_back_event_cb, LV_EVENT_CLICKED, NULL);
}

/* 返回主界面按钮回调函数 */
static void developer_back_event_cb(lv_event_t *e)
{
    /* 返回主界面 */
    lv_home_screen();
}
