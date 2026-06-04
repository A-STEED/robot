/**
 ****************************************************************************************************
 * @file        lvgl_demo.c
 * @version     V1.0
 * @brief       LVGL lv_list(列表) 实现
 ****************************************************************************************************
 * @attention   Waiken-Smart 自动�?
 *
 * 实现系统:    STM32H723ZGT6系统�?
 *
 ****************************************************************************************************
 */

#include "lvgl_demo.h"
#include "./BSP/LED/led.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"
#include "event_groups.h"

#include "lvgl.h"
#include "lv_port_disp_template.h"
#include "lv_port_indev_template.h"
#include "LVGL/GUI_APP/lv_mainstart.h"

#include "./BSP/STEPMOTOR/stepmotor.h"
#include "./BSP/INERTIAL_NAV/inertial_nav.h"
#include "fixed_route_planner.h"
#include "./SYSTEM/usart/usart.h"
#include "./BSP/JY61P/jy61p.h"
#include "./BSP/Voice_Module/voice_module.h"         // 医嘱语音模块驱动
#include "./BSP/Voice_Trigger/voice_trigger.h" // 语音模块驱动
#include "./BSP/NRF24L01/NRF24L01.h" // NRF24L01驱动
#include "./BSP/HCSR04/HCSR04.h" // 超声波模块驱动
#include "robot_ai.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdarg.h>

/******************************************************************************************************/
/* 事件标志位定义 */
/* 点滴状态事件标志组用于控制drip_task的运行状态 */
#define DRIP_STATUS_ACTIVE    (1 << 0)  /* 点滴状态激活标志位：置位时drip_task执行任务，清零时drip_task阻塞等待 */

/******************************************************************************************************/
/* 全局变量 */
QueueHandle_t g_stepmotor_queue;        /* 电机控制队列 */
QueueHandle_t g_uart4_queue;            /* UART4数据队列 */
QueueHandle_t g_uart4_display_queue;    /* UART4显示数据队列 */
QueueHandle_t g_voice_trigger_queue;    /* 语音触发队列 */
QueueHandle_t g_medical_reminder_queue; /* 医疗提醒队列 */
QueueHandle_t g_voice_queue;            /* 语音控制队列 */
EventGroupHandle_t g_drip_event_group;  /* 点滴状态事件标志组：控制点滴任务的启停，节省系统资源 */

/* 点滴状态数据（供UI界面读取显示） */
volatile uint8_t g_drip_status = 0;  /* 当前点滴状态：0-DROP_NONE, 1-DROP_SLOW, 2-DROP_NORMAL, 3-DROP_FAST */
volatile uint8_t g_drip_rate = 0;    /* 当前点滴滴速 */

static SemaphoreHandle_t g_log_mutex = NULL;
static IMUDisplayData_t g_latest_imu_data;
static InertialNavPose_t g_latest_nav_pose;
static volatile uint8_t g_latest_imu_valid = 0;
static volatile uint8_t g_latest_nav_pose_valid = 0;
static volatile float g_latest_yaw = 0.0f;

/* UART4数据显示相关 */
static lv_obj_t *uart4_display_label = NULL;
static volatile uint16_t g_hcsr04_last_distance = 0;
static TimerHandle_t g_hcsr04_timer = NULL;

/* 语音触发队列数据类型枚举 */
typedef enum {
    DATA_TYPE_VOICE_TRIGGER = 0,   // 语音触发数据
    DATA_TYPE_EMERGENCY_ALARM = 1  // 紧急报警数据
} QueueDataType_t;

/* 语音触发队列数据结构体 */
typedef struct {
    QueueDataType_t type;  // 数据类型
    uint8_t data;         // 数据内容
} QueueData_t;

typedef struct {
    uint8_t cmd;  // 命令
    
} DripStatus_t;

static int robot_log_printf(const char *fmt, ...)
{
    va_list args;
    int ret;
    BaseType_t locked = pdFALSE;

    if ((g_log_mutex != NULL) &&
        (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED))
    {
        if (xSemaphoreTake(g_log_mutex, portMAX_DELAY) == pdTRUE)
        {
            locked = pdTRUE;
        }
    }

    va_start(args, fmt);
    ret = vprintf(fmt, args);
    va_end(args);

    if (locked == pdTRUE)
    {
        xSemaphoreGive(g_log_mutex);
    }

    return ret;
}

#define printf robot_log_printf

uint8_t lvgl_demo_get_latest_imu(IMUDisplayData_t *data)
{
    uint8_t valid;

    if (data == NULL)
    {
        return 0;
    }

    taskENTER_CRITICAL();
    *data = g_latest_imu_data;
    valid = g_latest_imu_valid;
    taskEXIT_CRITICAL();

    return valid;
}

float lvgl_demo_get_latest_yaw(void)
{
    float yaw;

    taskENTER_CRITICAL();
    yaw = g_latest_yaw;
    taskEXIT_CRITICAL();

    return yaw;
}

void lvgl_demo_set_latest_imu(const IMUDisplayData_t *data)
{
    if (data == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    g_latest_imu_data = *data;
    g_latest_yaw = data->yaw;
    g_latest_imu_valid = 1;
    taskEXIT_CRITICAL();
}

uint8_t lvgl_demo_get_latest_nav_pose(InertialNavPose_t *pose)
{
    uint8_t valid;

    if (pose == NULL)
    {
        return 0;
    }

    taskENTER_CRITICAL();
    *pose = g_latest_nav_pose;
    valid = g_latest_nav_pose_valid;
    taskEXIT_CRITICAL();

    return valid;
}

static void lvgl_demo_set_latest_nav_pose(const InertialNavPose_t *pose)
{
    if (pose == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    g_latest_nav_pose = *pose;
    g_latest_nav_pose_valid = 1;
    taskEXIT_CRITICAL();
}
/******************************************************************************************************/
/* FreeRTOS任务配置 */

#define LV_DEMO_TASK_PRIO      5
#define LV_DEMO_STK_SIZE       2048
TaskHandle_t LV_DEMOTask_Handler;
void lv_demo_task(void *pvParameters);

#define COMMAND_TASK_PRIO      3
#define COMMAND_STK_SIZE       512
TaskHandle_t COMMANDTask_Handler;
void command_dispatch_task(void *pvParameters);

#define STEPMOTOR_TASK_PRIO    6
#define STEPMOTOR_STK_SIZE     1024
TaskHandle_t STEPMOTORTask_Handler;
void stepmotor_task(void *pvParameters);

#define JY61P_TASK_PRIO      4
#define JY61P_STK_SIZE       512
TaskHandle_t JY61PTask_Handler;
void jy61p_task(void *pvParameters);

#define ROUTE_TASK_PRIO      4
#define ROUTE_STK_SIZE       1536
TaskHandle_t ROUTETask_Handler;
void fixed_route_task(void *pvParameters);

//医嘱设置任务
#define VOICE_TASK_PRIO       3          //语音模块任务优先级
#define VOICE_STK_SIZE        256         //语音模块任务栈大小
TaskHandle_t VOICETask_Handler;           //语音模块任务句柄
void voice_task(void *pvParameters);      //语音模块任务函数声明

//语音触发任务
#define VOICE_TRIGGER_TASK_PRIO    4 //  语音触发任务优先级
#define VOICE_TRIGGER_STK_SIZE  256  //语音触发任务栈大小
TaskHandle_t VOICE_TRIGGERTask_Handler; //语音触发任务句柄
void voice_trigger_task(void *pvParameters); //语音触发任务函数声明

//点滴状态任务
#define DRIP_TASK_PRIO       3          //点滴状态任务优先级
#define DRIP_STK_SIZE        256         //点滴状态任务栈大小
TaskHandle_t DRIPTask_Handler;           //点滴状态任务句柄
void drip_task(void *pvParameters);      //点滴状态任务函数声明

/******************************************************************************************************/
/* PID参数 */

#define KA2P                 1.5f
#define KA2I                 0.0f
#define KA2D                 1.0f

#define PID_DEAD_ZONE        1.5f
#define PID_INTEGRAL_LIMIT   25.0f
#define PID_OUTPUT_LIMIT     25
#define PID_ROTATE_OUTPUT_LIMIT 18
#define MOTOR_MIN_RUN_SPEED   10

#define IMU_FAULT_ROLL_PITCH_DEG       15.0f
#define IMU_FAULT_ACCEL_G              2.5f
#define IMU_FAULT_GYRO_DPS             500.0f
#define IMU_FAULT_STOP_FIXED_ROUTE     1U

static float g_pid_err_last = 0.0f;
static float g_pid_err_integral = 0.0f;

static float normalize_yaw_error(float err)
{
    while (err > 180.0f)
    {
        err -= 360.0f;
    }

    while (err < -180.0f)
    {
        err += 360.0f;
    }

    return err;
}

static int16_t clamp_motor_speed(int16_t speed)
{
    if (speed > 20)
    {
        return 20;
    }

    if (speed < -20)
    {
        return -20;
    }

    return speed;
}



/* 限制直行航向修正量，避免某一侧轮子被修到停止或反转�?*/
static int clamp_drive_pid_output(int pid_out, int16_t base_left, int16_t base_right)
{
    int16_t left_abs;
    int16_t right_abs;
    int16_t min_abs;
    int16_t limit;

    if (((base_left > 0) && (base_right > 0)) ||
        ((base_left < 0) && (base_right < 0)))
    {
        left_abs = (base_left < 0) ? (int16_t)(-base_left) : base_left;
        right_abs = (base_right < 0) ? (int16_t)(-base_right) : base_right;
        min_abs = (left_abs < right_abs) ? left_abs : right_abs;

        if (min_abs <= MOTOR_MIN_RUN_SPEED)
        {
            limit = 0;
        }
        else
        {
            limit = (int16_t)(min_abs - MOTOR_MIN_RUN_SPEED);
        }

        if (pid_out > limit)
        {
            return limit;
        }

        if (pid_out < -limit)
        {
            return -limit;
        }
    }

    return pid_out;
}

static int clamp_rotate_pid_output(int pid_out)
{
    if (pid_out > PID_ROTATE_OUTPUT_LIMIT)
    {
        return PID_ROTATE_OUTPUT_LIMIT;
    }

    if (pid_out < -PID_ROTATE_OUTPUT_LIMIT)
    {
        return -PID_ROTATE_OUTPUT_LIMIT;
    }

    return pid_out;
}

static uint8_t motor_is_rotate_mode(int16_t left_speed, int16_t right_speed)
{
    if (((left_speed > 0) && (right_speed < 0)) ||
        ((left_speed < 0) && (right_speed > 0)))
    {
        return 1;
    }

    return 0;
}

/**
 * @brief       角度PID复位
 * @param       �?
 * @retval      �?
 */
static void pid_angle2_reset(void)
{
    g_pid_err_last = 0.0f;
    g_pid_err_integral = 0.0f;
}

/**
 * @brief       yaw角度PID控制
 * @param       target : 目标角度
 * @param       yaw    : 当前角度
 * @retval      PID输出
 */
static int pid_angle2(float target, float yaw)
{
    float err;
    float pid_out;

    err = normalize_yaw_error(target - yaw);

    if ((err < PID_DEAD_ZONE) && (err > -PID_DEAD_ZONE))
    {
        err = 0.0f;
    }

    g_pid_err_integral += err;

    if (g_pid_err_integral > PID_INTEGRAL_LIMIT)
    {
        g_pid_err_integral = PID_INTEGRAL_LIMIT;
    }
    else if (g_pid_err_integral < -PID_INTEGRAL_LIMIT)
    {
        g_pid_err_integral = -PID_INTEGRAL_LIMIT;
    }

    pid_out = KA2P * err + KA2I * g_pid_err_integral + KA2D * (err - g_pid_err_last);

    if (pid_out > PID_OUTPUT_LIMIT)
    {
        pid_out = PID_OUTPUT_LIMIT;
    }
    else if (pid_out < -PID_OUTPUT_LIMIT)
    {
        pid_out = -PID_OUTPUT_LIMIT;
    }

    g_pid_err_last = err;

    return (int)pid_out;
}

/* 判断两个航向角是否差得比较多，用来决定是否需要重新清�?PID 历史误差�?*/
static uint8_t yaw_target_changed(float old_target, float new_target)
{
    float err = normalize_yaw_error(new_target - old_target);

    if ((err > 15.0f) || (err < -15.0f))
    {
        return 1;
    }

    return 0;
}

static float absf_local(float v)
{
    return (v < 0.0f) ? -v : v;
}

static uint8_t imu_motion_fault_detected(const JY61P_Angle_t *angles,
                                         const JY61P_Accel_t *accel,
                                         const JY61P_Gyro_t *gyro)
{
    if ((angles == NULL) || (accel == NULL) || (gyro == NULL))
    {
        return 0U;
    }

    if ((absf_local(angles->roll) > IMU_FAULT_ROLL_PITCH_DEG) ||
        (absf_local(angles->pitch) > IMU_FAULT_ROLL_PITCH_DEG))
    {
        return 1U;
    }

    if ((absf_local(accel->ax) > IMU_FAULT_ACCEL_G) ||
        (absf_local(accel->ay) > IMU_FAULT_ACCEL_G) ||
        (absf_local(accel->az) > IMU_FAULT_ACCEL_G))
    {
        return 1U;
    }

    if ((absf_local(gyro->gx) > IMU_FAULT_GYRO_DPS) ||
        (absf_local(gyro->gy) > IMU_FAULT_GYRO_DPS) ||
        (absf_local(gyro->gz) > IMU_FAULT_GYRO_DPS))
    {
        return 1U;
    }

    return 0U;
}

/******************************************************************************************************/
/* 固定路线控制�?*/

#define FIXED_ROUTE_LOOP_MS                 20U
#define FIXED_ROUTE_NAV_READY_TIMEOUT_MS    3000U
#define FIXED_ROUTE_TOTAL_TIMEOUT_MS        240000U

#define ROUTE_AI_MONITOR_INTERVAL_MS        1000U
#define ROUTE_AI_DATA_LOG_INTERVAL_MS       200U
#define ROUTE_AI_WARMUP_MS                  3000U
#define ROUTE_AI_MAX_TRACK_YAW_ERR_DEG      8.0f
#define ROUTE_AI_ENABLE                     0U
#define ROUTE_AI_STOP_ON_ABNORMAL           0U

#define ROUTE_BLOCKED_YAW_ERR_DEG           2.0f
#define ROUTE_BLOCKED_CLEAR_YAW_ERR_DEG     1.0f
#define ROUTE_BLOCKED_CONFIRM_MS            500U
#define ROUTE_BLOCKED_STOP_ON_SUSPECT       0U

/*
 * 路线规划表�?
 * 每一行表示一段全局航向 + 行驶距离；控制器启动时会把它转换成路径点�?
 * 然后沿整条折线路径连续跟踪�?
 */
static const FixedRoutePlannerLeg_t g_fixed_route_plan[] = {
    /*
     * 格式：{全局航向�? 行驶距离mm, 基础速度}
     *
     * �?1 行：�?0 度方向走 2600mm�?
     * �?2 行：�?90 度方向走 2500mm�?
     * �?3 行：�?-90 度方向走 2500mm，原路返回第二段�?
     * �?4 行：�?180 度方向走 2600mm，原路返回第一段�?
     *
     * 这里不是“先转再走”的死板动作表，而是给路径规划器的路线描述�?
     * 路径规划器会把它变成路径点，然后连续跟踪整条折线�?
     */
    { 0.0f, 2600.0f, FIXED_ROUTE_PLANNER_DEFAULT_SPEED},
    {90.0f, 2500.0f, FIXED_ROUTE_PLANNER_DEFAULT_SPEED},
    {180.0f, 2600.0f, FIXED_ROUTE_PLANNER_DEFAULT_SPEED},
    { 0.0f, 4600.0f, FIXED_ROUTE_PLANNER_DEFAULT_SPEED},
     { 180.0f, 2000.0f, FIXED_ROUTE_PLANNER_DEFAULT_SPEED},
      { -90.0f, 2500.0f, FIXED_ROUTE_PLANNER_DEFAULT_SPEED},
			 { -180.0f, 2600.0f, FIXED_ROUTE_PLANNER_DEFAULT_SPEED}
};

#define FIXED_ROUTE_LEG_COUNT \
    ((uint8_t)(sizeof(g_fixed_route_plan) / sizeof(g_fixed_route_plan[0])))
#define FIXED_ROUTE_POINT_COUNT ((uint8_t)(FIXED_ROUTE_LEG_COUNT + 1U))
#define FIXED_ROUTE_SEGMENT_COUNT FIXED_ROUTE_LEG_COUNT

static volatile uint8_t g_fixed_route_start_request = 0;
static volatile uint8_t g_fixed_route_stop_request = 0;
static volatile uint8_t g_fixed_route_running = 0;
static volatile uint8_t g_fixed_route_segment_index = 0;
static volatile uint8_t g_fixed_route_error = 0;

static void fixed_route_set_state(uint8_t running, uint8_t segment_index, uint8_t error)
{
    /*
     * 这个状态给 route_status 或界面查询使用�?
     * 因为多个 FreeRTOS 任务都可能读写这些变量，所以用临界区保护�?
     */
    taskENTER_CRITICAL();
    g_fixed_route_running = running;
    g_fixed_route_segment_index = segment_index;
    g_fixed_route_error = error;
    taskEXIT_CRITICAL();
}

static uint8_t fixed_route_is_running(void)
{
    uint8_t running;

    /* 安全读取路线是否正在运行�?*/
    taskENTER_CRITICAL();
    running = g_fixed_route_running;
    taskEXIT_CRITICAL();

    return running;
}

static void fixed_route_request_start(void)
{
    /* 只置位请求标志，真正启动�?fixed_route_task 在自己的循环里处理�?*/
    taskENTER_CRITICAL();
    g_fixed_route_start_request = 1;
    g_fixed_route_stop_request = 0;
    taskEXIT_CRITICAL();
}

static void fixed_route_request_stop(void)
{
    /* 停止请求会覆盖开始请求，避免一边要求开始一边要求停止�?*/
    taskENTER_CRITICAL();
    g_fixed_route_stop_request = 1;
    g_fixed_route_start_request = 0;
    taskEXIT_CRITICAL();
}

static uint8_t fixed_route_take_start_request(void)
{
    uint8_t requested;

    /*
     * “取走”开始请求：读取后立刻清零�?
     * 这样一�?route_start 只会触发一次启动流程�?
     */
    taskENTER_CRITICAL();
    requested = g_fixed_route_start_request;
    g_fixed_route_start_request = 0;
    taskEXIT_CRITICAL();

    return requested;
}

static uint8_t fixed_route_take_stop_request(void)
{
    uint8_t requested;

    /* “取走”停止请求：读取后立刻清零，避免重复处理同一次停止命令�?*/
    taskENTER_CRITICAL();
    requested = g_fixed_route_stop_request;
    g_fixed_route_stop_request = 0;
    taskEXIT_CRITICAL();

    return requested;
}

static uint8_t fixed_route_send_motor_command(int16_t left_speed,
                                              int16_t right_speed,
                                              float target_yaw_deg,
                                              uint8_t use_yaw_pid)
{
    MotorCom_t cmd;
    MotorCom_t old_cmd;

    if (g_stepmotor_queue == NULL)
    {
        return 0;
    }

    /*
     * 路径规划器已经算好了左右轮速度，所以正常路径跟踪时 use_yaw_pid=0�?
     * 这里仍然保留 target_yaw 字段，是为了兼容原来的电机命令结构�?
     */
    memset(&cmd, 0, sizeof(cmd));
    cmd.command = 2;
    cmd.speed_l = left_speed;
    cmd.speed_r = right_speed;
    cmd.target_yaw = fixed_route_planner_wrap_deg(target_yaw_deg);
    cmd.use_yaw_pid = use_yaw_pid;

    if (xQueueSend(g_stepmotor_queue, &cmd, 0) == pdTRUE)
    {
        return 1;
    }

    /*
     * 路线控制只关心最新速度命令�?
     * 如果队列满了，丢掉一个旧命令，再把最新命令放进去，避免电机任务执行过期速度�?
     */
    (void)xQueueReceive(g_stepmotor_queue, &old_cmd, 0);
    return (xQueueSend(g_stepmotor_queue, &cmd, 0) == pdTRUE);
}

static uint8_t fixed_route_send_stop_command(void)
{
    MotorCom_t cmd;

    if (g_stepmotor_queue == NULL)
    {
        return 0;
    }

    /* command=1 是电机任务里的停止命令�?*/
    memset(&cmd, 0, sizeof(cmd));
    cmd.command = 1;

    xQueueReset(g_stepmotor_queue);
    return (xQueueSend(g_stepmotor_queue, &cmd, 0) == pdTRUE);
}

static uint8_t fixed_route_wait_nav_ready(InertialNavPose_t *pose)
{
    TickType_t start_tick = xTaskGetTickCount();
    IMUDisplayData_t imu_data;

    /*
     * 路线启动前必须等到里程计�?IMU 都有数据�?
     * 否则路径起点不可靠，后面的所有路径点都会偏�?
     */
    while ((xTaskGetTickCount() - start_tick) <
           pdMS_TO_TICKS(FIXED_ROUTE_NAV_READY_TIMEOUT_MS))
    {
        if ((lvgl_demo_get_latest_nav_pose(pose) != 0) &&
            (lvgl_demo_get_latest_imu(&imu_data) != 0))
        {
            return 1;
        }

        if (fixed_route_take_stop_request() != 0)
        {
            return 0;
        }

        vTaskDelay(pdMS_TO_TICKS(FIXED_ROUTE_LOOP_MS));
    }

    return 0;
}

static void fixed_route_print_status(void)
{
    char buffer[128];
    uint8_t running;
    uint8_t segment;
    uint8_t error;
    InertialNavPose_t pose;

    taskENTER_CRITICAL();
    running = g_fixed_route_running;
    segment = g_fixed_route_segment_index;
    error = g_fixed_route_error;
    taskEXIT_CRITICAL();

    snprintf(buffer, sizeof(buffer),
             "ROUTE running=%u segment=%u/%u error=%u\r\n",
             (unsigned int)running,
             (unsigned int)segment,
             (unsigned int)FIXED_ROUTE_SEGMENT_COUNT,
             (unsigned int)error);
    usart4_send_string(buffer);

    if (lvgl_demo_get_latest_nav_pose(&pose) != 0)
    {
        snprintf(buffer, sizeof(buffer),
                 "POSE X=%.1fmm Y=%.1fmm H=%.2fdeg\r\n",
                 pose.x_mm, pose.y_mm, pose.heading_deg);
        usart4_send_string(buffer);
    }
}

static void fixed_route_pose_from_nav(const InertialNavPose_t *nav_pose,
                                      FixedRoutePlannerPose_t *planner_pose)
{
    /*
     * 把工程里的里程计位姿转换成路径规划器需要的简化位姿�?
     * 这样 fixed_route_planner 模块不依�?InertialNavPose_t 的完整定义�?
     */
    planner_pose->x_mm = nav_pose->x_mm;
    planner_pose->y_mm = nav_pose->y_mm;
    planner_pose->heading_deg = nav_pose->heading_deg;
}

static const char *fixed_route_action_text(FixedRoutePlannerAction_t action)
{
    switch (action)
    {
    case FIXED_ROUTE_PLANNER_ACTION_TRACK:
        return "TRACK";

    case FIXED_ROUTE_PLANNER_ACTION_ROTATE:
        return "ROTATE";

    case FIXED_ROUTE_PLANNER_ACTION_STOP:
        return "STOP";

    case FIXED_ROUTE_PLANNER_ACTION_COMPLETE:
        return "COMPLETE";

    default:
        return "UNKNOWN";
    }
}

static uint8_t fixed_route_command_from_text(const char *str)
{
    if (str == NULL)
    {
        return 0;
    }

    if ((strcmp(str, "route_start") == 0) || (strcmp(str, "route") == 0))
    {
        fixed_route_request_start();
        usart4_send_string("Route start requested\r\n");
        return 1;
    }

    if ((strcmp(str, "route_stop") == 0) || (strcmp(str, "route_cancel") == 0))
    {
        fixed_route_request_stop();
        fixed_route_send_stop_command();
        usart4_send_string("Route stop requested\r\n");
        return 1;
    }

    if (strcmp(str, "route_status") == 0)
    {
        fixed_route_print_status();
        return 1;
    }

    return 0;
}

void lvgl_demo_start_fixed_route(void)
{
    fixed_route_request_start();
}

void lvgl_demo_stop_fixed_route(void)
{
    fixed_route_request_stop();
    fixed_route_send_stop_command();
}

uint8_t lvgl_demo_fixed_route_is_running(void)
{
    return fixed_route_is_running();
}

/******************************************************************************************************/

void lvgl_demo(void)
{
    g_log_mutex = xSemaphoreCreateMutex();

    lv_init();
    lv_port_disp_init();
    lv_port_indev_init();

    g_stepmotor_queue = xQueueCreate(5, sizeof(MotorCom_t));
    if (g_stepmotor_queue == NULL)
    {
        printf("Failed to create stepmotor queue!\r\n");
        while (1);
    }

    g_uart4_queue = xQueueCreate(10, sizeof(Uart4Data_t));
    if (g_uart4_queue == NULL)
    {
        printf("Failed to create UART4 queue!\r\n");
        while (1);
    }

    g_uart4_display_queue = xQueueCreate(10, sizeof(Uart4Data_t));
    if (g_uart4_display_queue == NULL)
    {
        printf("Failed to create UART4 display queue!\r\n");
        while (1);
    }

    //创建医疗提醒消息队列
    g_medical_reminder_queue = xQueueCreate(5, sizeof(MedicalReminderData_t));

    //创建语音模块消息队列
    g_voice_queue = xQueueCreate(5, sizeof(VoiceCom_t));  /* 创建消息队列，存储5条消息 */

    //创建语音模块触发消息队列
    g_voice_trigger_queue = xQueueCreate(5, sizeof(QueueData_t));  /* 创建消息队列，存储5条消息，每条为QueueData_t类型 */

    //创建点滴状态事件标志组
    g_drip_event_group = xEventGroupCreate(); //创建点滴状态事件标志组

    if (robot_ai_init() == 0U)
    {
        printf("Robot AI init failed!\r\n");
        usart4_send_string("Robot AI init failed\r\n");
    }
    else
    {
        printf("Robot AI initialized\r\n");
        usart4_send_string("Robot AI initialized\r\n");
    }

    if (xTaskCreate((TaskFunction_t)lv_demo_task,
                    (const char *)"lv_demo_task",
                    (uint16_t)LV_DEMO_STK_SIZE,
                    (void *)NULL,
                    (UBaseType_t)LV_DEMO_TASK_PRIO,
                    (TaskHandle_t *)&LV_DEMOTask_Handler) != pdPASS)
    {
        printf("Failed to create lv_demo_task!\r\n");
        while (1);
    }

    if (xTaskCreate((TaskFunction_t)command_dispatch_task,
                    (const char *)"command_task",
                    (uint16_t)COMMAND_STK_SIZE,
                    (void *)NULL,
                    (UBaseType_t)COMMAND_TASK_PRIO,
                    (TaskHandle_t *)&COMMANDTask_Handler) != pdPASS)
    {
        printf("Failed to create command_dispatch_task!\r\n");
        while (1);
    }

    if (xTaskCreate((TaskFunction_t)stepmotor_task,
                    (const char *)"stepmotor_task",
                    (uint16_t)STEPMOTOR_STK_SIZE,
                    (void *)NULL,
                    (UBaseType_t)STEPMOTOR_TASK_PRIO,
                    (TaskHandle_t *)&STEPMOTORTask_Handler) != pdPASS)
    {
        printf("Failed to create stepmotor_task!\r\n");
        while (1);
    }

    if (xTaskCreate((TaskFunction_t)jy61p_task,
                    (const char *)"jy61p_task",
                    (uint16_t)JY61P_STK_SIZE,
                    (void *)NULL,
                    (UBaseType_t)JY61P_TASK_PRIO,
                    (TaskHandle_t *)&JY61PTask_Handler) != pdPASS)
    {
        printf("Failed to create jy61p_task!\r\n");
        while (1);
    }

    if (xTaskCreate((TaskFunction_t)fixed_route_task,
                    (const char *)"route_task",
                    (uint16_t)ROUTE_STK_SIZE,
                    (void *)NULL,
                    (UBaseType_t)ROUTE_TASK_PRIO,
                    (TaskHandle_t *)&ROUTETask_Handler) != pdPASS)
    {
        printf("Failed to create fixed_route_task!\r\n");
        while (1);
    }

    /* 3. 创建 医嘱语音模块任务 */
    xTaskCreate((TaskFunction_t )voice_task,
                (const char*    )"voice_task",
                (uint16_t       )VOICE_STK_SIZE,
                (void*          )NULL,
                (UBaseType_t    )VOICE_TASK_PRIO,
                (TaskHandle_t*  )&VOICETask_Handler);
                
    /* 5. 创建 语音模块触发任务 */
    xTaskCreate((TaskFunction_t )voice_trigger_task,
                (const char*    )"voice_trigger_task",
                (uint16_t       )VOICE_TRIGGER_STK_SIZE,
                (void*          )NULL,
                (UBaseType_t    )VOICE_TRIGGER_TASK_PRIO,
                (TaskHandle_t*  )&VOICE_TRIGGERTask_Handler); 

    /* 6. 创建 点滴状态任务 */
    xTaskCreate((TaskFunction_t )drip_task,
                (const char*    )"drip_task",
                (uint16_t       )DRIP_STK_SIZE,
                (void*          )NULL,
                (UBaseType_t    )DRIP_TASK_PRIO,
                (TaskHandle_t*  )&DRIPTask_Handler);

    vTaskStartScheduler();

}
/**
 * @brief       LVGL演示任务
 * @param       pvParameters : 传入参数
 * @retval      �?
 */
void lv_demo_task(void *pvParameters)
{
     lv_mainstart(); /* 运行主界面 */
    QueueData_t queue_data;

    while (1)
    {
        // 从队列读取数据，不阻塞（0：队列空则立即返回，不卡死）
        if(xQueueReceive(g_voice_trigger_queue, &queue_data, 0) == pdTRUE)
        {
            
            // 只处理语音触发类型的数据
            if (queue_data.type == DATA_TYPE_VOICE_TRIGGER)
            {
                /* 根据语音ID判断要执行的操作 */
                switch(queue_data.data)
                {
                    case 1:
                        // ID=1 → 加载紧急报警界面
                        lv_scr_load(emergency_alarm_scr);
                        
                        break;
                    default:
                        break;
                }
            }
        }

        lv_timer_handler(); /* LVGL定时器 */
        vTaskDelay(5);
    }
}

//语音触发函数
void voice_trigger_task(void *pvParameters)
{
    uint8_t nrf24l01_cmd;  // 用于接收NRF24L01数据
    QueueData_t queue_data; // 用于接收队列数据
    
    while (1)
    { 
        
        /* 检查是否有有效的语音触发数据 */
        if (voice_trigger_is_valid())
        {
            
            /* 封装语音触发数据 */
            queue_data.type = DATA_TYPE_VOICE_TRIGGER;
            queue_data.data = voice_trigger_get_id();
            
            /* 发送到消息队列 */
            if (g_voice_trigger_queue != NULL)
            {
               
                xQueueSend(g_voice_trigger_queue, &queue_data, pdMS_TO_TICKS(100));
            }
            
            /* 清除触发状态，等待下一次触发 */
            voice_trigger_clear();
        }

        //接收队列数据 - 只处理紧急报警类型
        if (xQueuePeek(g_voice_trigger_queue, &queue_data, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            // 只处理紧急报警类型的数据
            if (queue_data.type == DATA_TYPE_EMERGENCY_ALARM && queue_data.data == 1)
            {
                xQueueReceive(g_voice_trigger_queue, &queue_data, 0);
                uint8_t send_data[] = {0xAA, 0x55, 0x01, 0x55, 0xAA};
                extern UART_HandleTypeDef g_voice_uart_handle;
                HAL_UART_Transmit(&g_voice_uart_handle, send_data, sizeof(send_data), 100);
            }
        }

        
        /* 短暂延时，避免占用过多CPU资源 */
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}



//医嘱语音模块任务
void voice_task(void *pvParameters)
{
    VoiceCom_t cmd;  /* 定义一个语音命令变量，用来存储从队列收到的指令 */
    MedicalReminderData_t medical_cmd;  /* 医疗提醒命令变量 */
    BaseType_t xStatus;
    

    
    /* FreeRTOS 任务必须写死循环，否则任务执行一次就结束了 */
    while (1)
    { 
        /* 从消息队列接收命令 - 使用短超时以便轮询多个队列 */
        xStatus = xQueueReceive(g_voice_queue, &cmd, pdMS_TO_TICKS(10));
        if (xStatus == pdTRUE)
        {
            /* 解析收到的命令，执行对应操作 */
            switch (cmd.command)
            {
            case 1:                            // 命令=1：打开语音模块
                voice_on();  // 调用语音模块开的函数
                break;
            default:  // 其他命令：不执行任何操作
                break;
            }
        }

        /* 监听 Medical Reminder 队列 - 使用正确的结构体地址 */
        xStatus = xQueueReceive(g_medical_reminder_queue, &medical_cmd, pdMS_TO_TICKS(10));
        if (xStatus == pdTRUE)
        {
            /* 解析医疗提醒命令 */
            switch (medical_cmd.command)
            {
                // 设置提醒时间
            case 1:{
                 /* 计算总延时时间（毫秒） */
                uint32_t delay_times_ms = (medical_cmd.hours * 3600 + medical_cmd.minutes * 60) * 1000;
                
                /* 使用分段延时，避免单次延时过长 */
                while (delay_times_ms > 0)
                {
                    /* 每次最多延时1000ms，这样可以保持对其他命令的响应 */
                    uint32_t step_ms = (delay_times_ms > 1000) ? 1000 : delay_times_ms;
                    
                    /* 使用队列接收实现带超时的等待，同时监听新命令 */
                    xStatus = xQueueReceive(g_medical_reminder_queue, &medical_cmd, pdMS_TO_TICKS(step_ms));
                    if (xStatus == pdTRUE)
                    {
                        /* 收到新命令，处理后继续延时 */
                        switch (medical_cmd.command)
                        {
                        case 1:  // 新的提醒时间设置
                            delay_times_ms = (medical_cmd.hours * 3600 + medical_cmd.minutes * 60) * 1000;
                            continue;  // 重新开始延时
                        case 2:  // 启动录音
                            voice_record_start();
                            
                            break;
                        case 3:  // 停止录音
                            voice_record_stop();
                            
                            break;
                        default:
                            break;
                        }
                    }
                    
                    /* 减少剩余延时（无论是否收到命令都减少） */
                    delay_times_ms -= step_ms;
                }
                
                /* 延时完成，触发播报 */
                do
                {
                    voice_off();
                    voice_on();
                } while (0);
                
                
                
                

                break;
            }  
                
            case 2:  // 启动录音
                voice_record_start();
                
                
                break;
            case 3:  // 停止录音
                voice_record_stop();
               
                
                break;
            default:
                break;
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**
 * @brief  点滴状态任务
 * @detail 采用事件标志组控制任务运行状态：
 *         - 未激活时：任务处于阻塞态，不占用CPU资源
 *         - 激活时：执行NRF24L01数据接收任务
 *         - 退出界面时：清除标志位，任务重新进入阻塞态
 * @param  pvParameters: 任务参数（未使用）
 * @return 无
 */
void drip_task(void *pvParameters)
{
    (void)pvParameters;
    EventBits_t uxBits;  /* 用于存储事件标志组等待结果 */

    while (1)
    {
        /* 阻塞等待DRIP_STATUS_ACTIVE标志位被置位（portMAX_DELAY表示无限等待） */
        /* 参数说明：
         *   g_drip_event_group: 事件标志组句柄
         *   DRIP_STATUS_ACTIVE: 等待的标志位
         *   pdFALSE: 不自动清除标志位
         *   pdFALSE: 满足任一标志位即可返回（OR逻辑）
         *   portMAX_DELAY: 无限等待直到标志位置位
         */
        uxBits = xEventGroupWaitBits(g_drip_event_group,
                                     DRIP_STATUS_ACTIVE,
                                     pdFALSE,
                                     pdFALSE,
                                     portMAX_DELAY);

        /* 检查是否成功获取到激活标志 */
        if (uxBits & DRIP_STATUS_ACTIVE)
        {
            /* 进入工作循环：持续执行直到标志位被清除（用户退出点滴状态界面） */
            while (xEventGroupGetBits(g_drip_event_group) & DRIP_STATUS_ACTIVE)
            {
                /* 执行NRF24L01数据接收 */
                if (NRF24L01_Receive() == 1)
                {
                    /* 更新点滴状态：NRF24L01_RxPacket[0]表示状态 */
                    g_drip_status = NRF24L01_RxPacket[0];
                    /* 更新点滴滴速：NRF24L01_RxPacket[1]表示滴速 */
                    g_drip_rate = NRF24L01_RxPacket[1];
                }
                
                /* 10ms延时，降低CPU占用率 */
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            /* 标志位被清除，退出工作循环 */
            /* 添加短暂延时，确保UI已经完全切换完成 */
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

static void command_trim_text(char *str)
{
    char *start;
    int len;

    if (str == NULL)
    {
        return;
    }

    start = str;
    while ((*start == ' ') || (*start == '\t'))
    {
        start++;
    }

    if (start != str)
    {
        memmove(str, start, strlen(start) + 1U);
    }

    len = strlen(str);
    while (len > 0 &&
           (str[len - 1] == '\r' ||
            str[len - 1] == '\n' ||
            str[len - 1] == ' ' ||
            str[len - 1] == '\t'))
    {
        str[len - 1] = '\0';
        len--;
    }
}

static uint8_t motor_command_from_text(char *str, MotorCom_t *motor_cmd)
{
    int len;

    if ((str == NULL) || (motor_cmd == NULL))
    {
        return 0;
    }

    len = strlen(str);
    while (len > 0 &&
           (str[len - 1] == '\r' ||
            str[len - 1] == '\n' ||
            str[len - 1] == ' '))
    {
        str[len - 1] = '\0';
        len--;
    }

    memset(motor_cmd, 0, sizeof(*motor_cmd));

    if (strcmp(str, "forward") == 0)
    {
        motor_cmd->command = 2;
        motor_cmd->speed_l = 20;
        motor_cmd->speed_r = 20;
    }
    else if (strcmp(str, "back") == 0)
    {
        motor_cmd->command = 2;
        motor_cmd->speed_l = -20;
        motor_cmd->speed_r = -20;
    }
    else if (strcmp(str, "left") == 0)
    {
        motor_cmd->command = 2;
        motor_cmd->speed_l = -15;
        motor_cmd->speed_r = 15;
    }
    else if (strcmp(str, "right") == 0)
    {
        motor_cmd->command = 2;
        motor_cmd->speed_l = 15;
        motor_cmd->speed_r = -15;
    }
    else if (strcmp(str, "stop") == 0)
    {
        motor_cmd->command = 1;
    }
    else
    {
        return 0;
    }

    return 1;
}

static void command_dispatch_uart4(void)
{
    Uart4Data_t uart_data;
    MotorCom_t motor_cmd;

    while (xQueueReceive(g_uart4_queue, &uart_data, 0) == pdTRUE)
    {
        uart_data.data[sizeof(uart_data.data) - 1] = '\0';
        command_trim_text(uart_data.data);

        if (fixed_route_command_from_text(uart_data.data) != 0)
        {
            continue;
        }

        if (motor_command_from_text(uart_data.data, &motor_cmd) != 0)
        {
            if ((fixed_route_is_running() != 0) && (motor_cmd.command != 1))
            {
                usart4_send_string("Route is running, send route_stop or stop first\r\n");
                continue;
            }

            if (motor_cmd.command == 1)
            {
                fixed_route_request_stop();
            }

            if (xQueueSend(g_stepmotor_queue, &motor_cmd, pdMS_TO_TICKS(20)) != pdTRUE)
            {
                printf("Failed to send UART command to motor queue!\r\n");
            }
        }
        else
        {
            printf("Unknown UART4 command: '%s'\r\n", uart_data.data);
        }
    }
}

static void command_send_voice_frame(uint8_t voice_id)
{
    uint8_t send_data[] = {0xAA, 0x55, voice_id, 0x55, 0xAA};
    extern UART_HandleTypeDef g_voice_uart_handle;

    HAL_UART_Transmit(&g_voice_uart_handle, send_data, sizeof(send_data), 100);
}

static void command_dispatch_voice_trigger(void)
{
    // uint8_t nrf24l01_cmd;  // 用于接收NRF24L01数据  
    // QueueData_t queue_data; // 用于接收队列数据
        
    //     /* 检查是否有有效的语音触发数据 */
    //     if (voice_trigger_is_valid())
    //     {
            
    //         /* 封装语音触发数据 */
    //         queue_data.type = DATA_TYPE_VOICE_TRIGGER;
    //         queue_data.data = voice_trigger_get_id();
            
    //         /* 发送到消息队列 */
    //         if (g_voice_trigger_queue != NULL)
    //         {
               
    //             xQueueSend(g_voice_trigger_queue, &queue_data, pdMS_TO_TICKS(100));
    //         }
            
    //         /* 清除触发状态，等待下一次触发 */
    //         voice_trigger_clear();
    //     }

    //     //接收队列数据 - 只处理紧急报警类型
    //     if (xQueuePeek(g_voice_trigger_queue, &queue_data, pdMS_TO_TICKS(100)) == pdTRUE)
    //     {
    //         // 只处理紧急报警类型的数据
    //         if (queue_data.type == DATA_TYPE_EMERGENCY_ALARM && queue_data.data == 1)
    //         {
    //             xQueueReceive(g_voice_trigger_queue, &queue_data, 0);
    //             uint8_t send_data[] = {0xAA, 0x55, 0x01, 0x55, 0xAA};
    //             extern UART_HandleTypeDef g_voice_uart_handle;
    //             HAL_UART_Transmit(&g_voice_uart_handle, send_data, sizeof(send_data), 100);
    //         }
    //     }

        
    //     /* 短暂延时，避免占用过多CPU资源 */
    //     vTaskDelay(pdMS_TO_TICKS(100));
}

static void command_dispatch_nrf24l01(void)
{
    if (NRF24L01_Receive() == 1)
    {
        if (DRIPTask_Handler != NULL)
        {
            xTaskNotifyGive(DRIPTask_Handler);
        }
        
        switch (NRF24L01_RxPacket[0])
        {
        case 0:
            command_send_voice_frame(0x01U);
            break;

        case 1:
            command_send_voice_frame(0x02U);
            break;

        case 2:
            command_send_voice_frame(0x03U);
            break;

        case 3:
            command_send_voice_frame(0x04U);
            break;

        default:
            break;
        }
    }
}

static void hcsr04_timer_callback(TimerHandle_t xTimer)
{
    g_hcsr04_last_distance = HCSR04_GetValue();
}

static void command_dispatch_hcsr04(void)
{
    static uint8_t timer_initialized = 0;

    if (timer_initialized == 0)
    {
        g_hcsr04_timer = xTimerCreate(
            "hcsr04_timer",
            pdMS_TO_TICKS(100),
            pdTRUE,
            NULL,
            hcsr04_timer_callback
        );

        if (g_hcsr04_timer != NULL)
        {
            xTimerStart(g_hcsr04_timer, 0);
            timer_initialized = 1;
        }
    }

    //测试超声波是否能使用
    NRF24L01_TxPacket[0] = (uint8_t)g_hcsr04_last_distance;

    if (NRF24L01_Send() == 1)
    {
        LED0(0);
    }
}
/**
 * @brief       command_dispatch_task - UART4、语音、NRF24L01 输入处理任务
 * @param       pvParameters : 任务参数
 * @retval      �?
 */
void command_dispatch_task(void *pvParameters)
{
    (void)pvParameters;

    voice_init();

    vTaskDelay(pdMS_TO_TICKS(1000));
    usart4_send_string("=== UART4 Test Started ===\r\n");
    usart4_send_string("Commands: forward, back, left, right, stop\r\n");
    usart4_send_string("Route: route_start, route_stop, route_status\r\n");

    while (1)
    {
        command_dispatch_uart4();
        command_dispatch_voice_trigger();
        command_dispatch_nrf24l01();
        command_dispatch_hcsr04();

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/**
 * @brief 固定路线任务函数 - 控制机器人按照预定义的路线自动运�?
 * 
 * 此任务负责管理机器人的自动导航过程，包括�?
 * 1. 处理开�?停止请求
 * 2. 执行预定义的路线段（直行、转向、等待）
 * 3. 监控执行状态并报告进度
 * 4. 处理超时和错误情�?
 * 
 * 路线由多个段组成，每段可以是直行、转向或等待操作�?
 * 任务通过 FreeRTOS 消息队列与主程序通信，接收开�?停止命令�?
 * 
 * @param pvParameters 未使用的参数（FreeRTOS 任务标准参数�?
 */
void fixed_route_task(void *pvParameters)
{
    /*
     * 固定路线任务的职责：
     *   1. 接收 route_start / route_stop 请求�?
     *   2. 启动 fixed_route_planner 模块�?
     *   3. 每个控制周期读取最新里程计位姿�?
     *   4. 调用 fixed_route_planner_update() 得到动作和左右轮速度�?
     *   5. 把速度命令发给 stepmotor_task�?
     *
     * 注意：真正的路径算法不在这里，这里只是“任务调�?+ 电机命令桥接”�?
     */
    uint8_t active = 0;
    uint8_t segment_index = 0;
    uint8_t route_error = 0;
    FixedRoutePlanner_t planner;
    FixedRoutePlannerConfig_t planner_cfg;
    FixedRoutePlannerPose_t planner_pose;
    FixedRoutePlannerOutput_t planner_out;
    InertialNavPose_t pose;
    TickType_t route_start_tick = 0;
    TickType_t last_update_tick = 0;
    TickType_t last_report_tick = 0;
    TickType_t last_ai_tick = 0;
    TickType_t last_ai_data_tick = 0;
    TickType_t blocked_start_tick = 0;
    TickType_t now_tick;
    uint32_t dt_ms;
    uint8_t blocked_suspect_latched = 0;
    float ai_input[8];
    float ai_score = 0.0f;
    uint8_t ai_result = ROBOT_AI_RESULT_NOT_READY;
    char buffer[192];

    (void)pvParameters;
    memset(&pose, 0, sizeof(pose));
    memset(&planner, 0, sizeof(planner));
    memset(&planner_pose, 0, sizeof(planner_pose));
    memset(&planner_out, 0, sizeof(planner_out));

    fixed_route_planner_default_config(&planner_cfg);

    /* 初始化路线运行状态：未运行、段�?0、无错误�?*/
    fixed_route_set_state(0, 0, 0);

    while (1)
    {
        now_tick = xTaskGetTickCount();

        if (fixed_route_take_stop_request() !=0)
        { 
            /*
             * 收到停止请求�?
             * 立即给电机发停止命令，并把任务状态切回空闲�?
             */
            fixed_route_send_stop_command();
            active = 0;
            route_error = 0;
            blocked_start_tick = 0;
            blocked_suspect_latched = 0;
            fixed_route_set_state(0, segment_index, 0);
            usart4_send_string("Route stopped\r\n");
        }

        if (fixed_route_take_start_request() != 0)
        {
            /*
             * 收到开始请求：
             * 先停车，防止上一条手动命令或旧路线还在运动�?
             */
            fixed_route_send_stop_command();

            if (fixed_route_wait_nav_ready(&pose) == 0)
            {
                /* 里程�?IMU 没准备好，不能启动路径规划�?*/
                active = 0;
                route_error = 1;
                fixed_route_set_state(0, 0, route_error);
                usart4_send_string("Route start failed: navigation or JY61P not ready\r\n");
            }
            else
            {
                /* 把当前里程计位姿转换成规划器位姿为本次路，作线起点�?*/
                fixed_route_pose_from_nav(&pose, &planner_pose);

                if (fixed_route_planner_start(&planner,
                                              &planner_cfg,
                                              g_fixed_route_plan,
                                              FIXED_ROUTE_LEG_COUNT,
                                              &planner_pose) == 0)
                {
                    /* 路线表或参数非法时会走到这里�?*/
                    active = 0;
                    route_error = 5;
                    fixed_route_set_state(0, 0, route_error);
                    usart4_send_string("Route start failed: planner init failed\r\n");
                }
                else
                {
                    /*
                     * 规划器启动成功�?
                     * planner.points[] 里已经生成了本次路线的全部路径点�?
                     */
                    active = 1;
                    route_error = 0;
                    segment_index = 0;
                    route_start_tick = now_tick;
                    last_update_tick = now_tick;
                    last_report_tick = now_tick;
                    last_ai_tick = now_tick;
                    last_ai_data_tick = now_tick;
                    blocked_start_tick = 0;
                    blocked_suspect_latched = 0;
                    fixed_route_set_state(1, segment_index, 0);

                }
            }
        }

        if (active == 0)
        {
            /* 空闲时只低频循环等待命令�?*/
            vTaskDelay(pdMS_TO_TICKS(FIXED_ROUTE_LOOP_MS));
            continue;
        }

        /*
         * 计算本次控制周期 dt�?
         * planner 用它累计终点稳定等待时间�?
         */
        dt_ms = (uint32_t)((now_tick - last_update_tick) * portTICK_PERIOD_MS);
        if (dt_ms == 0U)
        {
            dt_ms = FIXED_ROUTE_LOOP_MS;
        }
        last_update_tick = now_tick;

        if ((FIXED_ROUTE_TOTAL_TIMEOUT_MS > 0U) &&
            ((now_tick - route_start_tick) > pdMS_TO_TICKS(FIXED_ROUTE_TOTAL_TIMEOUT_MS)))
        {
            /* 总路线超时保护，避免异常情况下电机一直跑�?*/
            fixed_route_send_stop_command();
            active = 0;
            route_error = 4;
            fixed_route_set_state(0, segment_index, route_error);
            usart4_send_string("Route aborted: total timeout\r\n");
            vTaskDelay(pdMS_TO_TICKS(FIXED_ROUTE_LOOP_MS));
            continue;
        }

        if (lvgl_demo_get_latest_nav_pose(&pose) == 0)
        {
            /* 运行中拿不到有效位姿，立刻停车�?*/
            fixed_route_send_stop_command();
            active = 0;
            route_error = 2;
            fixed_route_set_state(0, segment_index, route_error);
            usart4_send_string("Route aborted: navigation pose invalid\r\n");
            vTaskDelay(pdMS_TO_TICKS(FIXED_ROUTE_LOOP_MS));
            continue;
        }

        /* 把最新里程计位姿交给路径规划器�?*/
        fixed_route_pose_from_nav(&pose, &planner_pose);

        /*
         * 核心调用：路径规划器根据当前位姿，输出本周期应该执行的动作�?
         * planner_out.action 决定后面是继续跑、原地转、停车等待，还是完成�?
         */
        if (fixed_route_planner_update(&planner, &planner_pose, dt_ms, &planner_out) == 0)
        {
            /* update 返回 0 表示规划器状态异常或参数无效�?*/
            fixed_route_send_stop_command();
            active = 0;
            route_error = 5;
            fixed_route_set_state(0, segment_index, route_error);
            usart4_send_string("Route aborted: planner update failed\r\n");
            vTaskDelay(pdMS_TO_TICKS(FIXED_ROUTE_LOOP_MS));
            continue;
        }

        segment_index = planner_out.segment_index;

        if (((planner_out.action == FIXED_ROUTE_PLANNER_ACTION_TRACK) ||	
             (planner_out.action == FIXED_ROUTE_PLANNER_ACTION_ROTATE)) &&
            ((now_tick - last_ai_data_tick) >= pdMS_TO_TICKS(ROUTE_AI_DATA_LOG_INTERVAL_MS)))
        {
            snprintf(buffer, sizeof(buffer),
                     "AI_DATA x=%.1f y=%.1f h=%.2f yaw_err=%.2f L=%d R=%d remain=%.0f goal=%.0f label=0\r\n",
                     pose.x_mm,
                     pose.y_mm,
                     pose.heading_deg,
                     planner_out.heading_error_deg,
                     planner_out.left_speed,
                     planner_out.right_speed,
                     planner_out.remaining_mm,
                     planner_out.goal_distance_mm);
            usart4_send_string(buffer);
            printf("%s", buffer);
            last_ai_data_tick = now_tick;
        }

        if ((planner_out.action == FIXED_ROUTE_PLANNER_ACTION_TRACK) &&
            (((planner_out.left_speed > 0) && (planner_out.right_speed > 0)) ||
             ((planner_out.left_speed < 0) && (planner_out.right_speed < 0))))
        {
            if (absf_local(planner_out.heading_error_deg) >= ROUTE_BLOCKED_YAW_ERR_DEG)
            {
                if (blocked_start_tick == 0)
                {
                    blocked_start_tick = now_tick;
                }

                if ((blocked_suspect_latched == 0U) &&
                    ((now_tick - blocked_start_tick) >= pdMS_TO_TICKS(ROUTE_BLOCKED_CONFIRM_MS)))
                {
                    blocked_suspect_latched = 1U;
                    snprintf(buffer, sizeof(buffer),
                             "BLOCKED_SUSPECT yaw_err=%.2f threshold=%.2f x=%.1f y=%.1f h=%.2f L=%d R=%d\r\n",
                             planner_out.heading_error_deg,
                             ROUTE_BLOCKED_YAW_ERR_DEG,
                             pose.x_mm,
                             pose.y_mm,
                             pose.heading_deg,
                             planner_out.left_speed,
                             planner_out.right_speed);
                    usart4_send_string(buffer);
                    printf("%s", buffer);

                    if (ROUTE_BLOCKED_STOP_ON_SUSPECT != 0U)
                    {
                        fixed_route_send_stop_command();
                        active = 0;
                        route_error = 7;
                        fixed_route_set_state(0, segment_index, route_error);
                        usart4_send_string("Route aborted: blocked suspect detected\r\n");
                        vTaskDelay(pdMS_TO_TICKS(FIXED_ROUTE_LOOP_MS));
                        continue;
                    }
                }
            }
            else if (absf_local(planner_out.heading_error_deg) <= ROUTE_BLOCKED_CLEAR_YAW_ERR_DEG)
            {
                blocked_start_tick = 0;
                blocked_suspect_latched = 0U;
            }
        }
        else
        {
            blocked_start_tick = 0;
            blocked_suspect_latched = 0U;
        }

        if (((now_tick - route_start_tick) >= pdMS_TO_TICKS(ROUTE_AI_WARMUP_MS)) &&
            ((now_tick - last_ai_tick) >= pdMS_TO_TICKS(ROUTE_AI_MONITOR_INTERVAL_MS)) &&
            (ROUTE_AI_ENABLE != 0U) &&
            (planner_out.action == FIXED_ROUTE_PLANNER_ACTION_TRACK) &&
            (planner_out.heading_error_deg <= ROUTE_AI_MAX_TRACK_YAW_ERR_DEG) &&
            (planner_out.heading_error_deg >= -ROUTE_AI_MAX_TRACK_YAW_ERR_DEG) &&
            (((planner_out.left_speed > 0) && (planner_out.right_speed > 0)) ||
             ((planner_out.left_speed < 0) && (planner_out.right_speed < 0))))
        {
            ai_input[0] = pose.x_mm;
            ai_input[1] = pose.y_mm;
            ai_input[2] = pose.heading_deg;
            ai_input[3] = planner_out.heading_error_deg;
            ai_input[4] = (float)planner_out.left_speed;
            ai_input[5] = (float)planner_out.right_speed;
            /*
             * 当前第一版模型来�?NAV + motor command 日志，训练时没有 remaining/goal�?
             * 先保持这两个输入�?0，等重新采集 AI_DATA 后再改为真实距离�?
             */
            ai_input[6] = 0.0f;
            ai_input[7] = 0.0f;

            ai_result = robot_ai_predict(ai_input, &ai_score);
            snprintf(buffer, sizeof(buffer),
                     "AI %s score=%.5f threshold=%.5f x=%.1f y=%.1f h=%.2f yaw_err=%.2f L=%d R=%d\r\n",
                     robot_ai_result_text(ai_result),
                     ai_score,
                     robot_ai_threshold(),
                     pose.x_mm,
                     pose.y_mm,
                     pose.heading_deg,
                     planner_out.heading_error_deg,
                     planner_out.left_speed,
                     planner_out.right_speed);
            usart4_send_string(buffer);
            printf("%s", buffer);
            last_ai_tick = now_tick;

            if ((ROUTE_AI_STOP_ON_ABNORMAL != 0U) &&
                (ai_result == ROBOT_AI_RESULT_ABNORMAL))
            {
                fixed_route_send_stop_command();
                active = 0;
                route_error = 6;
                fixed_route_set_state(0, segment_index, route_error);
                usart4_send_string("Route aborted: AI abnormal detected\r\n");
                vTaskDelay(pdMS_TO_TICKS(FIXED_ROUTE_LOOP_MS));
                continue;
            }
        }

        if (planner_out.action == FIXED_ROUTE_PLANNER_ACTION_COMPLETE)
        {
            /* 路线完成：停车，并把状态设置为完成�?*/
            fixed_route_send_stop_command();
            active = 0;
            segment_index = FIXED_ROUTE_LEG_COUNT;
            fixed_route_set_state(0, segment_index, 0);
            snprintf(buffer, sizeof(buffer),
                     "Route complete: X=%.1f Y=%.1f H=%.2f\r\n",
                     pose.x_mm, pose.y_mm, pose.heading_deg);
            usart4_send_string(buffer);
        }
        else if (planner_out.action == FIXED_ROUTE_PLANNER_ACTION_STOP)
        {
            /*
             * 已经到终点附近，规划器要求停车等待稳定�?
             * 等待时间�?planner 内部累计，达到后会输�?COMPLETE�?
             */
            fixed_route_send_stop_command();
            fixed_route_set_state(1, segment_index, 0);
        }
        else
        {
            /*
             * TRACK �?ROTATE 都会给出左右轮速度�?
             * TRACK：左右轮通常同向，只是速度不同�?
             * ROTATE：左右轮一正一反，实现原地转向�?
             */
            if (fixed_route_send_motor_command(planner_out.left_speed,
                                               planner_out.right_speed,
                                               planner_out.desired_yaw_deg,
                                               0U) == 0)
            {
                fixed_route_send_stop_command();
                active = 0;
                route_error = 3;
                fixed_route_set_state(0, segment_index, route_error);
                usart4_send_string("Route aborted: motor queue send failed\r\n");
            }
            else
            {
                fixed_route_set_state(1, segment_index, 0);
            }
        }

        if ((active != 0) &&
            ((now_tick - last_report_tick) >= pdMS_TO_TICKS(1000)))
        {
            /*
             * �?1 秒输出一次调试信息：
             *   seg：当前路线段�?
             *   goal：到终点直线距离�?
             *   remain：沿路径剩余距离�?
             *   yaw_err：车头到目标方向的误差；
             *   look：当前前视点�?
             *   L/R：左右轮速度�?
             *   k：曲率�?
             */
            snprintf(buffer, sizeof(buffer),
                     "Route %s seg=%u/%u goal=%.0fmm remain=%.0fmm H=%.2f yaw_err=%.2f look=(%.0f,%.0f) L=%d R=%d k=%.5f\r\n",
                     fixed_route_action_text(planner_out.action),
                     (unsigned int)(segment_index + 1U),
                     (unsigned int)FIXED_ROUTE_LEG_COUNT,
                     planner_out.goal_distance_mm,
                     planner_out.remaining_mm,
                     pose.heading_deg,
                     planner_out.heading_error_deg,
                     planner_out.lookahead.x_mm,
                     planner_out.lookahead.y_mm,
                     planner_out.left_speed,
                     planner_out.right_speed,
                     planner_out.curvature);
            usart4_send_string(buffer);
            last_report_tick = now_tick;
        }

        vTaskDelay(pdMS_TO_TICKS(FIXED_ROUTE_LOOP_MS));
    }
}

/* 步进电机控制和里程计更新任务�?*/
void stepmotor_task(void *pvParameters)
{
    MotorCom_t cmd;
    InertialNav_t nav;
    InertialNavConfig_t nav_cfg;
    InertialNavPose_t nav_pose;
    uint8_t in_speed_mode = 0;
    uint8_t use_yaw_pid = 0;
    float current_yaw = 0.0f;
    float target_yaw = 0.0f;
    float nav_dt = 0.02f;
    int64_t left_pulses = 0;
    int64_t right_pulses = 0;
    int16_t base_left = 0;
    int16_t base_right = 0;
    int16_t aleft = 0;
    int16_t aright = 0;
    int pid_out = 0;
    TickType_t last_debug_tick = 0;
    TickType_t last_cmd_debug_tick = 0;
    TickType_t last_nav_tick;
    TickType_t now_tick;
    memset(&cmd, 0, sizeof(cmd));

    printf("Stepmotor task starting...\r\n");

    stepmotor_init();
    stepmotor_enable();
    stepmotor_reset_side_pulses();

    /*
     * 惯性导航参数配置区�?
     * 你以后主要改这里�?
     * 1. wheel_diameter_mm：轮胎直径，已按你的 125mm 填好�?
     * 2. track_width_mm：左右轮中心距离，必须按实车测量�?
     * 3. pulses_per_rev：轮子转一圈对应脉冲数，当前来自步进电机细分配置�?
     * 4. left/right_pulse_sign：前进时坐标反向就把对应侧改�?-1�?
     */
    inertial_nav_default_config(&nav_cfg);
    nav_cfg.wheel_diameter_mm = 125.3f;
    nav_cfg.track_width_mm = 270.2f;
    nav_cfg.pulses_per_rev = (float)STEPMOTOR_PULSES_PER_REV;
    nav_cfg.left_pulse_sign = 1;
    nav_cfg.right_pulse_sign = 1;
    inertial_nav_init(&nav, &nav_cfg);

    /* 设置导航原点：开机位置为 (0,0)，初始航向为 0 度�?*/
    inertial_nav_reset_pose(&nav, 0.0f, 0.0f, 0.0f);
    last_nav_tick = xTaskGetTickCount();

    printf("Stepmotor initialized and enabled\r\n");

    while (1)
    {
        current_yaw = lvgl_demo_get_latest_yaw();

        /* �?FreeRTOS tick 计算真实周期，避免任务延迟波动影响速度/距离估算�?*/
        now_tick = xTaskGetTickCount();
        nav_dt = (float)(now_tick - last_nav_tick) * portTICK_PERIOD_MS / 1000.0f;
        if (nav_dt < 0.001f)
        {
            nav_dt = 0.001f;
        }
        last_nav_tick = now_tick;

        if (xQueueReceive(g_stepmotor_queue, &cmd, pdMS_TO_TICKS(10)) == pdTRUE)
        {
            if ((now_tick - last_cmd_debug_tick) >= pdMS_TO_TICKS(500))
            {
                printf("Motor task received command: %d, speed_l=%d, speed_r=%d, target_yaw=%.2f, use_pid=%d\r\n",
                       cmd.command, cmd.speed_l, cmd.speed_r, cmd.target_yaw, cmd.use_yaw_pid);
                last_cmd_debug_tick = now_tick;
            }

            switch (cmd.command)
            {
            case 1:
                printf("Executing STOP command\r\n");

                stepmotor_stop_all();
                g_motor_running = 0;
                in_speed_mode = 0;
                use_yaw_pid = 0;
                pid_angle2_reset();

                printf("Motor stopped, status cleared\r\n");

                break;

            case 2:                         
                if ((now_tick - last_cmd_debug_tick) >= pdMS_TO_TICKS(500))
                {
                    printf("Setting motor speeds: left=%d, right=%d\r\n", cmd.speed_l, cmd.speed_r);
                    last_cmd_debug_tick = now_tick;
                }
                stepmotor_enable();

                g_motor_running = 1;
                in_speed_mode = 1;
                base_left = clamp_motor_speed(cmd.speed_l);
                base_right = clamp_motor_speed(cmd.speed_r);
                /*
                 * 路线任务会高频发送速度命令，如果每次收到命令都清空 PID�?
                 * PID 的积�?微分历史就永远积累不起来，陀螺仪闭环会变弱�?
                 * 所以这里只在刚进入 PID 模式，或者目标航向明显变化时才复�?PID�?
                 */
                if ((cmd.use_yaw_pid != 0U) &&
                    ((use_yaw_pid == 0U) || (yaw_target_changed(target_yaw, cmd.target_yaw) != 0U)))
                {
                    pid_angle2_reset();
                }
                else if (cmd.use_yaw_pid == 0U)
                {
                    pid_angle2_reset();
                }

                target_yaw = cmd.target_yaw;
                use_yaw_pid = cmd.use_yaw_pid;
                break;

            default:
                printf("Unknown command type: %d\r\n", cmd.command);
                break;
            }
        }

        if (in_speed_mode)
        {
            /* 行驶时用 yaw PID 修正左右轮速度，使机器人尽量保持目标航向�?*/
            if (use_yaw_pid)
            {
                if (motor_is_rotate_mode(base_left, base_right) != 0U)
                {
                    float yaw_err = normalize_yaw_error(target_yaw - current_yaw);
                    int16_t rotate_speed;

                    /*
                     * 原地转向时，直接用陀螺仪 PID 生成转向速度�?
                     * 越接近目标角度，PID 输出越小，这样比固定最小转速更不容易转过头�?
                     */
                    pid_out = clamp_rotate_pid_output(pid_angle2(target_yaw, current_yaw));
                    rotate_speed = (pid_out < 0) ? (int16_t)(-pid_out) : (int16_t)pid_out;

                    if ((yaw_err < PID_DEAD_ZONE) && (yaw_err > -PID_DEAD_ZONE))
                    {
                        aleft = 0;
                        aright = 0;
                    }
                    else
                    {
                        if (rotate_speed < MOTOR_MIN_RUN_SPEED)
                        {
                            rotate_speed = MOTOR_MIN_RUN_SPEED;
                        }

                        if (yaw_err >= 0.0f)
                        {
                            aleft = (int16_t)(-rotate_speed);
                            aright = rotate_speed;
                        }
                        else
                        {
                            aleft = rotate_speed;
                            aright = (int16_t)(-rotate_speed);
                        }
                    }
                }
                else
                {
                    pid_out = pid_angle2(target_yaw, current_yaw);
                    pid_out = clamp_drive_pid_output(pid_out, base_left, base_right);
                    aleft = clamp_motor_speed(base_left - pid_out);
                    aright = clamp_motor_speed(base_right + pid_out);
                }
            }
            else
            {
                pid_out = 0;
                aleft = base_left;
                aright = base_right;
            }
            stepmotor_move_speed(aleft, aright);

        }
        else
        {
            stepmotor_update_pulses();
        }

        /*
         * 导航主流程：
         * 1. 根据当前 PWM 频率�?dt 累计左右轮脉冲�?
         * 2. 取出左右轮累计脉冲�?
         * 3. 用左右轮脉冲 + JY61P yaw 更新 x/y/heading�?
         * 4. 保存最新位姿，其他界面/任务可通过 lvgl_demo_get_latest_nav_pose() 读取�?
         */
        stepmotor_odometry_update(nav_dt);
        stepmotor_get_side_pulses(&left_pulses, &right_pulses);
        inertial_nav_update(&nav, left_pulses, right_pulses, current_yaw, g_latest_imu_valid, nav_dt);
        inertial_nav_get_pose(&nav, &nav_pose);
        lvgl_demo_set_latest_nav_pose(&nav_pose);

        if ((now_tick - last_debug_tick) >= pdMS_TO_TICKS(500))
        {
            printf("NAV X=%.1fmm Y=%.1fmm H=%.2fdeg L=%ld R=%ld\r\n",
                   nav_pose.x_mm, nav_pose.y_mm, nav_pose.heading_deg,
                   (long)nav_pose.left_pulses, (long)nav_pose.right_pulses);
            last_debug_tick = now_tick;
        }
        
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/**
 * @brief       jy61p_task - JY61P数据采集和发送任�?
 * @param       pvParameters : 任务参数
 * @retval      �?
 */
void jy61p_task(void *pvParameters)
{
    uint8_t init_status;
    JY61P_Angle_t angles;
    JY61P_Accel_t accel;
    JY61P_Gyro_t gyro;
    float imu_ai_input[9];
    float imu_ai_score = 0.0f;
    uint8_t imu_ai_result = ROBOT_AI_RESULT_NOT_READY;
    char send_buffer[192];
    TickType_t current_tick;
    TickType_t last_wake_time;
    TickType_t last_uart_send_tick;
    uint8_t fail_count = 0;

    (void)pvParameters;

    init_status = jy61p_init();
    if (init_status != 0)
    {
        printf("JY61P initialization failed!\r\n");
        while (1)
        {
            vTaskDelay(pdMS_TO_TICKS(1000));
            LED1_TOGGLE();
        }
    }

    if (jy61p_check() != 0)
    {
        uint32_t rx_bytes;
        uint32_t accel_frames;
        uint32_t gyro_frames;
        uint32_t angle_frames;
        uint32_t checksum_errors;

        printf("JY61P check failed! Check wiring, baud rate, and GND.\r\n");
        while (1)
        {
            jy61p_get_debug_counts(&rx_bytes,
                                   &accel_frames,
                                   &gyro_frames,
                                   &angle_frames,
                                   &checksum_errors);
            printf("JY61P debug: rx=%lu accel=%lu gyro=%lu angle=%lu checksum_err=%lu\r\n",
                   (unsigned long)rx_bytes,
                   (unsigned long)accel_frames,
                   (unsigned long)gyro_frames,
                   (unsigned long)angle_frames,
                   (unsigned long)checksum_errors);
            vTaskDelay(pdMS_TO_TICKS(1000));
            LED1_TOGGLE();
        }
    }

    printf("JY61P initialization successful!\r\n");

    vTaskDelay(pdMS_TO_TICKS(1000));

    printf("Starting JY61P calibration check...\r\n");

    if (jy61p_calibrate() != 0)
    {
        printf("JY61P calibration failed!\r\n");
    }
    else
    {
        printf("JY61P ready. Keep the module still after power-up for best yaw stability.\r\n");
    }

    vTaskDelay(pdMS_TO_TICKS(500));

    usart4_send_string("=== JY61P IMU Data Started ===\r\n");
    usart4_send_string("Format: IMU_DATA ax ay az gx gy gz roll pitch yaw\r\n");

    current_tick = xTaskGetTickCount();
    last_wake_time = current_tick;
    last_uart_send_tick = current_tick;

    while (1)
    {
        IMUDisplayData_t display_data;
    
        current_tick = xTaskGetTickCount();

        if (jy61p_get_angles_checked(&angles) != 0)
        {
            fail_count++;

            if (fail_count >= 5)
            {
                printf("JY61P data timeout, restarting UART receive...\r\n");
                jy61p_reset();
                fail_count = 0;
            }

            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(20));
            continue;
        }

        fail_count = 0;

        if ((current_tick - last_uart_send_tick) >= pdMS_TO_TICKS(500))
        {
            jy61p_get_accel(&accel);
            jy61p_get_gyro(&gyro);

            snprintf(send_buffer, sizeof(send_buffer),
                     "IMU_DATA ax=%.3f ay=%.3f az=%.3f gx=%.2f gy=%.2f gz=%.2f roll=%.2f pitch=%.2f yaw=%.2f\r\n",
                     accel.ax,
                     accel.ay,
                     accel.az,
                     gyro.gx,
                     gyro.gy,
                     gyro.gz,
                     angles.roll,
                     angles.pitch,
                     angles.yaw);
            usart4_send_string(send_buffer);
            printf("%s", send_buffer);

            imu_ai_input[0] = accel.ax;
            imu_ai_input[1] = accel.ay;
            imu_ai_input[2] = accel.az;
            imu_ai_input[3] = gyro.gx;
            imu_ai_input[4] = gyro.gy;
            imu_ai_input[5] = gyro.gz;
            imu_ai_input[6] = angles.roll;
            imu_ai_input[7] = angles.pitch;
            imu_ai_input[8] = angles.yaw;

            imu_ai_result = robot_ai_predict(imu_ai_input, &imu_ai_score);
            snprintf(send_buffer, sizeof(send_buffer),
                     "IMU_AI %s score=%.5f threshold=%.5f\r\n",
                     robot_ai_result_text(imu_ai_result),
                     imu_ai_score,
                     robot_ai_threshold());
            usart4_send_string(send_buffer);
            printf("%s", send_buffer);

            if ((imu_ai_result == ROBOT_AI_RESULT_ABNORMAL) &&
                (fixed_route_is_running() != 0U))
            {
                fixed_route_request_stop();
                usart4_send_string("Route stop requested: IMU AI abnormal\r\n");
                printf("Route stop requested: IMU AI abnormal\r\n");
            }

            if (imu_motion_fault_detected(&angles, &accel, &gyro) != 0U)
            {
                snprintf(send_buffer, sizeof(send_buffer),
                         "IMU_FAULT ax=%.3f ay=%.3f az=%.3f gx=%.2f gy=%.2f gz=%.2f roll=%.2f pitch=%.2f yaw=%.2f\r\n",
                         accel.ax,
                         accel.ay,
                         accel.az,
                         gyro.gx,
                         gyro.gy,
                         gyro.gz,
                         angles.roll,
                         angles.pitch,
                         angles.yaw);
                usart4_send_string(send_buffer);
                printf("%s", send_buffer);

                if ((IMU_FAULT_STOP_FIXED_ROUTE != 0U) && (fixed_route_is_running() != 0U))
                {
                    fixed_route_request_stop();
                    usart4_send_string("Route stop requested: IMU fault\r\n");
                    printf("Route stop requested: IMU fault\r\n");
                }
            }

            last_uart_send_tick = current_tick;
        }

        display_data.yaw = angles.yaw;
        display_data.pitch = angles.pitch;
        display_data.roll = angles.roll;

        display_data.temperature = jy61p_get_last_temperature();
        display_data.timestamp = current_tick;

        lvgl_demo_set_latest_imu(&display_data);

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(20));
    }
}

/**
 * @brief       FreeRTOS Tick 时钟钩子函数
 * @note        在系统Tick中断中调用，用于LVGL计时
 * @retval      �?
 */
void vApplicationTickHook(void)
{
    lv_tick_inc(portTICK_PERIOD_MS);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    printf("Stack overflow: %s\r\n", pcTaskName);
    taskDISABLE_INTERRUPTS();
    while (1)
    {
    }
}

void vApplicationMallocFailedHook(void)
{
    printf("FreeRTOS malloc failed\r\n");
    taskDISABLE_INTERRUPTS();
    while (1)
    {
    }
}

