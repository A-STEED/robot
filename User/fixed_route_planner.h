#ifndef __FIXED_ROUTE_PLANNER_H
#define __FIXED_ROUTE_PLANNER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * fixed_route_planner.h
 *
 * 四轮差速底盘固定路线规划器。
 *
 * 算法思路（按段执行的航向-距离状态机）：
 *   对每段路线腿 i：
 *     1. ALIGN：用 JY61P yaw PD 控制原地旋转到 legs[i].heading_deg。
 *     2. DRIVE：以 legs[i].speed 直行 legs[i].distance_mm，
 *               期间用 yaw P 修正航向漂移（drive_heading_kp）。
 *        用起点到当前位置的欧氏距离估计里程。
 *   所有段完成后：最终对准 final_yaw_deg → STOP 等待稳定 → COMPLETE。
 *
 * 与上层 lvgl_demo.c 的接口：
 *   start() 启动一次路线，随后每 20ms 调用 update() 获取动作和左右轮速度。
 *   上层只看 action / left_speed / right_speed 三个字段即可驱动电机。
 *   其余字段供串口调试使用。
 */

#define FIXED_ROUTE_PLANNER_MAX_LEGS        8U
#define FIXED_ROUTE_PLANNER_DEFAULT_SPEED   18

/* 二维坐标点，单位 mm。 */
typedef struct {
    float x_mm;
    float y_mm;
} FixedRoutePlannerPoint_t;

/* 上层传入的机器人位姿。 */
typedef struct {
    float x_mm;
    float y_mm;
    float heading_deg;  /* -180 ~ 180 度 */
} FixedRoutePlannerPose_t;

/* 一段路线腿：绝对航向 + 行驶距离 + 速度。 */
typedef struct {
    float heading_deg;   /* 全局航向角，单位度。*/
    float distance_mm;   /* 沿该方向行进的距离，单位 mm。 */
    int16_t speed;       /* 基础速度；填 0 时使用 default_speed。 */
} FixedRoutePlannerLeg_t;

/*
 * 调参参数。
 * 只需关注以下几个：
 *   1. align_tolerance_deg / align_exit_deg：旋转启停阈值，影响转弯精度。
 *   2. drive_heading_kp：直行航向修正强度，太大抖动，太小漂移。
 *   3. slow_zone_mm / goal_tolerance_mm：接近段终点的减速和停止判据。
 *   4. rotate_min/max_speed + rotate_speed_gain：旋转速度曲线。
 */
typedef struct {
    float goal_tolerance_mm;         /* 段终点距离容差，单位 mm。 */
    float align_tolerance_deg;       /* 角度偏差超过此值才原地旋转（进入阈值）。 */
    float align_exit_deg;            /* 角度偏差小于此值才退出旋转（滞回出口）。 */
    float final_yaw_tolerance_deg;   /* 最终停止时的航向容差，单位度。 */
    uint32_t settle_ms;              /* 到达终点后等待稳定的时间，单位 ms。 */

    float slow_zone_mm;              /* 接近段终点开始减速的距离，单位 mm。 */

    int16_t min_speed;               /* 直行最低速度命令。 */
    int16_t default_speed;           /* 路线腿速度填 0 时使用。 */
    int16_t motor_min_run_speed;     /* 非零速度命令的最低值，防止步进电机低速卡顿。 */

    int16_t rotate_min_speed;        /* 旋转时的最低速度命令。 */
    int16_t rotate_max_speed;        /* 旋转时的最高速度命令。 */
    float rotate_speed_gain;         /* 旋转速度增益：speed = min + gain * |err_deg|。 */

    float drive_heading_kp;          /* 直行航向修正比例系数：correction = Kp * err_deg。 */
} FixedRoutePlannerConfig_t;

/* 上层根据此动作类型决定把左右轮速度发给电机还是停车。 */
typedef enum {
    FIXED_ROUTE_PLANNER_ACTION_TRACK    = 0,  /* 直行中：left/right 为差速推进速度。 */
    FIXED_ROUTE_PLANNER_ACTION_ROTATE,         /* 原地旋转：left/right 一正一反。 */
    FIXED_ROUTE_PLANNER_ACTION_STOP,           /* 到达终点等待稳定，速度为 0。 */
    FIXED_ROUTE_PLANNER_ACTION_COMPLETE        /* 路线全部完成。 */
} FixedRoutePlannerAction_t;

/* 每个控制周期返回给上层的输出。 */
typedef struct {
    FixedRoutePlannerAction_t action;       /* 当前建议动作。 */
    uint8_t segment_index;                  /* 当前第几段路线腿，从 0 开始。 */

    FixedRoutePlannerPoint_t goal;          /* 整条路线的最终目标点（预计算，供调试）。 */
    FixedRoutePlannerPoint_t lookahead;     /* 当前目标方向上的参考点（供调试）。 */
    float final_yaw_deg;                    /* 路线完成后期望停在的航向角。 */
    float desired_yaw_deg;                  /* 当前目标航向（直行段或旋转目标）。 */

    float goal_distance_mm;                 /* 当前位置到最终目标的直线距离。 */
    float remaining_mm;                     /* 当前段及后续段合计剩余里程估算。 */
    float heading_error_deg;                /* 当前车头与目标航向的偏差（有符号）。 */
    float final_yaw_error_deg;              /* 当前车头与最终航向的偏差绝对值。 */
    float curvature;                        /* 兼容字段，新算法中始终为 0。 */

    int16_t left_speed;                     /* 左轮速度命令（-20 ~ +20）。 */
    int16_t right_speed;                    /* 右轮速度命令（-20 ~ +20）。 */
} FixedRoutePlannerOutput_t;

/*
 * 规划器内部状态，上层不要直接访问。
 * 保持为 public struct 是为了让上层可以栈上分配，不使用堆。
 */
typedef struct {
    FixedRoutePlannerConfig_t cfg;
    FixedRoutePlannerLeg_t legs[FIXED_ROUTE_PLANNER_MAX_LEGS];
    uint8_t leg_count;
    uint8_t leg_index;              /* 当前执行到第几段路线腿。 */
    float final_yaw_deg;            /* 最终期望航向（最后一段路线的航向）。 */
    float goal_x_mm;                /* 预计算的最终目标 X。 */
    float goal_y_mm;                /* 预计算的最终目标 Y。 */

    uint8_t istate;                 /* 内部状态机状态（见 FrpInternalState_e）。 */
    uint8_t in_align;               /* 1=正在旋转对准中，用于滞回防抖。 */
    float leg_start_x_mm;           /* 当前段进入 DRIVE 时的起点 X。 */
    float leg_start_y_mm;           /* 当前段进入 DRIVE 时的起点 Y。 */

    uint32_t settle_elapsed_ms;     /* 终点稳定等待已累计时间。 */
    uint8_t complete;               /* 1 表示整条路线已完成。 */
} FixedRoutePlanner_t;

/* 填入适合四轮差速底盘的默认参数。 */
void fixed_route_planner_default_config(FixedRoutePlannerConfig_t *cfg);

/*
 * 启动一次路线。
 * start_pose 是启动瞬间的机器人位姿；路线从这个点出发按 legs[] 规划。
 * 返回 1 表示成功，0 表示参数非法。
 */
uint8_t fixed_route_planner_start(FixedRoutePlanner_t *planner,
                                  const FixedRoutePlannerConfig_t *cfg,
                                  const FixedRoutePlannerLeg_t *legs,
                                  uint8_t leg_count,
                                  const FixedRoutePlannerPose_t *start_pose);

/*
 * 周期性更新（每 20ms 调用一次）。
 * 返回 1 表示正常，0 表示规划器状态异常。
 */
uint8_t fixed_route_planner_update(FixedRoutePlanner_t *planner,
                                   const FixedRoutePlannerPose_t *pose,
                                   uint32_t dt_ms,
                                   FixedRoutePlannerOutput_t *out);

/* 把角度规整到 -180 ~ 180 度。 */
float fixed_route_planner_wrap_deg(float deg);

#ifdef __cplusplus
}
#endif

#endif
