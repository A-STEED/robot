#ifndef __INERTIAL_NAV_H
#define __INERTIAL_NAV_H

#include "./SYSTEM/sys/sys.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 默认机械参数。实际使用时建议在 stepmotor_task() 中按实车覆盖。 */
#define INAV_DEFAULT_WHEEL_DIAMETER_MM      125.0f   /* 轮胎直径，单位 mm */
#define INAV_DEFAULT_TRACK_WIDTH_MM         270.0f   /* 左右轮中心距，单位 mm，需要实测 */
#define INAV_DEFAULT_PULSES_PER_REV         3200.0f  /* 16细分：轮子转一圈对应的脉冲数 */

/* 导航配置参数：描述脉冲如何换算成机器人位移。 */
typedef struct {
    float wheel_diameter_mm;     /* 轮胎直径，单位 mm */
    float track_width_mm;        /* 左右轮中心距，单位 mm */
    float pulses_per_rev;        /* 单个轮子转一圈的脉冲数 */
    int8_t left_pulse_sign;      /* 左轮方向修正：前进时 x 变小就填 -1 */
    int8_t right_pulse_sign;     /* 右轮方向修正：前进时 x 变小就填 -1 */
} InertialNavConfig_t;

/* 导航输出位姿：机器人在起点坐标系下的位置、朝向和速度。 */
typedef struct {
    float x_mm;                  /* X 坐标，单位 mm，启动/复位点为 0 */
    float y_mm;                  /* Y 坐标，单位 mm，启动/复位点为 0 */
    float heading_deg;           /* 航向角，单位度，范围 -180 到 180 */
    float linear_velocity_mm_s;  /* 当前线速度估计，单位 mm/s */
    float angular_velocity_deg_s;/* 当前角速度估计，单位 deg/s */
    float left_distance_mm;      /* 左轮累计行驶距离，单位 mm */
    float right_distance_mm;     /* 右轮累计行驶距离，单位 mm */
    int64_t left_pulses;         /* 左轮累计有符号脉冲 */
    int64_t right_pulses;        /* 右轮累计有符号脉冲 */
    uint32_t update_count;       /* 导航成功更新次数 */
} InertialNavPose_t;

/* 导航内部状态。应用层通常只需要定义一个变量并传给接口。 */
typedef struct {
    InertialNavConfig_t cfg;
    InertialNavPose_t pose;
    int64_t last_left_pulses;
    int64_t last_right_pulses;
    float heading_rad;
    float imu_yaw_zero_deg;
    float last_imu_yaw_deg;
    uint8_t has_last_pulses;
    uint8_t has_imu_zero;
} InertialNav_t;

/* 填入默认配置。 */
void inertial_nav_default_config(InertialNavConfig_t *cfg);

/* 初始化导航对象；cfg 可为 NULL，为 NULL 时使用默认配置。 */
void inertial_nav_init(InertialNav_t *nav, const InertialNavConfig_t *cfg);

/* 将当前位置重新设为指定坐标和航向，常用于开机置零或到达定位点后校正。 */
void inertial_nav_reset_pose(InertialNav_t *nav, float x_mm, float y_mm, float heading_deg);

/*
 * 周期更新导航。
 * left_total_pulses/right_total_pulses 必须是累计脉冲，不是本周期增量。
 * use_imu_yaw=1 时使用 MPU6050 yaw 作为航向；为 0 时只用左右轮差速估计航向。
 * dt_s 是本次更新距离上次更新的时间，单位秒。
 */
void inertial_nav_update(InertialNav_t *nav,
                         int64_t left_total_pulses,
                         int64_t right_total_pulses,
                         float imu_yaw_deg,
                         uint8_t use_imu_yaw,
                         float dt_s);

/* 读取当前位姿。 */
void inertial_nav_get_pose(const InertialNav_t *nav, InertialNavPose_t *pose);

#ifdef __cplusplus
}
#endif

#endif
