#include "./BSP/INERTIAL_NAV/inertial_nav.h"
#include <math.h>
#include <string.h>

#define INAV_PI 3.14159265358979323846f
//已经给你的工程接上了一套“步进电机脉冲里程计 + MPU6050 yaw 航向”的惯性导航/航迹推算代码，思路参考了 WPILib 差速里程计：周期性用陀螺仪角度、左右轮距离更新机器人 x/y/heading 位姿。依据：WPILib 文档说明差速里程计用 gyro + 左右 encoder distance，并周期调用 update 更新位姿；全 WPILib 开源实现也采用同类结构。参考链接：WPILib Differential Drive Odometry、allwpilib GitHub。

//改动位置：

//新增导航核心：inertial_nav.h、inertial_nav.c
//步进电机驱动新增累计左右轮脉冲接口：stepmotor.h、stepmotor.c
//电机控制任务中 20ms 更新导航位姿：lvgl_demo.c
static float inav_deg_to_rad(float deg)
{
    return deg * (INAV_PI / 180.0f);
}

static float inav_rad_to_deg(float rad)
{
    return rad * (180.0f / INAV_PI);
}

static float inav_wrap_deg(float deg)
{
    /* 统一把角度限制到 -180~180，避免 yaw 穿越 180 度时跳变太大。 */
    while (deg > 180.0f)
    {
        deg -= 360.0f;
    }

    while (deg < -180.0f)
    {
        deg += 360.0f;
    }
    
    return deg;
}

static float inav_wrap_rad(float rad)
{
    /* 弧度版角度归一化，供内部积分计算使用。 */
    while (rad > INAV_PI)
    {
        rad -= 2.0f * INAV_PI;
    }

    while (rad < -INAV_PI)
    {
        rad += 2.0f * INAV_PI;
    }

    return rad;
}

void inertial_nav_default_config(InertialNavConfig_t *cfg)
{
    if (cfg == NULL)
    {
        return;
    }

    /* 这里给出可运行默认值，实车精度主要取决于用户填入的真实机械参数。 */
    cfg->wheel_diameter_mm = INAV_DEFAULT_WHEEL_DIAMETER_MM;
    cfg->track_width_mm = INAV_DEFAULT_TRACK_WIDTH_MM;
    cfg->pulses_per_rev = INAV_DEFAULT_PULSES_PER_REV;
    cfg->left_pulse_sign = 1;
    cfg->right_pulse_sign = 1;
}

void inertial_nav_init(InertialNav_t *nav, const InertialNavConfig_t *cfg)
{
    InertialNavConfig_t local_cfg;

    if (nav == NULL)
    {
        return;
    }

    /* 清空内部状态，防止上次运行留下的脉冲/角度影响本次导航。 */
    memset(nav, 0, sizeof(*nav));

    if (cfg == NULL)
    {
        inertial_nav_default_config(&local_cfg);
        nav->cfg = local_cfg;
    }
    else
    {
        nav->cfg = *cfg;
    }

    /* 参数保护：填 0 或负数时退回默认值，避免除 0。 */
    if (nav->cfg.wheel_diameter_mm <= 0.0f)
    {
        nav->cfg.wheel_diameter_mm = INAV_DEFAULT_WHEEL_DIAMETER_MM;
    }

    if (nav->cfg.track_width_mm <= 0.0f)
    {
        nav->cfg.track_width_mm = INAV_DEFAULT_TRACK_WIDTH_MM;
    }

    if (nav->cfg.pulses_per_rev <= 0.0f)
    {
        nav->cfg.pulses_per_rev = INAV_DEFAULT_PULSES_PER_REV;
    }

    if (nav->cfg.left_pulse_sign == 0)
    {
        nav->cfg.left_pulse_sign = 1;
    }

    if (nav->cfg.right_pulse_sign == 0)
    {
        nav->cfg.right_pulse_sign = 1;
    }
}

void inertial_nav_reset_pose(InertialNav_t *nav, float x_mm, float y_mm, float heading_deg)
{
    if (nav == NULL)
    {
        return;
    }

    /* 重设机器人在地图/起点坐标系中的位置。 */
    nav->pose.x_mm = x_mm;
    nav->pose.y_mm = y_mm;
    nav->pose.heading_deg = inav_wrap_deg(heading_deg);
    nav->pose.linear_velocity_mm_s = 0.0f;
    nav->pose.angular_velocity_deg_s = 0.0f;
    nav->pose.left_distance_mm = 0.0f;
    nav->pose.right_distance_mm = 0.0f;
    nav->pose.left_pulses = 0;
    nav->pose.right_pulses = 0;
    nav->pose.update_count = 0;
    nav->heading_rad = inav_deg_to_rad(nav->pose.heading_deg);
    /*
     * 清掉基准标志。
     * 下一次 update 会把当前累计脉冲和当前 MPU6050 yaw 当成新的参考点。
     */
    nav->has_last_pulses = 0;
    nav->has_imu_zero = 0;
}

void inertial_nav_update(InertialNav_t *nav,
                         int64_t left_total_pulses,
                         int64_t right_total_pulses,
                         float imu_yaw_deg,
                         uint8_t use_imu_yaw,
                         float dt_s)
{
    int64_t delta_left_pulses;
    int64_t delta_right_pulses;
    float wheel_mm_per_pulse;
    float delta_left_mm;
    float delta_right_mm;
    float delta_center_mm;
    float prev_heading_rad;
    float next_heading_rad;
    float delta_heading_rad;
    float mid_heading_rad;

    if (nav == NULL)
    {
        return;
    }

    if (!nav->has_last_pulses)
    {
        /* 第一次调用只记录脉冲基准，不产生位移，避免开机瞬间跳一下。 */
        nav->last_left_pulses = left_total_pulses;
        nav->last_right_pulses = right_total_pulses;
        nav->has_last_pulses = 1;
        return;
    }

    /* 累计脉冲相减得到本周期左右轮实际转过的脉冲数。 */
    delta_left_pulses = left_total_pulses - nav->last_left_pulses;
    delta_right_pulses = right_total_pulses - nav->last_right_pulses;
    nav->last_left_pulses = left_total_pulses;
    nav->last_right_pulses = right_total_pulses;

    /* 脉冲 -> 距离：每脉冲距离 = 轮胎周长 / 每圈脉冲数。 */
    wheel_mm_per_pulse = (INAV_PI * nav->cfg.wheel_diameter_mm) / nav->cfg.pulses_per_rev;
    delta_left_mm = (float)delta_left_pulses * wheel_mm_per_pulse * (float)nav->cfg.left_pulse_sign;
    delta_right_mm = (float)delta_right_pulses * wheel_mm_per_pulse * (float)nav->cfg.right_pulse_sign;
    delta_center_mm = 0.5f * (delta_left_mm + delta_right_mm);

    prev_heading_rad = nav->heading_rad;

    if (use_imu_yaw)
    {
        if (!nav->has_imu_zero)
        {
            /* 第一次有 IMU 数据时建立 yaw 零点，让当前 yaw 对齐当前导航航向。 */
            nav->imu_yaw_zero_deg = imu_yaw_deg - nav->pose.heading_deg;
            nav->last_imu_yaw_deg = imu_yaw_deg;
            nav->has_imu_zero = 1;
        }

        next_heading_rad = inav_deg_to_rad(inav_wrap_deg(imu_yaw_deg - nav->imu_yaw_zero_deg));
        nav->last_imu_yaw_deg = imu_yaw_deg;
    }
    else
    {
        /* 没有 IMU 时退化为纯差速里程计：角度变化 = 左右轮距离差 / 轮距。 */
        next_heading_rad = prev_heading_rad + (delta_right_mm - delta_left_mm) / nav->cfg.track_width_mm;
    }

    /*
     * 使用中点航向积分位置。
     * 比直接用更新前或更新后的航向更稳，适合 20ms 这类短周期控制循环。
     */
    delta_heading_rad = inav_wrap_rad(next_heading_rad - prev_heading_rad);
    mid_heading_rad = prev_heading_rad + 0.5f * delta_heading_rad;

    /* 把车体前进距离投影到全局 X/Y 坐标。 */
    nav->pose.x_mm += delta_center_mm * cosf(mid_heading_rad);
    nav->pose.y_mm += delta_center_mm * sinf(mid_heading_rad);

    nav->heading_rad = inav_wrap_rad(prev_heading_rad + delta_heading_rad);
    nav->pose.heading_deg = inav_wrap_deg(inav_rad_to_deg(nav->heading_rad));
    nav->pose.left_distance_mm += delta_left_mm;
    nav->pose.right_distance_mm += delta_right_mm;
    nav->pose.left_pulses = left_total_pulses;
    nav->pose.right_pulses = right_total_pulses;

    if (dt_s > 0.0001f)
    {
        /* 速度只用于显示/控制参考，不参与下一步位置积分。 */
        nav->pose.linear_velocity_mm_s = delta_center_mm / dt_s;
        nav->pose.angular_velocity_deg_s = inav_rad_to_deg(delta_heading_rad) / dt_s;
    }
    else
    {
        nav->pose.linear_velocity_mm_s = 0.0f;
        nav->pose.angular_velocity_deg_s = 0.0f;
    }

    nav->pose.update_count++;
}

void inertial_nav_get_pose(const InertialNav_t *nav, InertialNavPose_t *pose)
{
    if ((nav == NULL) || (pose == NULL))
    {
        return;
    }

    *pose = nav->pose;
}
