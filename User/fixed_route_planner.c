#include "fixed_route_planner.h"

#include <math.h>
#include <string.h>

/*
 * fixed_route_planner.c  -  四轮差速底盘固定路线规划器
 *
 * 算法：按段执行的"旋转-直行"状态机。
 * 参考：ROS diff_drive_controller / WPILib DifferentialDrive 的惯性导航思路，
 *       结合 TB6600 步进电机最低运行速度限制做了适配。
 *
 * 状态机：
 *   对第 i 段路线腿：
 *     ALIGN   → 原地旋转到 legs[i].heading_deg
 *     DRIVE   → 直行 legs[i].distance_mm（途中 yaw P 修正漂移）
 *   最后一段 DRIVE 完成后：
 *     FINAL_ALIGN → 原地旋转到 final_yaw_deg（若偏差超容差）
 *     SETTLE      → 停止等待稳定
 *     DONE        → 输出 COMPLETE
 *
 * 输出的 left_speed / right_speed 由本模块直接计算；
 * 上层 lvgl_demo.c 应以 use_yaw_pid=0 直接发给电机，
 * 不要再叠加电机任务的 yaw PID。
 */

/* ------------------------------------------------------------------ */
/* 内部状态枚举 */
/* ------------------------------------------------------------------ */

#define FRP_ISTATE_ALIGN        0U   /* 旋转对准当前段的目标航向 */
#define FRP_ISTATE_DRIVE        1U   /* 直行当前段 */
#define FRP_ISTATE_FINAL_ALIGN  2U   /* 到达终点后的最终航向对准 */
#define FRP_ISTATE_SETTLE       3U   /* 停车等待稳定 */
#define FRP_ISTATE_DONE         4U   /* 已完成 */

/* ------------------------------------------------------------------ */
/* 限幅常量 */
/* ------------------------------------------------------------------ */

#define FRP_MAX_WHEEL_SPEED     20   /* 与 clamp_motor_speed(20) 一致 */
#define FRP_PI                  3.14159265358979323846f

/* ------------------------------------------------------------------ */
/* 工具函数 */
/* ------------------------------------------------------------------ */

static float frp_absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static float frp_deg_to_rad(float deg)
{
    return deg * (FRP_PI / 180.0f);
}

static float frp_clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float frp_distance_xy(float ax, float ay, float bx, float by)
{
    float dx = ax - bx;
    float dy = ay - by;
    return sqrtf(dx * dx + dy * dy);
}

/* 角度规整到 -180 ~ 180。 */
float fixed_route_planner_wrap_deg(float deg)
{
    while (deg > 180.0f)  { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

/*
 * 把 float 速度四舍五入并限幅到 ±FRP_MAX_WHEEL_SPEED。
 */
static int16_t frp_to_speed(float v)
{
    int16_t s;
    if (v >= 0.0f)
        s = (int16_t)(v + 0.5f);
    else
        s = (int16_t)(v - 0.5f);

    if (s >  (int16_t)FRP_MAX_WHEEL_SPEED) return  (int16_t)FRP_MAX_WHEEL_SPEED;
    if (s < -(int16_t)FRP_MAX_WHEEL_SPEED) return -(int16_t)FRP_MAX_WHEEL_SPEED;
    return s;
}

/*
 * 保证非零速度不低于步进电机最小可运行速度。
 * 步进电机在极低脉冲频率下会抖动但不转，frp_keep_min 把这类速度抬高。
 */
static int16_t frp_keep_min(const FixedRoutePlannerConfig_t *cfg, int16_t s)
{
    if ((s > 0) && (s < cfg->motor_min_run_speed))
        return cfg->motor_min_run_speed;
    if ((s < 0) && (s > -cfg->motor_min_run_speed))
        return (int16_t)(-cfg->motor_min_run_speed);
    return s;
}

/*
 * 把路线腿中的速度整理成合法的正向基础速度：
 *   - 负数取绝对值（速度只描述快慢，方向由路线腿的 heading 决定）
 *   - 0 替换为默认速度
 *   - 最终限幅到 FRP_MAX_WHEEL_SPEED
 */
static int16_t frp_abs_speed(const FixedRoutePlannerConfig_t *cfg, int16_t s)
{
    if (s < 0) s = (int16_t)(-s);
    if (s == 0) s = cfg->default_speed;
    if (s > FRP_MAX_WHEEL_SPEED) s = (int16_t)FRP_MAX_WHEEL_SPEED;
    return s;
}

/* ------------------------------------------------------------------ */
/* 默认参数 */
/* ------------------------------------------------------------------ */

/*
 * 调参优先级：
 *   1. align_exit_deg / align_tolerance_deg：决定旋转精度，先让车能稳定旋转停住。
 *   2. rotate_speed_gain + rotate_min/max：调旋转平滑度，避免过冲。
 *   3. drive_heading_kp：调直行中的航向修正强度。从 0.1 开始，
 *      如果航向漂移大就加，如果左右抖动就减。
 *   4. slow_zone_mm / goal_tolerance_mm：调到达判断。
 */
void fixed_route_planner_default_config(FixedRoutePlannerConfig_t *cfg)
{
    if (cfg == NULL) return;

    /* ---- 到达判断 ---- */

    /*
     * goal_tolerance_mm：允许的"到达误差"（毫米）。
     * 小车不会精确停在目标点，而是在距离目标 45mm（约 4.5cm）以内就算到达。
     * 就像你走到教室门口就算"到了"，不要求鼻子精确撞到门板上。
     */
    cfg->goal_tolerance_mm       = 45.0f;

    /* ---- 旋转对准：滞回逻辑的两个阈值 ---- */

    /*
     * align_tolerance_deg：旋转"开始"阈值（度）。
     * 当前朝向和目标朝向的偏差超过 2° 时，才启动旋转。
     * 设置得比退出阈值大，是为了避免小车在临界值上来回抖。
     */
    cfg->align_tolerance_deg     = 2.0f;

    /*
     * align_exit_deg：旋转"退出"阈值（度）。
     * 偏差降到 1° 以下就认为转好了，停止旋转。
     * 比进入阈值小，形成一个"缓冲区"，防止刚停又转。
     * 好比空调：温度升到 26° 才开制冷，降到 24° 就关，不会在 25° 上反复开关。
     */
    cfg->align_exit_deg          = 1.0f;

    /*
     * final_yaw_tolerance_deg：最终航向容差（度）。
     * 所有段走完后，检查最终朝向是否在目标 ±4.5° 以内。
     * 如果偏差超过这个值，会额外加一段 FINAL_ALIGN 旋转修正。
     */
    cfg->final_yaw_tolerance_deg = 4.5f;

    /*
     * settle_ms：到达后等待稳定的时间（毫秒）。
     * 小车到终点后不能立刻说"完成了"，需要等 300ms 让车身完全静止。
     * 就像跑步到终点后要站稳了才算结束，不是踏线那一瞬间。
     */
    cfg->settle_ms               = 300U;

    /* ---- 减速区 ---- */
    /*
     * slow_zone_mm：减速区长度（毫米）。
     * 距离目标还剩 200mm（20cm）时开始线性降速。
     * 离目标越近速度越低，避免全速冲到终点后急刹车。
     * 就像骑自行车看到红灯时，老远就开始慢慢捏闸，不会到了线才急刹。
     */
    cfg->slow_zone_mm            = 200.0f;

    /* ---- 速度参数 ---- */

    /*
     * min_speed：减速区内的最低速度（脉冲单位）。
     * 进入减速区后，速度最低降到 8，比 8 更慢就不降了。
     * 保证小车始终有动力爬完最后一段，不会因为太慢而停在半路。
     */
    cfg->min_speed               = 8;
    /*
     * default_speed：默认直行速度（脉冲单位）。
     * 如果路线腿（Leg）没有指定速度，就用这个默认值。
     * 由宏 FIXED_ROUTE_PLANNER_DEFAULT_SPEED 定义，通常是 16。
     */
    cfg->default_speed           = FIXED_ROUTE_PLANNER_DEFAULT_SPEED;

    /*
     * motor_min_run_speed：步进电机最小可运行速度（脉冲单位）。
     * 步进电机在脉冲太慢时（< 6）不会转，只会"哒哒哒"抖。
     * 任何低于这个值的非零速度都会被强行抬高到 6，确保电机真的在转。
     * 速度 0 不受影响——真的要停车时就是 0。
     */
    cfg->motor_min_run_speed     = 6;

    /* ---- 旋转控制：P 控制器参数 ---- */

    /*
     * rotate_min_speed：旋转最小速度（脉冲单位）。
     * 无论偏差多小，只要还在旋转状态，速度就不会低于 14。
     * 确保有足够的力量克服地面摩擦，让车身能转得动。
     */
    cfg->rotate_min_speed        = 14;

    /*
     * rotate_max_speed：旋转最大速度（脉冲单位），对应 FRP_MAX_WHEEL_SPEED = 20。
     * 不管偏差多大，旋转速度不会超过 20，防止转太快冲过头。
     */
    cfg->rotate_max_speed        = 20;

    /*
     * rotate_speed_gain：旋转速度增益（P 控制的比例系数）。
     * 旋转速度 = 最小速度(14) + 这个系数 × |偏差角度|
     *
     * 例：偏差 30° 时，速度 = 14 + 0.04×30 = 15.2 ≈ 15
     *     偏差 60° 时，速度 = 14 + 0.04×60 = 16.4 ≈ 16
     *
     * 系数越大旋转越猛，越小越柔和。0.04 是一个保守值，
     * 适合高摩擦地面，宁可慢一点也不要冲过头来回摆。
     */
    cfg->rotate_speed_gain       = 0.04f;

    /* ---- 直行航向修正：P 控制器参数 ---- */

    /*
     * drive_heading_kp：直行时的航向修正系数（P 控制的比例系数）。
     *
     * 原理：小车直行时会因为地面不平、轮子打滑等原因慢慢偏航。
     * 为了解决这个问题，让左右轮差速运转，把方向拉回来：
     *
     *   左轮速度 = 基础速度 - (这个系数 × 航向偏差)
     *   右轮速度 = 基础速度 + (这个系数 × 航向偏差)
     *
     * 例：基础速度 16，偏差 10°（偏右了）：
     *   左轮 = 16 - 0.58×10 = 10.2 ≈ 10
     *   右轮 = 16 + 0.58×10 = 21.8 ≈ 22
     *   右轮比左轮快 → 小车自然向左转弯 → 把方向拉回来
     *
     * 系数调大：修正更猛，但可能左右摇摆（震荡）。
     * 系数调小：修正温柔，但可能拉不回来（漂移）。
     * 0.58 是实测折中值。
     */
    cfg->drive_heading_kp        = 0.58f;
}

/* ------------------------------------------------------------------ */
/* 启动 */
/* ------------------------------------------------------------------ */

uint8_t fixed_route_planner_start(FixedRoutePlanner_t *planner,
                                  const FixedRoutePlannerConfig_t *cfg,
                                  const FixedRoutePlannerLeg_t *legs,
                                  uint8_t leg_count,
                                  const FixedRoutePlannerPose_t *start_pose)
{
    uint8_t i;
    float x, y;

    if ((planner == NULL) || (cfg == NULL) || (legs == NULL) ||
        (start_pose == NULL)||  (leg_count == 0U) ||
        (leg_count > FIXED_ROUTE_PLANNER_MAX_LEGS))
    {
        return 0U;
    }

    memset(planner, 0, sizeof(*planner));
    planner->cfg = *cfg;
    planner->leg_count = leg_count;

    for (i = 0U; i < leg_count; i++)
    {
        planner->legs[i] = legs[i];
        planner->legs[i].speed = frp_abs_speed(&planner->cfg, planner->legs[i].speed);
    }

    /*
     * 从起点出发，按每段路线腿（航向+距离）推算最终目标点的全局坐标。
     * 这只用于输出 out->goal 供调试，不用于控制。
     */
    x = start_pose->x_mm;
    y = start_pose->y_mm;
    for (i = 0U; i < leg_count; i++)
    {
        float h_rad = frp_deg_to_rad(planner->legs[i].heading_deg);
        x += cosf(h_rad) * planner->legs[i].distance_mm;
        y += sinf(h_rad) * planner->legs[i].distance_mm;
    }
    planner->goal_x_mm = x;
    planner->goal_y_mm = y;

    /* 最终航向取最后一段路线腿的方向。 */
    planner->final_yaw_deg =
        fixed_route_planner_wrap_deg(planner->legs[leg_count - 1U].heading_deg);

    /* 第 0 段起点就是机器人当前位置。 */
    planner->leg_start_x_mm = start_pose->x_mm;
    planner->leg_start_y_mm = start_pose->y_mm;
    planner->leg_index  = 0U;
    planner->istate     = FRP_ISTATE_ALIGN;
    planner->in_align   = 0U;
    planner->complete   = 0U;

    return 1U;
}

/* ------------------------------------------------------------------ */
/* 内部：生成旋转输出 */
/* ------------------------------------------------------------------ */

/*
 * 根据目标航向和当前航向计算原地旋转的左右轮速度。
 * 速度大小与偏差成比例（P 控制），限幅到 rotate_min/max_speed。
 */
static void frp_make_rotate(const FixedRoutePlannerConfig_t *cfg,
                             float target_deg,
                             float current_yaw_deg,
                             FixedRoutePlannerOutput_t *out)
{
    float err       = fixed_route_planner_wrap_deg(target_deg - current_yaw_deg);
    float abs_err   = frp_absf(err);
    float spd_f     = (float)cfg->rotate_min_speed +
                      cfg->rotate_speed_gain * abs_err;
    int16_t spd;

    spd_f = frp_clampf(spd_f,
                       (float)cfg->rotate_min_speed,
                       (float)cfg->rotate_max_speed);
    spd = (int16_t)(spd_f + 0.5f);
    if (spd < cfg->motor_min_run_speed) spd = cfg->motor_min_run_speed;

    out->action          = FIXED_ROUTE_PLANNER_ACTION_ROTATE;
    out->desired_yaw_deg = target_deg;
    out->heading_error_deg = err;
    out->curvature       = 0.0f;

    /*
     * yaw_error > 0：目标在当前方向的左侧（逆时针），左轮后退右轮前进。
     * yaw_error < 0：目标在当前方向的右侧（顺时针），左轮前进右轮后退。
     */
    if (err >= 0.0f)
    {
        out->left_speed  = (int16_t)(-spd);
        out->right_speed = spd;
    }
    else
    {
        out->left_speed  = spd;
        out->right_speed = (int16_t)(-spd);
    }
}

/* ------------------------------------------------------------------ */
/* 内部：生成直行输出 */
/* ------------------------------------------------------------------ */

/*
 * 直行控制：以 base_speed 为基础速度，用 yaw P 误差修正左右轮差速。
 *   correction = drive_heading_kp × heading_error
 *   left  = base_speed − correction
 *   right = base_speed + correction
 *
 * 修正量被限幅，确保两侧速度符号不变（不会因修正出现倒退）。
 * 靠近段终点时按线性比例降低速度到 min_speed（减速区 slow_zone_mm）。
 */
static void frp_make_drive(const FixedRoutePlannerConfig_t *cfg,
                            float target_heading_deg,
                            float current_yaw_deg,
                            int16_t base_speed,
                            float remaining_mm,
                            FixedRoutePlannerOutput_t *out)
{
    float heading_err = fixed_route_planner_wrap_deg(target_heading_deg - current_yaw_deg);
    float spd_f;
    float correction;
    float max_corr;
    int16_t left, right;

    /* 减速区：剩余距离越短速度越低，避免冲过终点。 */
    spd_f = (float)base_speed;
    if (remaining_mm < cfg->slow_zone_mm)
    {
        float scale = remaining_mm / cfg->slow_zone_mm;
        spd_f = (float)cfg->min_speed +
                ((float)base_speed - (float)cfg->min_speed) * scale;
        if (spd_f < (float)cfg->min_speed) spd_f = (float)cfg->min_speed;
    }

    /*
     * 航向修正量限幅：保证修正后的速度不低于 motor_min_run_speed，
     * 防止修正过大导致内侧轮停止甚至反转（破坏里程计方向假设）。
     */
    correction = cfg->drive_heading_kp * heading_err;
    max_corr   = spd_f - (float)cfg->motor_min_run_speed;
    if (max_corr < 0.0f) max_corr = 0.0f;
    correction = frp_clampf(correction, -max_corr, max_corr);

    left  = frp_keep_min(cfg, frp_to_speed(spd_f - correction));
    right = frp_keep_min(cfg, frp_to_speed(spd_f + correction));

    out->action            = FIXED_ROUTE_PLANNER_ACTION_TRACK;
    out->desired_yaw_deg   = target_heading_deg;
    out->heading_error_deg = heading_err;
    out->curvature         = 0.0f;
    out->left_speed        = left;
    out->right_speed       = right;
}

/* ------------------------------------------------------------------ */
/* 内部：剩余里程估算 */
/* ------------------------------------------------------------------ */

/*
 * 估算从当前位置到路线终点还剩多少米。
 * 当前段取（目标距离 - 已走距离），后续段取完整距离求和。
 * 用于调试和减速计算（只参考值，不影响状态切换）。
 */
static float frp_remaining_total(const FixedRoutePlanner_t *planner,
                                 const FixedRoutePlannerPose_t *pose)
{
    float sum;
    uint8_t i;
    float driven;

    sum = 0.0f;
    for (i = planner->leg_index; i < planner->leg_count; i++)
    {
        sum += planner->legs[i].distance_mm;
    }

    /* 减去当前段已经走过的部分。 */
    driven = frp_distance_xy(pose->x_mm, pose->y_mm,
                              planner->leg_start_x_mm, planner->leg_start_y_mm);
    sum -= driven;

    return (sum < 0.0f) ? 0.0f : sum;
}

/* ------------------------------------------------------------------ */
/* 更新主函数 */
/* ------------------------------------------------------------------ */

/*
 * 每 20ms 调用一次。
 *
 * 状态机流转：
 *   ALIGN  → （偏差小于 align_exit_deg）→ DRIVE
 *   DRIVE  → （已走完 distance_mm）→ 下一段 ALIGN 或 FINAL_ALIGN 或 SETTLE
 *   FINAL_ALIGN → （偏差小于 align_exit_deg）→ SETTLE
 *   SETTLE → （已等 settle_ms）→ DONE
 *   DONE   → 持续输出 COMPLETE
 */
uint8_t fixed_route_planner_update(FixedRoutePlanner_t *planner,
                                   const FixedRoutePlannerPose_t *pose,
                                   uint32_t dt_ms,
                                   FixedRoutePlannerOutput_t *out)
{
    /* ---- 局部变量 ------------------------------------------------- */
    float target_deg;         /* 当前段的目标航向角（-180~180） */
    float yaw_err;            /* 有符号航向偏差：目标 - 当前朝向 */
    float abs_yaw_err;        /* 航向偏差的绝对值，用于阈值比较 */
    float driven_mm;          /* 当前段已行驶距离（欧氏距离，非里程计积分值） */
    float remaining_this_leg; /* 当前段还剩多少毫米（目标距离 - 已走距离） */
    float final_yaw_err;      /* 所有段走完后，当前朝向与最终期望航向的偏差 */

    /* 参数保护：四个指针任意为空、或路线表为空，直接返回失败。
     * 上层 lvgl_demo.c 收到 0 后会触发停车和 route_error。 */
    if ((planner == NULL) || (pose == NULL) || (out == NULL) ||
        (planner->leg_count == 0U))
    {
        return 0U;
    }

    /* 先把整个输出清零，防止残留上轮的数据。
     * 注意：后面 frp_make_rotate / frp_make_drive 内部也会 memset，
     * 所以这里的初始填入可能被覆盖 —— 尾部有兜底补填。 */
    memset(out, 0, sizeof(*out));

    /* 公共调试字段：填入本周期值，各分支可覆盖。
     * goal: 预计算的路线终点绝对坐标（start() 时由各段累加得出），全程不变。
     * final_yaw_deg: 最后一段路线腿的方向，即到达后期望停住的车头朝向。
     * segment_index: 当前正在执行第几段（0 起始），上层用于显示进度。
     * goal_distance_mm: 当前位置到最终终点的直线距离（非沿路距离），纯调试用。
     * final_yaw_error_deg: 当前朝向与最终朝向的绝对偏差，全程跟踪，只在 FINAL_ALIGN 时参与决策。
     * remaining_mm: 沿路径的剩余里程 = 当前段未走完距离 + 后续段完整距离，减速区用这个值。 */
    out->goal.x_mm          = planner->goal_x_mm;
    out->goal.y_mm          = planner->goal_y_mm;
    out->final_yaw_deg       = planner->final_yaw_deg;
    out->segment_index       = planner->leg_index;
    out->goal_distance_mm    = frp_distance_xy(pose->x_mm, pose->y_mm,
                                               planner->goal_x_mm,
                                               planner->goal_y_mm);
    out->final_yaw_error_deg = frp_absf(
        fixed_route_planner_wrap_deg(planner->final_yaw_deg - pose->heading_deg));
    out->remaining_mm        = frp_remaining_total(planner, pose);

    /* 兜底：整条路线已标记完成时直接返回 COMPLETE，不再进状态机。
     * 正常流程在 DONE 状态也会输出 COMPLETE，这个检查是为了防止
     * complete 标志已置位但状态机又被意外调用的情况。 */
    if (planner->complete != 0U)
    {
        out->action        = FIXED_ROUTE_PLANNER_ACTION_COMPLETE;
        out->segment_index = planner->leg_count;  /* 段号设为总段数，表示"全走完了" */
        return 1U;
    }

    /* ---- 状态机 --------------------------------------------------- */

    switch (planner->istate)
    {

    /* ==== ALIGN：旋转到当前段目标航向 ============================ */
    /*
     * 目标：把车头转到 legs[leg_index].heading_deg，误差 < align_exit_deg 后进入 DRIVE。
     * 旋转速度 = rotate_min_speed(14) + rotate_speed_gain(0.04) × |偏差|，限幅 14~20。
     * 偏差符号决定旋转方向：正 → 逆时针（左退右进），负 → 顺时针（左进右退）。
     */
    case FRP_ISTATE_ALIGN:

        /* 计算当前段目标航向、有符号偏差、绝对偏差 */
        target_deg  = fixed_route_planner_wrap_deg(
                          planner->legs[planner->leg_index].heading_deg);
        yaw_err     = fixed_route_planner_wrap_deg(target_deg - pose->heading_deg);
        abs_yaw_err = frp_absf(yaw_err);

        /*
         * 滞回逻辑：
         *   in_align=0（尚未进入旋转）：偏差超过 align_tolerance_deg(2°) 才启动旋转。
         *   in_align=1（正在旋转中）  ：偏差降到 align_exit_deg(1°) 以下才停止旋转。
         * 进入阈值比退出阈值大，形成一个"缓冲区"，避免在临界值时反复切换（抖振）。
         * 类似于恒温器：温度升到 26° 才开制冷，降到 24° 才关，不会在 25° 上反复开关。
         */

        /* --- 滞回阶段一：还没开始转，先看看是不是已经对得很准了 --- */
        if (planner->in_align == 0U)
        {
            if (abs_yaw_err <= planner->cfg.align_tolerance_deg)
            {
                /* 偏差 ≤ 2°，航向已经够准了，没必要原地转。
                 * 记录当前坐标作为直行段起点，直接跳到 DRIVE 状态。 */
                planner->leg_start_x_mm = pose->x_mm;
                planner->leg_start_y_mm = pose->y_mm;
                planner->istate = FRP_ISTATE_DRIVE;
                /* 用 goto 跳过去，本周期立刻输出第一条直行指令，
                 * 不浪费一个 20ms 控制周期的停顿。 */
                goto case_drive;
            }
            else
            {
                /* 偏差 > 2°，需要转。标记 in_align=1，进入"旋转中"状态。
                 * 下一次进 update 会走下面的 in_align==1 分支。 */
                planner->in_align = 1U;
            }
        }

        /* --- 滞回阶段二：正在旋转中，检查能不能停了 --- */
        if (abs_yaw_err <= planner->cfg.align_exit_deg)
        {
            /* 偏差 ≤ 1°，转到位了。清零 in_align，记录直行起点，切 DRIVE。 */
            planner->in_align   = 0U;
            planner->leg_start_x_mm = pose->x_mm;
            planner->leg_start_y_mm = pose->y_mm;
            planner->istate = FRP_ISTATE_DRIVE;
            goto case_drive;
        }

        /* 还没转到位：用 P 控制生成旋转的左右轮速度，输出 ROTATE 动作。 */
        frp_make_rotate(&planner->cfg, target_deg, pose->heading_deg, out);
        break;

    /* ==== DRIVE：直行当前段 ====================================== */
    /*
     * 目标：沿 legs[leg_index].heading_deg 方向直行 legs[leg_index].distance_mm。
     * 期间用 yaw P 控制器修正航向漂移（左右轮差速），接近终点时线性减速。
     * 已走距离用当前位置到段起点的欧氏距离衡量（不用惯性导航里程计积分值，
     * 因为后者包含了蛇形修正的轨迹，会比直线距离偏大）。
     */
    case FRP_ISTATE_DRIVE:
    case_drive:  /* goto 的落点 —— ALIGN 完成时跳到这里，本周期直接输出直行指令 */

        /* 用欧氏距离计算当前段已走多远、还剩多远 */
        driven_mm = frp_distance_xy(pose->x_mm, pose->y_mm,
                                    planner->leg_start_x_mm,
                                    planner->leg_start_y_mm);
        remaining_this_leg = planner->legs[planner->leg_index].distance_mm - driven_mm;

        /* 剩余距离 ≤ goal_tolerance_mm(45mm)：认为本段到达目标，准备切换 */
        if (remaining_this_leg <= planner->cfg.goal_tolerance_mm)
        {
            /* 进入下一段（leg_index 指向新段或越界表示结束） */
            planner->leg_index++;

            if (planner->leg_index >= planner->leg_count)
            {
                /* 所有路线腿全部走完。
                 * 检查最终航向偏差，决定是否需要 FINAL_ALIGN 旋转修正。 */
                final_yaw_err = frp_absf(fixed_route_planner_wrap_deg(
                    planner->final_yaw_deg - pose->heading_deg));

                if (final_yaw_err > planner->cfg.final_yaw_tolerance_deg)
                {
                    /* 偏差 > 4.5°，需要额外旋转修正最终航向 */
                    planner->in_align = 0U;  /* 重置滞回标志 */
                    planner->istate   = FRP_ISTATE_FINAL_ALIGN;
                    goto case_final_align;
                }
                else
                {
                    /* 航向也对，直接进入停车稳定阶段 */
                    planner->settle_elapsed_ms = 0U;  /* 重置稳定计时器 */
                    planner->istate = FRP_ISTATE_SETTLE;
                    goto case_settle;
                }
            }
            else
            {
                /* 还有下一段路线腿要走。
                 * 记录新段起点为当前坐标，切换到 ALIGN 对准新段方向。 */
                planner->leg_start_x_mm = pose->x_mm;
                planner->leg_start_y_mm = pose->y_mm;
                planner->in_align = 0U;
                planner->istate   = FRP_ISTATE_ALIGN;
                /*
                 * 直接跳到 ALIGN 逻辑，避免产生一个 20ms 的空白停顿。
                 * 此处没有危险的递归：ALIGN 可能 goto 到 DRIVE，
                 * DRIVE 可能 goto 回 ALIGN，但最多发生 leg_count 次（≤8），
                 * 调用深度在编译器可控范围内。
                 */

                /* 计算下一段需要的航向偏差 */
                target_deg  = fixed_route_planner_wrap_deg(
                                  planner->legs[planner->leg_index].heading_deg);
                yaw_err     = fixed_route_planner_wrap_deg(target_deg - pose->heading_deg);
                abs_yaw_err = frp_absf(yaw_err);

                if (abs_yaw_err <= planner->cfg.align_tolerance_deg)
                {
                    /* 下段航向已经对准（偏差 ≤ 2°），跳过旋转，直接直行。
                     * 例如：连续两段都是 0° 方向，中间不用转。 */
                    planner->istate = FRP_ISTATE_DRIVE;
                    goto case_drive;
                }
                else
                {
                    /* 需要旋转到新方向，标记 in_align 开始转 */
                    planner->in_align = 1U;
                    frp_make_rotate(&planner->cfg, target_deg, pose->heading_deg, out);
                }
                break;  /* 注意：这里 break 退出 switch，不是退出 if */
            }
        }

        /* 还没到终点：正常输出直行指令 */
        {
            float target_heading = fixed_route_planner_wrap_deg(
                planner->legs[planner->leg_index].heading_deg);
            int16_t base_spd = planner->legs[planner->leg_index].speed;

            /* frp_make_drive 内部做三件事：
             * 1. 减速区：剩余 < slow_zone_mm(200mm) 时线性降速到 min_speed(8)
             * 2. 航向修正：左轮 = 基础速度 - 0.58×偏差，右轮 = 基础速度 + 0.58×偏差
             * 3. 最小速度保护：非零速度 < motor_min_run_speed(6) 就抬高到 6 */
            frp_make_drive(&planner->cfg,
                           target_heading,
                           pose->heading_deg,
                           base_spd,
                           remaining_this_leg,
                           out);

             /* 前视点：沿目标方向 100mm 处的虚拟点，仅用于串口调试和 UI 可视化 */
            out->lookahead.x_mm = pose->x_mm +
                cosf(frp_deg_to_rad(target_heading)) * 100.0f;
            out->lookahead.y_mm = pose->y_mm +
                sinf(frp_deg_to_rad(target_heading)) * 100.0f;
        }
        break;

    /* ==== FINAL_ALIGN：终点处最终航向对准 ======================= */
    /*
     * 所有段走完后，如果最终朝向偏差 > final_yaw_tolerance_deg(4.5°)，
     * 就从这里补一段旋转修正。逻辑和 ALIGN 完全一样（滞回 + P 控制），
     * 只是目标航向固定为 final_yaw_deg（最后一段的方向）。
     */
    case FRP_ISTATE_FINAL_ALIGN:
    case_final_align:  /* goto 的落点 */

        target_deg  = planner->final_yaw_deg;
        yaw_err     = fixed_route_planner_wrap_deg(target_deg - pose->heading_deg);
        abs_yaw_err = frp_absf(yaw_err);

        /* 滞回阶段一：还没开始转 */
        if (planner->in_align == 0U)
        {
            if (abs_yaw_err <= planner->cfg.align_tolerance_deg)
            {
                /* 已经对准，跳过旋转，直接进入 SETTLE */
                planner->settle_elapsed_ms = 0U;  /* 重置稳定计时器 */
                planner->istate = FRP_ISTATE_SETTLE;
                goto case_settle;
            }
            planner->in_align = 1U;  /* 偏差 > 2°，标记正在旋转 */
        }

        /* 滞回阶段二：正在转，检查能不能停 */
        if (abs_yaw_err <= planner->cfg.align_exit_deg)
        {
            /* 偏差 ≤ 1°，转好了 */
            planner->in_align = 0U;
            planner->settle_elapsed_ms = 0U;
            planner->istate = FRP_ISTATE_SETTLE;
            goto case_settle;
        }

        /* 还没转到位：输出旋转指令。
         * 段号设为 leg_count（= 总段数），表示所有路线腿已走完，只是在修正朝向。 */
        frp_make_rotate(&planner->cfg, target_deg, pose->heading_deg, out);
        out->segment_index = planner->leg_count;
        break;

    /* ==== SETTLE：到达终点等待稳定 ============================== */
    /*
     * 车已经到终点且航向正确，但车身可能还在微微晃动（步进电机刚停、
     * 悬挂有残余弹性）。等 300ms 让一切静止，再宣布完成。
     */
    case FRP_ISTATE_SETTLE:
    case_settle:  /* goto 的落点 */

        /* 输出速度为 0，让车停下来 */
        out->action        = FIXED_ROUTE_PLANNER_ACTION_STOP;
        out->left_speed    = 0;
        out->right_speed   = 0;
        out->segment_index = planner->leg_count;  /* 段号超出范围，表示"不在任何路线段上" */

        /* 累计等待时间。dt_ms 由上层 fixed_route_task 计算传入（通常 20ms）。 */
        planner->settle_elapsed_ms += dt_ms;
        if (planner->settle_elapsed_ms >= planner->cfg.settle_ms)
        {
            /* 等够了 300ms：路线正式完成，标记 complete 并输出 COMPLETE。
             * 上层读到 COMPLETE 后会停车并结束任务。 */
            planner->istate  = FRP_ISTATE_DONE;
            planner->complete = 1U;
            out->action       = FIXED_ROUTE_PLANNER_ACTION_COMPLETE;
        }
        break;

    /* ==== DONE ================================================== */
    /*
     * 路线已完成后的所有调用都走这里（istate=FRP_ISTATE_DONE=4 或任何未知值）。
     * 持续输出 COMPLETE，保证上层不会漏读。
     */
    default:
        out->action        = FIXED_ROUTE_PLANNER_ACTION_COMPLETE;
        out->segment_index = planner->leg_count;
        planner->complete  = 1U;
        break;
    }

    /* 尾部：统一补填调试字段。
     * 前面部分分支（如 frp_make_rotate）内部会 memset 整个 output，
     * 导致开头填入的 goal / final_yaw_deg 等调试字段被清零。
     * 这里做一次兜底补填，确保调试信息始终有效。 */
    if (out->goal.x_mm == 0.0f && out->goal.y_mm == 0.0f)
    {
        /* goal 被清零了（通常是走了 frp_make_rotate 分支），补回来 */
        out->goal.x_mm = planner->goal_x_mm;
        out->goal.y_mm = planner->goal_y_mm;
    }
    out->final_yaw_deg    = planner->final_yaw_deg;
    out->goal_distance_mm = frp_distance_xy(pose->x_mm, pose->y_mm,
                                             planner->goal_x_mm,
                                             planner->goal_y_mm);
    out->final_yaw_error_deg = frp_absf(
        fixed_route_planner_wrap_deg(planner->final_yaw_deg - pose->heading_deg));
    out->remaining_mm = frp_remaining_total(planner, pose);

    return 1U;  /* 正常返回 */
}
