/**
 * @file lv_logo.h
 * @brief Logo显示和连续点击进入开发者模式
 */

#ifndef LV_LOGO_H
#define LV_LOGO_H

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Logo图像数据 */
extern const lv_image_dsc_t lv_logo;

/**
 * @brief 在指定界面显示Logo
 * @param parent 父对象(通常是屏幕)
 * @param x X偏移量(相对于左上角)
 * @param y Y偏移量(相对于左上角)
 */
void lv_logo_show(lv_obj_t *parent, int32_t x, int32_t y);

/** @brief 连续点击触发阈值:3次 */
#define LOGO_CLICK_THRESHOLD    3
/** @brief 两次点击的超时时间:3000毫秒 */
#define LOGO_CLICK_TIMEOUT_MS   3000

/** @brief 当前连续点击次数 */
extern uint32_t g_logo_click_count;
/** @brief 上次点击的时间戳 */
extern uint32_t g_logo_last_click_time;

#ifdef __cplusplus
}
#endif

#endif /* LV_LOGO_H */
