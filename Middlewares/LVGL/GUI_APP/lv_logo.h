#ifndef LV_LOGO_H
#define LV_LOGO_H

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

extern const lv_image_dsc_t lv_logo;

void lv_logo_show(lv_obj_t *parent, int32_t x, int32_t y);

#ifdef __cplusplus
}
#endif

#endif /* LV_LOGO_H */
