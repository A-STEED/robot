#ifndef __ROBOT_AI_H
#define __ROBOT_AI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ROBOT_AI_RESULT_NORMAL      0U
#define ROBOT_AI_RESULT_ABNORMAL    1U
#define ROBOT_AI_RESULT_NOT_READY   255U

uint8_t robot_ai_init(void);
uint8_t robot_ai_predict(const float *input, float *score);
float robot_ai_threshold(void);
const char *robot_ai_result_text(uint8_t result);

#ifdef __cplusplus
}
#endif

#endif
