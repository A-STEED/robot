#include "robot_ai.h"

#include "robot_ai_params.h"

#include <stddef.h>

static uint8_t g_robot_ai_ready = 0U;

uint8_t robot_ai_init(void)
{
    g_robot_ai_ready = 1U;
    return 1U;
}

uint8_t robot_ai_predict(const float *input, float *score)
{
    float mean_square = 0.0f;
    uint32_t i;

    if ((input == NULL) || (g_robot_ai_ready == 0U))
    {
        if (score != NULL)
        {
            *score = -1.0f;
        }
        return ROBOT_AI_RESULT_NOT_READY;
    }

    for (i = 0U; i < ROBOT_AI_FEATURE_COUNT; i++)
    {
        float z = (input[i] - ROBOT_AI_FEATURE_MEAN[i]) / ROBOT_AI_FEATURE_STD[i];
        mean_square += z * z;
    }

    mean_square /= (float)ROBOT_AI_FEATURE_COUNT;

    if (score != NULL)
    {
        *score = mean_square;
    }

    return (mean_square > ROBOT_AI_RECON_ERROR_THRESHOLD) ?
           ROBOT_AI_RESULT_ABNORMAL :
           ROBOT_AI_RESULT_NORMAL;
}

float robot_ai_threshold(void)
{
    return ROBOT_AI_RECON_ERROR_THRESHOLD;
}

const char *robot_ai_result_text(uint8_t result)
{
    switch (result)
    {
    case ROBOT_AI_RESULT_NORMAL:
        return "normal";

    case ROBOT_AI_RESULT_ABNORMAL:
        return "abnormal";

    case ROBOT_AI_RESULT_NOT_READY:
        return "not_ready";

    default:
        return "unknown";
    }
}
