/**
 ****************************************************************************************************
 * @file        stepmotor.c
 * @version     V2.0
 * @brief       57步进电机驱动（TB6600驱动器）- 四电机独立PWM控制
 * @详细        本驱动适用于57两相四线步进电机，配合TB6600驱动器使用
 *              支持16细分模式，4个电机独立PWM控制
 ****************************************************************************************************
 * @attention   Waiken-Smart 慧勤智远
 *
 * 实验平台:    STM32H723ZGT6小系统板
 * 电机配置:    4个57步进电机（1.8度/步）
 * 驱动器:      TB6600（16细分）
 * 定时器:      左侧两轮 TIM2 CH2(PB3)，右侧两轮 TIM3 CH1(PB4)
 *
 ****************************************************************************************************
 */

#include "./BSP/STEPMOTOR/stepmotor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_hal_tim.h"
#include "stm32h7xx_hal_gpio_ex.h"

/* 全局变量定义 */
static MotorStatus_t g_motors[MOTOR_COUNT];
static TIM_HandleTypeDef htim2;   /* TIM2 for left side PB3 CH2 */
static TIM_HandleTypeDef htim3;   /* TIM3 for right side PB4 CH1 */
static volatile int64_t g_motor_signed_pulses[MOTOR_COUNT];

static void stepmotor_count_one_pulse(uint8_t motor_id);

/* 静态函数前向声明 */
static void stepmotor_set_frequency(uint8_t motor_id, uint32_t frequency);
static void stepmotor_prepare_direction(uint8_t motor_id, uint8_t direction);
static void stepmotor_slow_stop_motor(uint8_t motor_id);

/* 电机引脚初始化 */
static void stepmotor_gpio_init(void)
{
    GPIO_InitTypeDef gpio_init_struct = {0};

    /* 使能所有GPIO时钟 */
    MOTOR0_DIR_GPIO_CLK_ENABLE();
    MOTOR0_PUL_GPIO_CLK_ENABLE();
    MOTOR1_DIR_GPIO_CLK_ENABLE();
    MOTOR1_PUL_GPIO_CLK_ENABLE();
    MOTOR2_DIR_GPIO_CLK_ENABLE();
    MOTOR2_PUL_GPIO_CLK_ENABLE();
    MOTOR3_DIR_GPIO_CLK_ENABLE();
    MOTOR3_PUL_GPIO_CLK_ENABLE();
    STEPMOTOR_ENA_GPIO_CLK_ENABLE();

    /* 配置方向控制引脚为推挽输出 */
    gpio_init_struct.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init_struct.Pull = GPIO_PULLUP;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;

    /* 左前电机DIR - 使用PE2 */
    gpio_init_struct.Pin = MOTOR0_DIR_GPIO_PIN;
    HAL_GPIO_Init(MOTOR0_DIR_GPIO_PORT, &gpio_init_struct);

    /* 左后电机DIR - 使用PC8 */
    gpio_init_struct.Pin = MOTOR1_DIR_GPIO_PIN;
    HAL_GPIO_Init(MOTOR1_DIR_GPIO_PORT, &gpio_init_struct);

    /* 右前电机DIR - 共用PE3 */
    gpio_init_struct.Pin = MOTOR2_DIR_GPIO_PIN;
    HAL_GPIO_Init(MOTOR2_DIR_GPIO_PORT, &gpio_init_struct);

    /* 右后电机DIR - 共用PE3 */
    gpio_init_struct.Pin = MOTOR3_DIR_GPIO_PIN;
    HAL_GPIO_Init(MOTOR3_DIR_GPIO_PORT, &gpio_init_struct);

    /* 配置使能引脚 */
    gpio_init_struct.Pin = STEPMOTOR_ENA_GPIO_PIN;
    HAL_GPIO_Init(STEPMOTOR_ENA_GPIO_PORT, &gpio_init_struct);

    /* 配置PWM输出引脚为复用功能 */
    gpio_init_struct.Mode = GPIO_MODE_AF_PP;
    gpio_init_struct.Pull = GPIO_NOPULL;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;

    /* TIM2 CH2 (左侧电机PUL) - PB3 */
    gpio_init_struct.Pin = MOTOR0_PUL_GPIO_PIN;
    gpio_init_struct.Alternate = MOTOR0_TIM_GPIO_AF;
    HAL_GPIO_Init(MOTOR0_PUL_GPIO_PORT, &gpio_init_struct);
    printf("PB3 (TIM2_CH2) left PWM GPIO configured\n");

    /* 验证PB3配置 */
    if (HAL_GPIO_ReadPin(MOTOR0_PUL_GPIO_PORT, MOTOR0_PUL_GPIO_PIN) == GPIO_PIN_RESET)
    {
        printf("PB3 (TIM2_CH2) GPIO configured - PIN LOW\n");
    }
    else
    {
        printf("PB3 (TIM2_CH2) GPIO configured - PIN HIGH\n");
    }

    /* TIM2 CH2 (左后电机PUL) - PB3 */
    gpio_init_struct.Pin = MOTOR1_PUL_GPIO_PIN;
    gpio_init_struct.Alternate = MOTOR1_TIM_GPIO_AF;
    HAL_GPIO_Init(MOTOR1_PUL_GPIO_PORT, &gpio_init_struct);
    printf("PB3 (TIM2_CH2) GPIO configured\n");

    /* 验证PB3配置 */
    if (HAL_GPIO_ReadPin(MOTOR1_PUL_GPIO_PORT, MOTOR1_PUL_GPIO_PIN) == GPIO_PIN_RESET)
    {
        printf("PB3 (TIM2_CH2) GPIO configured - PIN LOW\n");
    }
    else
    {
        printf("PB3 (TIM2_CH2) GPIO configured - PIN HIGH\n");
    }

    /* TIM3 CH1 (右前电机PUL) - PB4 */
    gpio_init_struct.Pin = MOTOR2_PUL_GPIO_PIN;
    gpio_init_struct.Alternate = MOTOR2_TIM_GPIO_AF;
    HAL_GPIO_Init(MOTOR2_PUL_GPIO_PORT, &gpio_init_struct);
    printf("PB4 (TIM3_CH1) GPIO configured\n");

    /* TIM3 CH1 (右后电机PUL) - PB4 */
    gpio_init_struct.Pin = MOTOR3_PUL_GPIO_PIN;
    gpio_init_struct.Alternate = MOTOR3_TIM_GPIO_AF;
    HAL_GPIO_Init(MOTOR3_PUL_GPIO_PORT, &gpio_init_struct);

    /* 验证PB4配置 */
    if (HAL_GPIO_ReadPin(MOTOR3_PUL_GPIO_PORT, MOTOR3_PUL_GPIO_PIN) == GPIO_PIN_RESET)
    {
        printf("PB4 (TIM3_CH1) GPIO configured - PIN LOW\n");
    }
    else
    {
        printf("PB4 (TIM3_CH1) GPIO configured - PIN HIGH\n");
    }


    /* 初始状态设置 */
    MOTOR0_DIR(0);
    MOTOR1_DIR(0);
    MOTOR2_DIR(0);
    MOTOR3_DIR(0);
    STEPMOTOR_ENA(0);  /* 低电平使能 */
}

/* TIM MSP初始化回调函数 - 由HAL_TIM_PWM_Init自动调用 */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        /* 使能TIM2时钟 */
        __HAL_RCC_TIM2_CLK_ENABLE();

        /* 使能GPIOB时钟（PB3）*/
        __HAL_RCC_GPIOB_CLK_ENABLE();

        printf("TIM2 MSP Init OK - Clock enabled\n");

        /* 验证时钟是否真正使能 */
        if ((RCC->APB1LENR & RCC_APB1LENR_TIM2EN) != 0)
        {
            printf("TIM2 clock verification: ENABLED\n");
        }
        else
        {
            printf("TIM2 clock verification: FAILED\n");
        }

        HAL_NVIC_SetPriority(TIM2_IRQn, 6, 0);
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
    }
    else if (htim->Instance == TIM3)
    {
        /* 使能TIM3时钟 */
        __HAL_RCC_TIM3_CLK_ENABLE();

        /* 使能GPIOB时钟（PB4）*/
        __HAL_RCC_GPIOB_CLK_ENABLE();

        printf("TIM3 MSP Init OK - Clock enabled\n");

        /* 验证时钟是否真正使能 */
        if ((RCC->APB1LENR & RCC_APB1LENR_TIM3EN) != 0)
        {
            printf("TIM3 clock verification: ENABLED\n");
        }
        else
        {
            printf("TIM3 clock verification: FAILED\n");
        }

        HAL_NVIC_SetPriority(TIM3_IRQn, 6, 0);
        HAL_NVIC_EnableIRQ(TIM3_IRQn);
    }
    else if (htim->Instance == TIM1)
    {
        /* 使能TIM1时钟 */
        __HAL_RCC_TIM1_CLK_ENABLE();

        /* 使能GPIOA时钟（PA7）*/
        __HAL_RCC_GPIOA_CLK_ENABLE();

        printf("TIM1 MSP Init OK - Clock enabled\n");

        /* 验证时钟是否真正使能 */
        if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0)
        {
            printf("TIM1 clock verification: ENABLED\n");
        }
        else
        {
            printf("TIM1 clock verification: FAILED\n");
        }
    }
}

/* TIM MSP反初始化回调函数 */
void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        __HAL_RCC_TIM2_FORCE_RESET();
        __HAL_RCC_TIM2_RELEASE_RESET();
        __HAL_RCC_TIM2_CLK_DISABLE();
    }
    else if (htim->Instance == TIM3)
    {
        __HAL_RCC_TIM3_FORCE_RESET();
        __HAL_RCC_TIM3_RELEASE_RESET();
        __HAL_RCC_TIM3_CLK_DISABLE();
    }
}

/* TIM2 PWM初始化 (左侧两轮PB3 CH2) */
static void stepmotor_tim2_init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    printf("Starting TIM2 initialization for left motors...\n");

    MOTOR0_TIM_CLK_ENABLE();

    htim2.Instance = MOTOR0_TIM;
    htim2.Init.Prescaler = 240 - 1;  /* 240MHz / 240 = 1MHz */
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 1000 - 1;    /* 默认1kHz PWM */
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.RepetitionCounter = 0;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
    {
        printf("ERROR: TIM2 PWM Init failed\n");
        Error_Handler();
    }
    printf("TIM2 PWM Init OK\n");

    /* 验证TIM2时钟是否真正使能 */
    if ((RCC->APB1LENR & RCC_APB1LENR_TIM2EN) != 0)
    {
        printf("TIM2 clock verification: ENABLED\n");
    }
    else
    {
        printf("TIM2 clock verification: FAILED\n");
    }

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
    {
        printf("ERROR: TIM2 Clock Source Config failed\n");
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
    {
        printf("ERROR: TIM2 Master Config failed\n");
        Error_Handler();
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 500;  /* 50%占空比 */
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    /* 配置TIM2 CH2 (PB3) - 左侧前轮 */
    printf("Configuring TIM2 CH2 (PB3) left PWM channel...\n");
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, MOTOR0_TIM_CHANNEL) != HAL_OK)
    {
        printf("ERROR: TIM2 CH2 Config failed\n");
        Error_Handler();
    }
    printf("TIM2 CH2 (PB3) left PWM: configured successfully\n");

    /* 配置TIM2 CH2 (PB3) - 左后电机 */
    printf("Configuring TIM2 CH2 (PB3) shared left rear PWM channel...\n");
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, MOTOR1_TIM_CHANNEL) != HAL_OK)
    {
        printf("ERROR: TIM2 CH2 Config failed\n");
        Error_Handler();
    }
    printf("TIM2 CH2 (PB3) PWM: configured successfully\n");

    printf("TIM2 initialization complete for left motors\n");

    __HAL_TIM_CLEAR_IT(&htim2, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
}

/* TIM3 PWM初始化 (右前电机PB4 CH1) */
static void stepmotor_tim3_ch1_init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    MOTOR2_TIM_CLK_ENABLE();

    htim3.Instance = MOTOR2_TIM;
    htim3.Init.Prescaler = 240 - 1;  /* 240MHz / 240 = 1MHz */
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 1000 - 1;    /* 默认1kHz PWM */
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.RepetitionCounter = 0;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
    {
        printf("ERROR: TIM3 CH1 PWM Init failed\n");
        Error_Handler();
    }
    printf("TIM3 CH1 PWM Init OK\n");

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
    {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 500;  /* 50%占空比 */
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, MOTOR2_TIM_CHANNEL) != HAL_OK)
    {
        printf("ERROR: TIM3 CH1 Config failed\n");
        Error_Handler();
    }
    printf("TIM3 CH1 (PB4) configured\n");

    /* 配置TIM3 CH1 (PB4) - 右侧后轮 */
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, MOTOR3_TIM_CHANNEL) != HAL_OK)
    {
        printf("ERROR: TIM3 CH1 Config failed\n");
        Error_Handler();
    }
    printf("TIM3 CH1 (PB4) shared right rear configured\n");

    __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_UPDATE);
}

/**
 * @brief       步进电机初始化函数
 * @详细        初始化4个电机的GPIO和定时器PWM
 * @param       无
 * @retval      无
 */
void stepmotor_init(void)
{
    uint8_t i;

    printf("Starting stepmotor initialization...\n");

    /* GPIO初始化 */
    stepmotor_gpio_init();
    printf("GPIO initialization complete\n");

    /* 定时器初始化 */
    stepmotor_tim2_init();
    printf("TIM2 initialization complete\n");
    stepmotor_tim3_ch1_init();
    printf("TIM3 CH1 initialization complete\n");

    /* 初始化电机状态 */
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        g_motors[i].motor_id = i;
        g_motors[i].direction = 0;
        g_motors[i].target_pulses = 0;
        g_motors[i].current_pulses = 0;
        g_motors[i].pulse_frequency = 1000;
        g_motors[i].is_running = 0;
        g_motor_signed_pulses[i] = 0;

        switch (i)
        {
            case MOTOR_LEFT_FRONT:
                g_motors[i].htim = &htim2;
                g_motors[i].tim_channel = MOTOR0_TIM_CHANNEL;
                break;
            case MOTOR_LEFT_REAR:
                g_motors[i].htim = &htim2;
                g_motors[i].tim_channel = MOTOR1_TIM_CHANNEL;
                break;
            case MOTOR_RIGHT_FRONT:
                g_motors[i].htim = &htim3;
                g_motors[i].tim_channel = MOTOR2_TIM_CHANNEL;
                break;
            case MOTOR_RIGHT_REAR:
                g_motors[i].htim = &htim3;  /* 使用同一个TIM3 */
                g_motors[i].tim_channel = MOTOR3_TIM_CHANNEL;
                break;
        }
    }

    printf("Step motor init complete\n");
    printf("Motor config: 4x57step, 1.8deg/step, 16micro, %dpulses/circle\n", STEPMOTOR_PULSES_PER_REV);
    printf("Timers: left TIM2 CH2, right TIM3 CH1\n");
    printf("PUL Pins: LF/LR(PB3), RF/RR(PB4)\n");
    printf("DIR Pins: LF(PE2), LR(PC8), RF/RR(PE3)\n");

    /* 验证TIM2和TIM3寄存器状态 */
    printf("TIM2 Status: CR1=0x%08lX, CCER=0x%08lX\n", TIM2->CR1, TIM2->CCER);
    printf("TIM3 Status: CR1=0x%08lX, CCER=0x%08lX\n", TIM3->CR1, TIM3->CCER);
}

/**
 * @brief       使能所有步进电机
 * @详细        TB6600驱动器使能控制：
 *              - 低电平：电机使能（可以转动）
 *              - 高电平：电机失能（自由状态）
 * @param       无
 * @retval      无
 */
void stepmotor_enable(void)
{
    STEPMOTOR_ENA(0);  /* 低电平使能电机 */
}

/**
 * @brief       失能所有步进电机
 * @详细        失能后电机处于自由状态，可以手动转动
 * @param       无
 * @retval      无
 */
void stepmotor_disable(void)
{
    stepmotor_stop_all();
    STEPMOTOR_ENA(1);  /* 高电平失能电机 */
    printf("All step motors disabled\n");
}

/**
 * @brief       设置电机转动方向
 * @param       motor_id: 电机ID
 * @param       direction: 方向参数
 *              - 0：顺时针方向
 *              - 1：逆时针方向
 * @retval      无
 */
void stepmotor_set_direction(uint8_t motor_id, uint8_t direction)
{
    if (motor_id >= MOTOR_COUNT) return;
    if (direction > 1) direction = 1;

    if (g_motors[motor_id].direction == direction)
    {
        return;
    }

    g_motors[motor_id].direction = direction;

    switch (motor_id)
    {
        case MOTOR_LEFT_FRONT:
            MOTOR0_DIR(direction);
            break;
        case MOTOR_LEFT_REAR:
            MOTOR1_DIR(direction);
            break;
        case MOTOR_RIGHT_FRONT:
            MOTOR2_DIR(direction);
            break;
        case MOTOR_RIGHT_REAR:
            MOTOR3_DIR(direction);
            break;
    }

    vTaskDelay(pdMS_TO_TICKS(2));  /* DIR must be stable before STEP pulses restart. */
}

static void stepmotor_prepare_direction(uint8_t motor_id, uint8_t direction)
{
    if (motor_id >= MOTOR_COUNT) return;
    if (direction > 1) direction = 1;

    if (g_motors[motor_id].is_running && (g_motors[motor_id].direction != direction))
    {
        HAL_TIM_PWM_Stop(g_motors[motor_id].htim, g_motors[motor_id].tim_channel);
        g_motors[motor_id].is_running = 0;
    }

    stepmotor_set_direction(motor_id, direction);
}

/**
 * @brief       停止指定电机
 * @param       motor_id: 电机ID
 * @retval      无
 */
void stepmotor_stop_motor(uint8_t motor_id)
{
    if (motor_id >= MOTOR_COUNT) return;

    HAL_TIM_PWM_Stop(g_motors[motor_id].htim, g_motors[motor_id].tim_channel);
    g_motors[motor_id].is_running = 0;
    g_motors[motor_id].current_pulses = 0;
    g_motors[motor_id].target_pulses = 0;
}

/**
 * @brief       停止所有电机
 * @param       无
 * @retval      无
 */
/**
 * @brief       减速停止指定电机
 * @detail      先将电机速度逐渐降为0，然后再完全停止，避免电机响声
 * @param       motor_id: 电机ID
 * @retval      无
 */
static void stepmotor_slow_stop_motor(uint8_t motor_id)
{
    if (motor_id >= MOTOR_COUNT) return;

    uint32_t current_freq = g_motors[motor_id].pulse_frequency;

    if (current_freq > 0)
    {
        printf("Slowing down motor %d from %d Hz...\n", motor_id, current_freq);

        /* 逐步降低频率，从当前频率降到100Hz */
        uint32_t step_freq = current_freq;
        while (step_freq > 100)
        {
            step_freq = step_freq * 0.8;  /* 每次降低20% */
            if (step_freq < 100) step_freq = 100;

            stepmotor_set_frequency(motor_id, step_freq);
            vTaskDelay(20);  /* 短暂延时，让电机适应新频率 */
        }

        printf("Motor %d slowed down to 100 Hz\n", motor_id);

        /* 从100Hz降到0，步长更小 */
        for (step_freq = 100; step_freq > 0; step_freq -= 10)
        {
            if (step_freq < 10) step_freq = 0;

            stepmotor_set_frequency(motor_id, step_freq);
            vTaskDelay(30);  /* 更长的延时，确保平稳减速 */
        }

        printf("Motor %d stopped smoothly\n", motor_id);
    }

    /* 最后完全停止 */
    stepmotor_stop_motor(motor_id);
}

/**
 * @brief       停止所有电机（带减速）
 * @detail      先减速到0，再完全停止，避免电机响声
 * @param       无
 * @retval      无
 */
void stepmotor_stop_all_smooth(void)
{
    uint8_t i;
    
    printf("Starting smooth stop for all motors...\n");
    
    /* 对所有运行的电机进行平滑减速 */
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        if (g_motors[i].is_running && g_motors[i].pulse_frequency > 0)
        {
            stepmotor_slow_stop_motor(i);
        }
    }
    
    /* 所有电机减速完成后，统一失能 */
    vTaskDelay(10);  /* 延时10ms，确保电机完全停止 */
    STEPMOTOR_ENA(1);  /* 高电平失能电机 */
    printf("All motors disabled after smooth stop\n");
}

/**
 * @brief       停止所有电机
 * @param       无
 * @retval      无
 */
void stepmotor_stop_all(void)
{
    uint8_t i;
    
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        stepmotor_stop_motor(i);
    }
}

void stepmotor_reset_side_pulses(void)
{
    uint8_t i;

    taskENTER_CRITICAL();

    /* 清零左右轮累计脉冲。开机初始化或需要重新设定导航原点时调用。 */
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        g_motor_signed_pulses[i] = 0;
    }

    taskEXIT_CRITICAL();
}

static void stepmotor_count_one_pulse(uint8_t motor_id)
{
    if (motor_id >= MOTOR_COUNT)
    {
        return;
    }

    if (!g_motors[motor_id].is_running)
    {
        return;
    }

    if (g_motors[motor_id].direction == 0)
    {
        g_motor_signed_pulses[motor_id]++;
    }
    else
    {
        g_motor_signed_pulses[motor_id]--;
    }

    if (g_motors[motor_id].target_pulses != 0xFFFFFFFFU)
    {
        if (g_motors[motor_id].current_pulses < 0xFFFFFFFFU)
        {
            g_motors[motor_id].current_pulses++;
        }
    }
}

void stepmotor_timer_period_elapsed(TIM_TypeDef *tim)
{
    if (tim == TIM2)
    {
        stepmotor_count_one_pulse(MOTOR_LEFT_FRONT);
        stepmotor_count_one_pulse(MOTOR_LEFT_REAR);
    }
    else if (tim == TIM3)
    {
        stepmotor_count_one_pulse(MOTOR_RIGHT_FRONT);
        stepmotor_count_one_pulse(MOTOR_RIGHT_REAR);
    }
}

void stepmotor_tim2_irq_handler(void)
{
    HAL_TIM_IRQHandler(&htim2);
}

void stepmotor_tim3_irq_handler(void)
{
    HAL_TIM_IRQHandler(&htim3);
}

void stepmotor_odometry_update(float dt_s)
{
    (void)dt_s;
    /* Pulse accumulation is interrupt driven by TIM2/TIM3 update events. */
}

void stepmotor_get_side_pulses(int64_t *left_pulses, int64_t *right_pulses)
{
    int64_t left_sum;
    int64_t right_sum;

    /*
     * 每侧有前后两个电机，理论上同侧两个轮子的脉冲相同。
     * 这里取平均值作为该侧车轮脉冲，减少某个电机状态不同步带来的影响。
     */
    taskENTER_CRITICAL();
    left_sum = g_motor_signed_pulses[MOTOR_LEFT_FRONT] + g_motor_signed_pulses[MOTOR_LEFT_REAR];
    right_sum = g_motor_signed_pulses[MOTOR_RIGHT_FRONT] + g_motor_signed_pulses[MOTOR_RIGHT_REAR];
    taskEXIT_CRITICAL();

    if (left_pulses != NULL)
    {
        *left_pulses = left_sum / 2;
    }

    if (right_pulses != NULL)
    {
        *right_pulses = right_sum / 2;
    }
}

/**
 * @brief       检查电机是否运行
 * @param       motor_id: 电机ID
 * @retval      运行状态：1=运行中，0=停止
 */
uint8_t stepmotor_is_running(uint8_t motor_id)
{
    if (motor_id >= MOTOR_COUNT) return 0;
    return g_motors[motor_id].is_running;
}

/**
 * @brief       设置电机PWM频率
 * @param       motor_id: 电机ID
 * @param       frequency: PWM频率(Hz)
 * @retval      无
 */
static void stepmotor_set_frequency(uint8_t motor_id, uint32_t frequency)
{
    uint32_t period;

    if (motor_id >= MOTOR_COUNT) return;
    if (frequency == 0) frequency = 1;

    /* 计算ARR值：1MHz / frequency */
    period = 1000000 / frequency - 1;
    if (period > 65535) period = 65535;

    if ((g_motors[motor_id].pulse_frequency == frequency) &&
        (g_motors[motor_id].htim->Instance->ARR == period))
    {
        return;
    }

    g_motors[motor_id].htim->Instance->ARR = period;

    /* 根据通道设置对应的CCR寄存器 */
    switch (g_motors[motor_id].tim_channel)
    {
        case TIM_CHANNEL_1:
            g_motors[motor_id].htim->Instance->CCR1 = period / 2;
            break;
        case TIM_CHANNEL_2:
            g_motors[motor_id].htim->Instance->CCR2 = period / 2;
            break;
        case TIM_CHANNEL_3:
            g_motors[motor_id].htim->Instance->CCR3 = period / 2;
            break;
        case TIM_CHANNEL_4:
            g_motors[motor_id].htim->Instance->CCR4 = period / 2;
            break;
    }

    {
        TIM_TypeDef *tim = g_motors[motor_id].htim->Instance;
        uint32_t update_it_enabled = tim->DIER & TIM_DIER_UIE;

        if (update_it_enabled != 0U)
        {
            __HAL_TIM_DISABLE_IT(g_motors[motor_id].htim, TIM_IT_UPDATE);
        }

        tim->CNT = 0;
        tim->EGR = TIM_EGR_UG;
        __HAL_TIM_CLEAR_IT(g_motors[motor_id].htim, TIM_IT_UPDATE);

        if (update_it_enabled != 0U)
        {
            __HAL_TIM_ENABLE_IT(g_motors[motor_id].htim, TIM_IT_UPDATE);
        }
    }

    g_motors[motor_id].pulse_frequency = frequency;
}

/**
 * @brief       控制电机转动指定角度（非阻塞版本）
 * @详细        设置电机转动指定角度，立即返回，不阻塞调用任务
 * @param       angle: 转动角度（度），正数前进，负数后退
 * @retval      无
 */
void stepmotor_move_angle(int angle)
{
    uint32_t pulses;
    uint8_t direction;
    uint8_t i;

    /* 参数检查 */
    if (angle == 0) return;

    /* 确定方向和脉冲数 */
    if (angle > 0)
    {
        direction = 0;  /* 前进方向 */
        pulses = (uint32_t)(angle * STEPMOTOR_PULSES_PER_REV / 360);
    }
    else
    {
        direction = 1;  /* 后退方向 */
        angle = -angle;
        pulses = (uint32_t)(angle * STEPMOTOR_PULSES_PER_REV / 360);
    }

    if (pulses == 0) pulses = 1;

    printf("Moving %d degrees (%s), pulses: %d\n",
           angle, direction ? "backward" : "forward", pulses);

    /* 设置所有电机方向 */
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        stepmotor_set_direction(i, direction);
        g_motors[i].target_pulses = pulses;
        g_motors[i].current_pulses = 0;
    }

    /* 设置PWM频率（约1000Hz）*/
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        stepmotor_set_frequency(i, 1000);
        HAL_TIM_PWM_Start(g_motors[i].htim, g_motors[i].tim_channel);
        g_motors[i].is_running = 1;
    }

    printf("Movement started (non-blocking)!\n");
}
/**
 * @brief       更新电机脉冲计数（在任务循环中调用）
 * @详细        检查并更新运行中电机的脉冲计数，停止已完成的电机
 * @param       无
 * @retval      无
 */
void stepmotor_update_pulses(void)
{
    uint8_t i;
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        if (g_motors[i].is_running)
        {
            if (g_motors[i].current_pulses >= g_motors[i].target_pulses)
            {
                stepmotor_stop_motor(i);
                printf("Motor %d movement completed\n", i);
            }
        }
    }
}

/**
 * @brief       控制左右电机速度
 * @详细        分别控制左边和右边电机的速度
 * @param       left_speed: 左边电机速度（-100到100，负数反转）
 * @param       right_speed: 右边电机速度（-100到100，负数反转）
 * @retval      无
 */
void stepmotor_move_speed(int16_t left_speed, int16_t right_speed)
{
    uint32_t frequency;
    uint8_t direction;

    /* 参数限制 */
    if (left_speed > 100) left_speed = 100;
    if (left_speed < -100) left_speed = -100;
    if (right_speed > 100) right_speed = 100;
    if (right_speed < -100) right_speed = -100;

    /* 处理左边电机（左前、左后）*/
    if (left_speed == 0)
    {
        stepmotor_stop_motor(MOTOR_LEFT_FRONT);
        stepmotor_stop_motor(MOTOR_LEFT_REAR);
    }
    else
    {
        direction = (left_speed > 0) ? 0 : 1;
        frequency = (uint32_t)(abs(left_speed) * 50);  /* 16细分：最大5kHz */
        stepmotor_prepare_direction(MOTOR_LEFT_FRONT, direction);
        stepmotor_prepare_direction(MOTOR_LEFT_REAR, direction);

        stepmotor_set_frequency(MOTOR_LEFT_FRONT, frequency);
        stepmotor_set_frequency(MOTOR_LEFT_REAR, frequency);

        (void)HAL_TIM_PWM_Start(g_motors[MOTOR_LEFT_FRONT].htim, g_motors[MOTOR_LEFT_FRONT].tim_channel);
        (void)HAL_TIM_PWM_Start(g_motors[MOTOR_LEFT_REAR].htim, g_motors[MOTOR_LEFT_REAR].tim_channel);

        g_motors[MOTOR_LEFT_FRONT].is_running = 1;
        g_motors[MOTOR_LEFT_REAR].is_running = 1;
        /* 对于速度控制模式，设置很大的目标脉冲数使其持续运行 */
        g_motors[MOTOR_LEFT_FRONT].target_pulses = 0xFFFFFFFF;
        g_motors[MOTOR_LEFT_REAR].target_pulses = 0xFFFFFFFF;
        g_motors[MOTOR_LEFT_FRONT].current_pulses = 0;
        g_motors[MOTOR_LEFT_REAR].current_pulses = 0;

    }

    /* 处理右边电机（右前、右后）*/
    if (right_speed == 0)
    {
        stepmotor_stop_motor(MOTOR_RIGHT_FRONT);
        stepmotor_stop_motor(MOTOR_RIGHT_REAR);
    }
    else
    {
        direction = (right_speed > 0) ? 0 : 1;
        frequency = (uint32_t)(abs(right_speed) * 50);  /* 16细分：最大5kHz */
        stepmotor_prepare_direction(MOTOR_RIGHT_FRONT, direction);
        stepmotor_prepare_direction(MOTOR_RIGHT_REAR, direction);

        stepmotor_set_frequency(MOTOR_RIGHT_FRONT, frequency);
        stepmotor_set_frequency(MOTOR_RIGHT_REAR, frequency);

        (void)HAL_TIM_PWM_Start(g_motors[MOTOR_RIGHT_FRONT].htim, g_motors[MOTOR_RIGHT_FRONT].tim_channel);
        (void)HAL_TIM_PWM_Start(g_motors[MOTOR_RIGHT_REAR].htim, g_motors[MOTOR_RIGHT_REAR].tim_channel);

        g_motors[MOTOR_RIGHT_FRONT].is_running = 1;
        g_motors[MOTOR_RIGHT_REAR].is_running = 1;
        /* 对于速度控制模式，设置很大的目标脉冲数使其持续运行 */
        g_motors[MOTOR_RIGHT_FRONT].target_pulses = 0xFFFFFFFF;
        g_motors[MOTOR_RIGHT_REAR].target_pulses = 0xFFFFFFFF;
        g_motors[MOTOR_RIGHT_FRONT].current_pulses = 0;
        g_motors[MOTOR_RIGHT_REAR].current_pulses = 0;
    }
}
