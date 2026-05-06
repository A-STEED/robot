/**
 ****************************************************************************************************
 * @file        jy61p.c
 * @brief       JY61P IMU driver, UART protocol parser
 ****************************************************************************************************
 */

#include "./BSP/JY61P/jy61p.h"
#include "./SYSTEM/delay/delay.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdio.h>

UART_HandleTypeDef g_jy61p_uart_handle;

static uint8_t g_jy61p_rx_byte;
static uint8_t g_jy61p_frame[JY61P_FRAME_LEN];
static uint8_t g_jy61p_frame_index;
static volatile uint8_t g_jy61p_angle_valid;
static volatile uint32_t g_jy61p_last_frame_tick;
static volatile uint32_t g_jy61p_rx_bytes;
static volatile uint32_t g_jy61p_accel_frames;
static volatile uint32_t g_jy61p_gyro_frames;
static volatile uint32_t g_jy61p_angle_frames;
static volatile uint32_t g_jy61p_checksum_errors;
static JY61P_Angle_t g_jy61p_angles;
static JY61P_Accel_t g_jy61p_accel;
static JY61P_Gyro_t g_jy61p_gyro;

static uint8_t jy61p_send_cmd(const uint8_t cmd[5])
{
    return (HAL_UART_Transmit(&g_jy61p_uart_handle,
                              (uint8_t *)cmd,
                              5U,
                              100U) == HAL_OK) ? 0U : 1U;
}

static int16_t jy61p_i16(uint8_t low, uint8_t high)
{
    return (int16_t)((uint16_t)low | ((uint16_t)high << 8));
}

static uint8_t jy61p_frame_checksum_ok(const uint8_t *frame)
{
    uint8_t i;
    uint8_t sum = 0;

    for (i = 0; i < (JY61P_FRAME_LEN - 1U); i++)
    {
        sum = (uint8_t)(sum + frame[i]);
    }

    return (sum == frame[JY61P_FRAME_LEN - 1U]);
}

static void jy61p_parse_frame(const uint8_t *frame)
{
    int16_t x;
    int16_t y;
    int16_t z;
    int16_t temp;

    if (!jy61p_frame_checksum_ok(frame))
    {
        g_jy61p_checksum_errors++;
        return;
    }

    x = jy61p_i16(frame[2], frame[3]);
    y = jy61p_i16(frame[4], frame[5]);
    z = jy61p_i16(frame[6], frame[7]);
    temp = jy61p_i16(frame[8], frame[9]);

    switch (frame[1])
    {
        case JY61P_FRAME_ACCEL:
            {
                UBaseType_t saved_mask = taskENTER_CRITICAL_FROM_ISR();
                g_jy61p_accel.ax = (float)x / 32768.0f * 16.0f;
                g_jy61p_accel.ay = (float)y / 32768.0f * 16.0f;
                g_jy61p_accel.az = (float)z / 32768.0f * 16.0f;
                g_jy61p_accel.temperature = (float)temp / 100.0f;
                g_jy61p_accel_frames++;
                taskEXIT_CRITICAL_FROM_ISR(saved_mask);
            }
            break;

        case JY61P_FRAME_GYRO:
            {
                UBaseType_t saved_mask = taskENTER_CRITICAL_FROM_ISR();
                g_jy61p_gyro.gx = (float)x / 32768.0f * 2000.0f;
                g_jy61p_gyro.gy = (float)y / 32768.0f * 2000.0f;
                g_jy61p_gyro.gz = (float)z / 32768.0f * 2000.0f;
                g_jy61p_gyro.temperature = (float)temp / 100.0f;
                g_jy61p_gyro_frames++;
                taskEXIT_CRITICAL_FROM_ISR(saved_mask);
            }
            break;

        case JY61P_FRAME_ANGLE:
            {
                UBaseType_t saved_mask = taskENTER_CRITICAL_FROM_ISR();
                g_jy61p_angles.roll = (float)x / 32768.0f * 180.0f;
                g_jy61p_angles.pitch = (float)y / 32768.0f * 180.0f;
                g_jy61p_angles.yaw = (float)z / 32768.0f * 180.0f;
                g_jy61p_angles.temperature = (float)temp / 100.0f;
                g_jy61p_angles.tick = HAL_GetTick();
                g_jy61p_last_frame_tick = g_jy61p_angles.tick;
                g_jy61p_angle_valid = 1;
                g_jy61p_angle_frames++;
                taskEXIT_CRITICAL_FROM_ISR(saved_mask);
            }
            break;

        default:
            break;
    }
}

static void jy61p_parse_byte(uint8_t byte)
{
    if (g_jy61p_frame_index == 0U)
    {
        if (byte != JY61P_FRAME_HEAD)
        {
            return;
        }
    }
    else if (g_jy61p_frame_index == 1U)
    {
        if ((byte != JY61P_FRAME_ACCEL) &&
            (byte != JY61P_FRAME_GYRO) &&
            (byte != JY61P_FRAME_ANGLE))
        {
            g_jy61p_frame_index = 0;
            return;
        }
    }

    g_jy61p_frame[g_jy61p_frame_index++] = byte;

    if (g_jy61p_frame_index >= JY61P_FRAME_LEN)
    {
        jy61p_parse_frame(g_jy61p_frame);
        g_jy61p_frame_index = 0;
    }
}

static void jy61p_uart_gpio_init(void)
{
    GPIO_InitTypeDef gpio_init_struct = {0};

    JY61P_TX_GPIO_CLK_ENABLE();
    JY61P_RX_GPIO_CLK_ENABLE();

    gpio_init_struct.Pin = JY61P_TX_GPIO_PIN;
    gpio_init_struct.Mode = GPIO_MODE_AF_PP;
    gpio_init_struct.Pull = GPIO_PULLUP;
    gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio_init_struct.Alternate = JY61P_TX_GPIO_AF;
    HAL_GPIO_Init(JY61P_TX_GPIO_PORT, &gpio_init_struct);

    gpio_init_struct.Pin = JY61P_RX_GPIO_PIN;
    gpio_init_struct.Alternate = JY61P_RX_GPIO_AF;
    HAL_GPIO_Init(JY61P_RX_GPIO_PORT, &gpio_init_struct);
}

uint8_t jy61p_init(void)
{
    memset(&g_jy61p_angles, 0, sizeof(g_jy61p_angles));
    memset(&g_jy61p_accel, 0, sizeof(g_jy61p_accel));
    memset(&g_jy61p_gyro, 0, sizeof(g_jy61p_gyro));
    g_jy61p_frame_index = 0;
    g_jy61p_angle_valid = 0;
    g_jy61p_last_frame_tick = 0;
    g_jy61p_rx_bytes = 0;
    g_jy61p_accel_frames = 0;
    g_jy61p_gyro_frames = 0;
    g_jy61p_angle_frames = 0;
    g_jy61p_checksum_errors = 0;

    JY61P_UART_CLK_ENABLE();
    jy61p_uart_gpio_init();

    g_jy61p_uart_handle.Instance = JY61P_UART;
    g_jy61p_uart_handle.Init.BaudRate = JY61P_UART_BAUD_RATE;
    g_jy61p_uart_handle.Init.WordLength = UART_WORDLENGTH_8B;
    g_jy61p_uart_handle.Init.StopBits = UART_STOPBITS_1;
    g_jy61p_uart_handle.Init.Parity = UART_PARITY_NONE;
    g_jy61p_uart_handle.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    g_jy61p_uart_handle.Init.Mode = UART_MODE_TX_RX;

    if (HAL_UART_Init(&g_jy61p_uart_handle) != HAL_OK)
    {
        return 1;
    }

    HAL_NVIC_SetPriority(JY61P_UART_IRQn, 5, 1);
    HAL_NVIC_EnableIRQ(JY61P_UART_IRQn);

    if (HAL_UART_Receive_IT(&g_jy61p_uart_handle, &g_jy61p_rx_byte, 1) != HAL_OK)
    {
        return 1;
    }

    printf("JY61P UART init OK, USART2 PA2/PA3, baud=%lu\r\n", (unsigned long)JY61P_UART_BAUD_RATE);
    return 0;
}

uint8_t jy61p_check(void)
{
    uint32_t start_tick = HAL_GetTick();

    while ((HAL_GetTick() - start_tick) < 1500U)
    {
        if (g_jy61p_angle_valid != 0U)
        {
            return 0;
        }
        delay_ms(10);
    }

    return 1;
}

uint8_t jy61p_get_angles_checked(JY61P_Angle_t *angles)
{
    uint32_t now_tick;

    if (angles == NULL)
    {
        return 1;
    }

    taskENTER_CRITICAL();
    *angles = g_jy61p_angles;
    taskEXIT_CRITICAL();

    if (g_jy61p_angle_valid == 0U)
    {
        return 1;
    }

    now_tick = HAL_GetTick();
    if ((now_tick - angles->tick) > 500U)
    {
        return 1;
    }

    return 0;
}

void jy61p_get_angles(JY61P_Angle_t *angles)
{
    (void)jy61p_get_angles_checked(angles);
}

void jy61p_get_accel(JY61P_Accel_t *accel)
{
    if (accel == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    *accel = g_jy61p_accel;
    taskEXIT_CRITICAL();
}

void jy61p_get_gyro(JY61P_Gyro_t *gyro)
{
    if (gyro == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    *gyro = g_jy61p_gyro;
    taskEXIT_CRITICAL();
}

void jy61p_get_debug_counts(uint32_t *rx_bytes,
                            uint32_t *accel_frames,
                            uint32_t *gyro_frames,
                            uint32_t *angle_frames,
                            uint32_t *checksum_errors)
{
    taskENTER_CRITICAL();
    if (rx_bytes != NULL)
    {
        *rx_bytes = g_jy61p_rx_bytes;
    }
    if (accel_frames != NULL)
    {
        *accel_frames = g_jy61p_accel_frames;
    }
    if (gyro_frames != NULL)
    {
        *gyro_frames = g_jy61p_gyro_frames;
    }
    if (angle_frames != NULL)
    {
        *angle_frames = g_jy61p_angle_frames;
    }
    if (checksum_errors != NULL)
    {
        *checksum_errors = g_jy61p_checksum_errors;
    }
    taskEXIT_CRITICAL();
}

float jy61p_get_last_temperature(void)
{
    float temperature;

    taskENTER_CRITICAL();
    temperature = g_jy61p_angles.temperature;
    taskEXIT_CRITICAL();

    return temperature;
}

uint8_t jy61p_calibrate(void)
{
    /*
     * Power-on behavior required by the robot:
     * zero the current Z-axis/yaw angle after the JY61P is online.
     *
     * Note: the vendor Z-axis zero command only works when the module is using
     * the 6-axis algorithm. In 9-axis mode yaw is an absolute heading and cannot
     * be zeroed by this command.
     */
    return jy61p_zero_yaw();
}

uint8_t jy61p_zero_yaw(void)
{
    static const uint8_t unlock_cmd[5] = {0xFFU, 0xAAU, 0x69U, 0x88U, 0xB5U};
    static const uint8_t zero_z_cmd[5] = {0xFFU, 0xAAU, 0x01U, 0x04U, 0x00U};
    static const uint8_t save_cmd[5]   = {0xFFU, 0xAAU, 0x00U, 0x00U, 0x00U};

    if (jy61p_send_cmd(unlock_cmd) != 0U)
    {
        return 1U;
    }

    vTaskDelay(pdMS_TO_TICKS(200));

    if (jy61p_send_cmd(zero_z_cmd) != 0U)
    {
        return 1U;
    }

    vTaskDelay(pdMS_TO_TICKS(3000));

    if (jy61p_send_cmd(save_cmd) != 0U)
    {
        return 1U;
    }

    taskENTER_CRITICAL();
    memset(&g_jy61p_angles, 0, sizeof(g_jy61p_angles));
    g_jy61p_angle_valid = 0;
    g_jy61p_last_frame_tick = 0;
    taskEXIT_CRITICAL();

    return 0U;
}

void jy61p_reset(void)
{
    HAL_UART_AbortReceive_IT(&g_jy61p_uart_handle);
    g_jy61p_frame_index = 0;
    (void)HAL_UART_Receive_IT(&g_jy61p_uart_handle, &g_jy61p_rx_byte, 1);
}

void jy61p_uart_rx_cplt_callback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != JY61P_UART)
    {
        return;
    }

    g_jy61p_rx_bytes++;
    jy61p_parse_byte(g_jy61p_rx_byte);
    (void)HAL_UART_Receive_IT(&g_jy61p_uart_handle, &g_jy61p_rx_byte, 1);
}

void jy61p_irq_handler(void)
{
    HAL_UART_IRQHandler(&g_jy61p_uart_handle);
}
