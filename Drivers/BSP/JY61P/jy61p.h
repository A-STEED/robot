/**
 ****************************************************************************************************
 * @file        jy61p.h
 * @brief       JY61P IMU driver, UART protocol 0x55 frames
 ****************************************************************************************************
 */

#ifndef __JY61P_H
#define __JY61P_H

#include "./SYSTEM/sys/sys.h"
#include "stm32h7xx_hal.h"

/*
 * Default wiring:
 *   STM32 PA2(USART2_TX) -> JY61P RX
 *   STM32 PA3(USART2_RX) <- JY61P TX
 *   GND must be common.
 *
 * Many JY61P modules ship with 9600 baud. If your module was changed by the
 * PC tool, update JY61P_UART_BAUD_RATE here to match it.
 */
#define JY61P_UART                       USART2
#define JY61P_UART_IRQn                  USART2_IRQn
#define JY61P_UART_IRQHandler            USART2_IRQHandler
#define JY61P_UART_CLK_ENABLE()          do{ __HAL_RCC_USART2_CLK_ENABLE(); }while(0)
#define JY61P_UART_BAUD_RATE             9600U

#define JY61P_TX_GPIO_PORT               GPIOA
#define JY61P_TX_GPIO_PIN                GPIO_PIN_2
#define JY61P_TX_GPIO_AF                 GPIO_AF7_USART2
#define JY61P_TX_GPIO_CLK_ENABLE()       do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)

#define JY61P_RX_GPIO_PORT               GPIOA
#define JY61P_RX_GPIO_PIN                GPIO_PIN_3
#define JY61P_RX_GPIO_AF                 GPIO_AF7_USART2
#define JY61P_RX_GPIO_CLK_ENABLE()       do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)

#define JY61P_FRAME_LEN                  11U
#define JY61P_FRAME_HEAD                 0x55U
#define JY61P_FRAME_ACCEL                0x51U
#define JY61P_FRAME_GYRO                 0x52U
#define JY61P_FRAME_ANGLE                0x53U

typedef struct {
    float ax;
    float ay;
    float az;
    float temperature;
} JY61P_Accel_t;

typedef struct {
    float gx;
    float gy;
    float gz;
    float temperature;
} JY61P_Gyro_t;

typedef struct {
    float roll;
    float pitch;
    float yaw;
    float temperature;
    uint32_t tick;
} JY61P_Angle_t;

extern UART_HandleTypeDef g_jy61p_uart_handle;

uint8_t jy61p_init(void);
uint8_t jy61p_check(void);
uint8_t jy61p_get_angles_checked(JY61P_Angle_t *angles);
void jy61p_get_angles(JY61P_Angle_t *angles);
void jy61p_get_accel(JY61P_Accel_t *accel);
void jy61p_get_gyro(JY61P_Gyro_t *gyro);
void jy61p_get_debug_counts(uint32_t *rx_bytes,
                            uint32_t *accel_frames,
                            uint32_t *gyro_frames,
                            uint32_t *angle_frames,
                            uint32_t *checksum_errors);
float jy61p_get_last_temperature(void);
uint8_t jy61p_calibrate(void);
uint8_t jy61p_zero_yaw(void);
void jy61p_reset(void);
void jy61p_uart_rx_cplt_callback(UART_HandleTypeDef *huart);
void jy61p_irq_handler(void);

#endif
