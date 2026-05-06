/**
 ****************************************************************************************************
 * @file        mpu6050.h
 * @version     V1.0
 * @brief       MPU6050六轴传感器驱�? ****************************************************************************************************
 * @attention   Waiken-Smart 自动�? *
 * 实验平台:    STM32H723ZGT6系统�? * 
 * I2C接口:     PB6=I2C1_SCL, PB7=I2C1_SDA
 *
 ****************************************************************************************************
 */

#ifndef __MPU6050_H
#define __MPU6050_H

#include "./SYSTEM/sys/sys.h"
#include "stm32h7xx_hal.h"
#include "math.h"

/* MPU6050 I2C地址 */
#define MPU6050_ADDR            0x68    /* MPU6050的I2C从机地址 */
#define MPU6050_ADDR_W          (MPU6050_ADDR << 1)    /* 写地址 */
#define MPU6050_ADDR_R          ((MPU6050_ADDR << 1) | 1) /* 读地址 */

/* MPU6050寄存器地址 */
#define MPU6050_SMPLRT_DIV      0x19    /* 采样率分频器 */
#define MPU6050_CONFIG          0x1A    /* 配置寄存�?*/
#define MPU6050_GYRO_CONFIG     0x1B    /* 陀螺仪配置 */
#define MPU6050_ACCEL_CONFIG    0x1C    /* 加速度计配�?*/
#define MPU6050_INT_PIN_CFG     0x37    /* 中断引脚配置 */
#define MPU6050_INT_ENABLE      0x38    /* 中断使能 */
#define MPU6050_INT_STATUS      0x3A    /* 中断状�?*/
#define MPU6050_ACCEL_XOUT_H    0x3B    /* 加速度计X轴高字节 */
#define MPU6050_ACCEL_XOUT_L    0x3C    /* 加速度计X轴低字节 */
#define MPU6050_ACCEL_YOUT_H    0x3D    /* 加速度计Y轴高字节 */
#define MPU6050_ACCEL_YOUT_L    0x3E    /* 加速度计Y轴低字节 */
#define MPU6050_ACCEL_ZOUT_H    0x3F    /* 加速度计Z轴高字节 */
#define MPU6050_ACCEL_ZOUT_L    0x40    /* 加速度计Z轴低字节 */
#define MPU6050_TEMP_OUT_H      0x41    /* 温度高字�?*/
#define MPU6050_TEMP_OUT_L      0x42    /* 温度低字�?*/
#define MPU6050_GYRO_XOUT_H     0x43    /* 陀螺仪X轴高字节 */
#define MPU6050_GYRO_XOUT_L     0x44    /* 陀螺仪X轴低字节 */
#define MPU6050_GYRO_YOUT_H     0x45    /* 陀螺仪Y轴高字节 */
#define MPU6050_GYRO_YOUT_L     0x46    /* 陀螺仪Y轴低字节 */
#define MPU6050_GYRO_ZOUT_H     0x47    /* 陀螺仪Z轴高字节 */
#define MPU6050_GYRO_ZOUT_L     0x48    /* 陀螺仪Z轴低字节 */
#define MPU6050_PWR_MGMT_1      0x6B    /* 电源管理1 */
#define MPU6050_PWR_MGMT_2      0x6C    /* 电源管理2 */
#define MPU6050_WHO_AM_I        0x75    /* 器件ID */

/* 陀螺仪量程选择 */
#define MPU6050_GYRO_RANGE_250DPS    0x00    /* ±250 °/s */
#define MPU6050_GYRO_RANGE_500DPS    0x01    /* ±500 °/s */
#define MPU6050_GYRO_RANGE_1000DPS   0x02    /* ±1000 °/s */
#define MPU6050_GYRO_RANGE_2000DPS   0x03    /* ±2000 °/s */

/* 加速度计量程选择 */
#define MPU6050_ACCEL_RANGE_2G        0x00    /* ±2g */
#define MPU6050_ACCEL_RANGE_4G        0x01    /* ±4g */
#define MPU6050_ACCEL_RANGE_8G        0x02    /* ±8g */
#define MPU6050_ACCEL_RANGE_16G       0x03    /* ±16g */

/* I2C接口定义 */
extern I2C_HandleTypeDef hi2c1;          /* I2C1句柄 */
#define MPU6050_I2C_HANDLE     hi2c1    /* I2C1句柄 */

/* MPU6050数据精度 */
#define GYRO_CALIBRATION_SAMPLES    1000    /* 陀螺仪校准采样次数 */
#define FILTER_WINDOW_SIZE          10      /* 滤波窗口大小 */

/* 数据结构�?*/
typedef struct {
    int16_t ax, ay, az;        /* 加速度计原始数�?*/
    int16_t gx, gy, gz;        /* 陀螺仪原始数据 */
    int16_t temp;              /* 温度原始数据 */
} MPU6050_RawData_t;

typedef struct {
    float ax, ay, az;          /* 加速度计数�?g) */
    float gx, gy, gz;          /* 陀螺仪数据(°/s) */
    float temp;                /* 温度数据(°C) */
} MPU6050_Data_t;

typedef struct {
    float roll;                /* 横滚�?°) */
    float pitch;               /* 俯仰�?°) */
    float yaw;                 /* 偏航�?°) */
    float gyro_x_bias;         /* 陀螺仪X轴零�?*/
    float gyro_y_bias;         /* 陀螺仪Y轴零�?*/
    float gyro_z_bias;         /* 陀螺仪Z轴零�?*/
    uint8_t is_calibrated;     /* 校准标志 */
} MPU6050_Angle_t;

/* 函数声明 */
uint8_t mpu6050_init(void);                                    /* MPU6050初始�?*/
uint8_t mpu6050_check(void);                                    /* 检查MPU6050是否正常 */
uint8_t mpu6050_read_raw_checked(MPU6050_RawData_t *raw_data);
void mpu6050_read_raw(MPU6050_RawData_t *raw_data);            /* 读取原始数据 */
uint8_t mpu6050_read_data_checked(MPU6050_Data_t *data);
void mpu6050_read_data(MPU6050_Data_t *data);
float mpu6050_get_last_temperature(void);                  /* 读取处理后数�?*/
uint8_t mpu6050_calibrate(void);                                /* 陀螺仪校准 */
uint8_t mpu6050_get_angles_checked(MPU6050_Angle_t *angles, float dt);
void mpu6050_get_angles(MPU6050_Angle_t *angles, float dt);    /* 获取角度数据 */
void mpu6050_reset(void);                                       /* 复位MPU6050 */

/* 内部函数 */
uint8_t mpu6050_write_reg(uint8_t reg, uint8_t data);         /* 写寄存器 */
uint8_t mpu6050_read_reg(uint8_t reg, uint8_t *data);          /* 读单个寄存器 */
uint8_t mpu6050_read_regs(uint8_t reg, uint8_t *buf, uint8_t len); /* 读多个寄存器 */

#endif