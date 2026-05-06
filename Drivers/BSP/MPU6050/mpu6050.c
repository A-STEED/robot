/**
 ****************************************************************************************************
 * @file        mpu6050.c
 * @version     V1.0
 * @brief       MPU6050六轴传感器驱�? ****************************************************************************************************
 * @attention   Waiken-Smart 自动�? *
 * 实验平台:    STM32H723ZGT6系统�? * I2C接口:     PB6=I2C1_SCL, PB7=I2C1_SDA
 *
 ****************************************************************************************************
 */

#include "mpu6050.h"
#include "./SYSTEM/delay/delay.h"
#include "stdio.h"

/* 全局变量 */

static MPU6050_Data_t mpu_data = {0};           /* MPU6050数据 */
static MPU6050_Angle_t mpu_angles = {0};        /* 角度数据 */
static MPU6050_RawData_t mpu_raw = {0};         /* 原始数据 */

static float gyro_scale_factor = 131.0f;        /* 陀螺仪比例因子(±250°/s) */
static float accel_scale_factor = 16384.0f;     /* 加速度计比例因�?±2g) */

/* 互补滤波器参�?*/
#define FILTER_GAIN 0.98f                        /* 互补滤波器增�?*/
#define MPU6050_I2C_TIMEOUT_MS 10U

/**
 * @brief       MPU6050写寄存器
 * @param       reg : 寄存器地址
 * @param       data : 要写入的数据
 * @retval      0: 成功, 1: 失败
 */
static void mpu6050_i2c_recover(void)
{
    HAL_I2C_DeInit(&MPU6050_I2C_HANDLE);
    HAL_I2C_Init(&MPU6050_I2C_HANDLE);
}

uint8_t mpu6050_write_reg(uint8_t reg, uint8_t data)
{
    uint8_t buf[2];
    buf[0] = reg;
    buf[1] = data;

    if (HAL_I2C_Master_Transmit(&MPU6050_I2C_HANDLE, MPU6050_ADDR_W, buf, 2, MPU6050_I2C_TIMEOUT_MS) == HAL_OK)
    {
        return 0; /* 成功 */
    }
    mpu6050_i2c_recover();
    return 1; /* 失败 */
}

/**
 * @brief       MPU6050读寄存器
 * @param       reg : 寄存器地址
 * @param       data : 读取到的数据指针
 * @retval      0: 成功, 1: 失败
 */
uint8_t mpu6050_read_reg(uint8_t reg, uint8_t *data)
{
    if (HAL_I2C_Master_Transmit(&MPU6050_I2C_HANDLE, MPU6050_ADDR_W, &reg, 1, MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
    {
        mpu6050_i2c_recover();
        return 1;
    }

    if (HAL_I2C_Master_Receive(&MPU6050_I2C_HANDLE, MPU6050_ADDR_R, data, 1, MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
    {
        mpu6050_i2c_recover();
        return 1;
    }

    return 0;
}

/**
 * @brief       MPU6050读多个寄存器
 * @param       reg : 起始寄存器地址
 * @param       buf : 数据缓冲�? * @param       len : 读取长度
 * @retval      0: 成功, 1: 失败
 */
uint8_t mpu6050_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (HAL_I2C_Master_Transmit(&MPU6050_I2C_HANDLE, MPU6050_ADDR_W, &reg, 1, MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
    {
        mpu6050_i2c_recover();
        return 1;
    }

    if (HAL_I2C_Master_Receive(&MPU6050_I2C_HANDLE, MPU6050_ADDR_R, buf, len, MPU6050_I2C_TIMEOUT_MS) != HAL_OK)
    {
        mpu6050_i2c_recover();
        return 1;
    }

    return 0;
}

/**
 * @brief       MPU6050初始�? * @param       �? * @retval      0: 成功, 1: 失败
 */
uint8_t mpu6050_init(void)
{
    uint8_t who_am_i = 0;

    /* 检查器件ID */
    if (mpu6050_read_reg(MPU6050_WHO_AM_I, &who_am_i) != 0)
    {
        printf("MPU6050 read WHO_AM_I failed!\r\n");
        return 1;
    }

    if (who_am_i != 0x68)
    {
        printf("MPU6050 check failed! WHO_AM_I = 0x%02X\r\n", who_am_i);
        return 1;
    }

    /* 复位MPU6050 */
    mpu6050_write_reg(MPU6050_PWR_MGMT_1, 0x80);
    delay_ms(100);

    /* 退出复位状�?*/
    mpu6050_write_reg(MPU6050_PWR_MGMT_1, 0x00);
    delay_ms(100);

    /* 设置时钟源为X轴陀螺仪 */
    mpu6050_write_reg(MPU6050_PWR_MGMT_1, 0x01);
    delay_ms(10);

    /* 设置采样�? 1000Hz / (1 + 9) = 100Hz */
    mpu6050_write_reg(MPU6050_SMPLRT_DIV, 0x09);
    delay_ms(10);

    /* 配置低通滤波器, 截止频率44Hz */
    mpu6050_write_reg(MPU6050_CONFIG, 0x03);
    delay_ms(10);

    /* 设置陀螺仪量程为�?50°/s */
    mpu6050_write_reg(MPU6050_GYRO_CONFIG, MPU6050_GYRO_RANGE_250DPS << 3);
    delay_ms(10);

    /* 设置加速度计量程为±2g */
    mpu6050_write_reg(MPU6050_ACCEL_CONFIG, MPU6050_ACCEL_RANGE_2G << 3);
    delay_ms(10);

    /* 唤醒MPU6050 */
    mpu6050_write_reg(MPU6050_PWR_MGMT_1, 0x00);
    delay_ms(100);

    printf("MPU6050 init success!\r\n");
    return 0;
}

/**
 * @brief       检查MPU6050是否正常
 * @param       �? * @retval      0: 正常, 1: 异常
 */
uint8_t mpu6050_check(void)
{
    uint8_t who_am_i = 0;

    if (mpu6050_read_reg(MPU6050_WHO_AM_I, &who_am_i) != 0)
    {
        return 1;
    }

    if (who_am_i == 0x68)
    {
        return 0; /* 正常 */
    }

    return 1; /* 异常 */
}

/**
 * @brief       读取MPU6050原始数据
 * @param       raw_data : 原始数据指针
 * @retval      �? */
uint8_t mpu6050_read_raw_checked(MPU6050_RawData_t *raw_data)
{
    uint8_t buf[14];

    if (raw_data == NULL)
    {
        return 1;
    }

    if (mpu6050_read_regs(MPU6050_ACCEL_XOUT_H, buf, 14) != 0)
    {
        return 1;
    }

    raw_data->ax = (int16_t)((buf[0] << 8) | buf[1]);
    raw_data->ay = (int16_t)((buf[2] << 8) | buf[3]);
    raw_data->az = (int16_t)((buf[4] << 8) | buf[5]);
    raw_data->temp = (int16_t)((buf[6] << 8) | buf[7]);
    raw_data->gx = (int16_t)((buf[8] << 8) | buf[9]);
    raw_data->gy = (int16_t)((buf[10] << 8) | buf[11]);
    raw_data->gz = (int16_t)((buf[12] << 8) | buf[13]);

    return 0;
}

void mpu6050_read_raw(MPU6050_RawData_t *raw_data)
{
    (void)mpu6050_read_raw_checked(raw_data);
}
/**
 * @brief       读取MPU6050处理后数�? * @param       data : 数据指针
 * @retval      �? */
uint8_t mpu6050_read_data_checked(MPU6050_Data_t *data)
{
    if (data == NULL)
    {
        return 1;
    }

    if (mpu6050_read_raw_checked(&mpu_raw) != 0)
    {
        return 1;
    }

    data->ax = (float)mpu_raw.ax / accel_scale_factor;
    data->ay = (float)mpu_raw.ay / accel_scale_factor;
    data->az = (float)mpu_raw.az / accel_scale_factor;

    data->gx = (float)mpu_raw.gx / gyro_scale_factor;
    data->gy = (float)mpu_raw.gy / gyro_scale_factor;
    data->gz = (float)mpu_raw.gz / gyro_scale_factor;

    data->temp = (float)mpu_raw.temp / 340.0f + 36.53f;

    mpu_data = *data;
    return 0;
}

void mpu6050_read_data(MPU6050_Data_t *data)
{
    (void)mpu6050_read_data_checked(data);
}

float mpu6050_get_last_temperature(void)
{
    return mpu_data.temp;
}
/**
 * @brief       陀螺仪校准
 * @param       �? * @retval      0: 成功, 1: 失败
 */
uint8_t mpu6050_calibrate(void)
{
    MPU6050_RawData_t raw_data;
    int32_t gyro_x_sum = 0, gyro_y_sum = 0, gyro_z_sum = 0;
    uint16_t i;

    printf("Calibrating MPU6050 gyroscope, please keep stable...\r\n");

    /* 采集GYRO_CALIBRATION_SAMPLES次数�?*/
    for (i = 0; i < GYRO_CALIBRATION_SAMPLES; i++)
    {
        if (mpu6050_read_raw_checked(&raw_data) != 0)
        {
            return 1;
        }
        gyro_x_sum += raw_data.gx;
        gyro_y_sum += raw_data.gy;
        gyro_z_sum += raw_data.gz;
        delay_ms(2);  /* 等待50Hz采样�?*/
    }

    /* 计算平均值作为零�?*/
    mpu_angles.gyro_x_bias = (float)gyro_x_sum / GYRO_CALIBRATION_SAMPLES / gyro_scale_factor;
    mpu_angles.gyro_y_bias = (float)gyro_y_sum / GYRO_CALIBRATION_SAMPLES / gyro_scale_factor;
    mpu_angles.gyro_z_bias = (float)gyro_z_sum / GYRO_CALIBRATION_SAMPLES / gyro_scale_factor;

    mpu_angles.is_calibrated = 1;

    printf("Calibration completed!\r\n");
    printf("Gyro bias: X=%.3f, Y=%.3f, Z=%.3f\r\n",
           mpu_angles.gyro_x_bias, mpu_angles.gyro_y_bias, mpu_angles.gyro_z_bias);

    return 0;
}

/**
 * @brief       获取角度数据
 * @param       angles : 角度数据指针
 * @param       dt : 时间间隔(�?
 * @retval      �? */
uint8_t mpu6050_get_angles_checked(MPU6050_Angle_t *angles, float dt)
{
    float gyro_z_corrected;
    float accel_x;
    float accel_y;
    float accel_z;
    float pitch_acc;
    float roll_acc;
    float gyro_x_corrected;
    float gyro_y_corrected;

    if (angles == NULL)
    {
        return 1;
    }

    if (mpu6050_read_data_checked(&mpu_data) != 0)
    {
        *angles = mpu_angles;
        return 1;
    }

    if (mpu_angles.is_calibrated)
    {
        gyro_z_corrected = mpu_data.gz - mpu_angles.gyro_z_bias;
    }
    else
    {
        gyro_z_corrected = mpu_data.gz;
    }

    mpu_angles.yaw += gyro_z_corrected * dt;

    if (mpu_angles.yaw > 180.0f)
    {
        mpu_angles.yaw -= 360.0f;
    }
    else if (mpu_angles.yaw < -180.0f)
    {
        mpu_angles.yaw += 360.0f;
    }

    accel_x = mpu_data.ax;
    accel_y = mpu_data.ay;
    accel_z = mpu_data.az;

    pitch_acc = atan2(-accel_x, sqrt(accel_y * accel_y + accel_z * accel_z)) * 180.0f / 3.1415926f;
    roll_acc = atan2(accel_y, accel_z) * 180.0f / 3.1415926f;

    if (mpu_angles.is_calibrated)
    {
        gyro_x_corrected = mpu_data.gx - mpu_angles.gyro_x_bias;
        gyro_y_corrected = mpu_data.gy - mpu_angles.gyro_y_bias;
    }
    else
    {
        gyro_x_corrected = mpu_data.gx;
        gyro_y_corrected = mpu_data.gy;
    }

    mpu_angles.pitch = FILTER_GAIN * (mpu_angles.pitch + gyro_y_corrected * dt) + (1.0f - FILTER_GAIN) * pitch_acc;
    mpu_angles.roll = FILTER_GAIN * (mpu_angles.roll + gyro_x_corrected * dt) + (1.0f - FILTER_GAIN) * roll_acc;

    *angles = mpu_angles;
    return 0;
}

void mpu6050_get_angles(MPU6050_Angle_t *angles, float dt)
{
    (void)mpu6050_get_angles_checked(angles, dt);
}
/**
 * @brief       复位MPU6050
 * @param       �? * @retval      �? */
void mpu6050_reset(void)
{
    mpu6050_write_reg(MPU6050_PWR_MGMT_1, 0x80);
    delay_ms(100);
    mpu6050_init();
}
