/**
 * @file mpu6050.c
 * @brief MPU6050 六轴传感器驱动（I2C，HAL 阻塞读写）
 */

#include "mpu6050.h"

static I2C_HandleTypeDef *s_i2c = NULL;
static float s_accel_scale = 16384.0f;   /* 2G */
static float s_gyro_scale = 65.5f;      /* 500 deg/s */

static uint8_t MPU6050_WriteReg(uint8_t reg, uint8_t value)
{
    if (HAL_I2C_Mem_Write(s_i2c, (uint16_t)(MPU6050_ADDR << 1), reg,
                          I2C_MEMADD_SIZE_8BIT, &value, 1, 100) != HAL_OK) {
        return 1;
    }
    return 0;
}

uint8_t MPU6050_ReadID(I2C_HandleTypeDef *hi2c)
{
    uint8_t id = 0;
    if (hi2c == NULL) {
        return 0;
    }
    s_i2c = hi2c;
    if (HAL_I2C_Mem_Read(s_i2c, (uint16_t)(MPU6050_ADDR << 1), MPU6050_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, &id, 1, 100) != HAL_OK) {
        return 0;
    }
    return id;
}

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c, GyroRange_t gyro_range, AccelRange_t accel_range)
{
    uint8_t id;
    static const float gyro_scale_table[4] = {131.0f, 65.5f, 32.8f, 16.4f};
    static const float accel_scale_table[4] = {16384.0f, 8192.0f, 4096.0f, 2048.0f};

    if (hi2c == NULL) {
        return 1;
    }
    s_i2c = hi2c;
    id = MPU6050_ReadID(hi2c);
    if (id != 0x68U) {
        return 2;   /* WHO_AM_I 不匹配，检查接线/地址 */
    }

    if (MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x80) != 0) return 3;
    HAL_Delay(100);
    if (MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01) != 0) return 3;
    if (MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x09) != 0) return 3;   /* 1kHz/(1+9)=100Hz */
    if (MPU6050_WriteReg(MPU6050_CONFIG, 0x03) != 0) return 3;
    if (MPU6050_WriteReg(MPU6050_GYRO_CONFIG, (uint8_t)((uint8_t)gyro_range << 3)) != 0) return 3;
    if (MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, (uint8_t)((uint8_t)accel_range << 3)) != 0) return 3;

    s_gyro_scale = gyro_scale_table[(uint8_t)gyro_range & 0x03U];
    s_accel_scale = accel_scale_table[(uint8_t)accel_range & 0x03U];
    return 0;
}

void MPU6050_ReadRaw(I2C_HandleTypeDef *hi2c, MPU6050_t *data)
{
    uint8_t buf[14];
    I2C_HandleTypeDef *bus = (hi2c != NULL) ? hi2c : s_i2c;

    if (bus == NULL || data == NULL) {
        return;
    }
    s_i2c = bus;
    if (HAL_I2C_Mem_Read(bus, (uint16_t)(MPU6050_ADDR << 1), MPU6050_ACCEL_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf), 100) != HAL_OK) {
        return;
    }

    data->accel_x_raw = (int16_t)((uint16_t)buf[0] << 8 | buf[1]);
    data->accel_y_raw = (int16_t)((uint16_t)buf[2] << 8 | buf[3]);
    data->accel_z_raw = (int16_t)((uint16_t)buf[4] << 8 | buf[5]);
    data->temp_raw    = (int16_t)((uint16_t)buf[6] << 8 | buf[7]);
    data->gyro_x_raw  = (int16_t)((uint16_t)buf[8] << 8 | buf[9]);
    data->gyro_y_raw  = (int16_t)((uint16_t)buf[10] << 8 | buf[11]);
    data->gyro_z_raw  = (int16_t)((uint16_t)buf[12] << 8 | buf[13]);
}

void MPU6050_ReadAll(I2C_HandleTypeDef *hi2c, MPU6050_t *data)
{
    if (data == NULL) {
        return;
    }
    MPU6050_ReadRaw(hi2c, data);
    data->accel_x = (float)data->accel_x_raw / s_accel_scale;
    data->accel_y = (float)data->accel_y_raw / s_accel_scale;
    data->accel_z = (float)data->accel_z_raw / s_accel_scale;
    data->gyro_x = (float)data->gyro_x_raw / s_gyro_scale;
    data->gyro_y = (float)data->gyro_y_raw / s_gyro_scale;
    data->gyro_z = (float)data->gyro_z_raw / s_gyro_scale;
    data->temp = (float)data->temp_raw / 340.0f + 36.53f;
}

void MPU6050_CalcAngle(MPU6050_t *data)
{
    float ax, ay, az;

    if (data == NULL) {
        return;
    }
    ax = data->accel_x;
    ay = data->accel_y;
    az = data->accel_z;

    /* 俯仰角：绕 X 轴；横滚角：绕 Y 轴（单位：度） */
    data->pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
    data->roll  = atan2f(ay, az) * 57.29578f;
}
