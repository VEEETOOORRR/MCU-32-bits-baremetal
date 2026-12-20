/**
 * @file    mpu6050.c
 * @brief   Implementacao da biblioteca I2C para o sensor IMU MPU6050.
 */

#include "mpu6050.h"

/* -------------------------------------------------------------------------- */
/* Funcoes auxiliares privadas                                                */
/* -------------------------------------------------------------------------- */

static HAL_StatusTypeDef mpu6050_write_reg(const MPU6050_Handle_t *dev, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(dev->hi2c,
                             dev->dev_addr,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &value,
                             1U,
                             MPU6050_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef mpu6050_read_regs(const MPU6050_Handle_t *dev, uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(dev->hi2c,
                            dev->dev_addr,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            buf,
                            len,
                            MPU6050_I2C_TIMEOUT_MS);
}

static float mpu6050_get_accel_scale(MPU6050_AccelRange_t range)
{
    switch (range) {
        case MPU6050_ACCEL_RANGE_4G:  return 8192.0f;
        case MPU6050_ACCEL_RANGE_8G:  return 4096.0f;
        case MPU6050_ACCEL_RANGE_16G: return 2048.0f;
        case MPU6050_ACCEL_RANGE_2G:
        default:                      return 16384.0f;
    }
}

static float mpu6050_get_gyro_scale(MPU6050_GyroRange_t range)
{
    switch (range) {
        case MPU6050_GYRO_RANGE_500DPS:  return 65.5f;
        case MPU6050_GYRO_RANGE_1000DPS: return 32.8f;
        case MPU6050_GYRO_RANGE_2000DPS: return 16.4f;
        case MPU6050_GYRO_RANGE_250DPS:
        default:                         return 131.0f;
    }
}

/* -------------------------------------------------------------------------- */
/* Funcoes publicas                                                           */
/* -------------------------------------------------------------------------- */

HAL_StatusTypeDef MPU6050_Init(MPU6050_Handle_t *dev,
                               I2C_HandleTypeDef *hi2c,
                               uint16_t dev_addr,
                               MPU6050_AccelRange_t accel_range,
                               MPU6050_GyroRange_t gyro_range)
{
    HAL_StatusTypeDef status;

    if ((dev == NULL) || (hi2c == NULL)) {
        return HAL_ERROR;
    }

    dev->hi2c          = hi2c;
    dev->dev_addr      = dev_addr;
    dev->who_am_i      = 0U;
    dev->accel_scale   = mpu6050_get_accel_scale(accel_range);
    dev->gyro_scale    = mpu6050_get_gyro_scale(gyro_range);
    dev->gyro_offset_x = 0.0f;
    dev->gyro_offset_y = 0.0f;
    dev->gyro_offset_z = 0.0f;

    /* 1. Verifica presenca do sensor no barramento I2C */
    status = HAL_I2C_IsDeviceReady(dev->hi2c, dev->dev_addr, 3U, MPU6050_I2C_TIMEOUT_MS);
    if (status != HAL_OK) {
        return status;
    }

    /* 2. Le registrador WHO_AM_I (0x75) para identificar o MPU6050 */
    status = mpu6050_read_regs(dev, MPU6050_REG_WHO_AM_I, &dev->who_am_i, 1U);
    if (status != HAL_OK) {
        return status;
    }

    /* Alguns modulos clones retornam 0x68 ou 0x70/0x98; rejeita apenas 0x00 ou 0xFF */
    if ((dev->who_am_i == 0x00U) || (dev->who_am_i == 0xFFU)) {
        return HAL_ERROR;
    }

    /* 3. Sai do modo sleep e seleciona PLL com referencia no giroscopio X (CLKSEL = 1) */
    status = mpu6050_write_reg(dev, MPU6050_REG_PWR_MGMT_1, 0x01U);
    if (status != HAL_OK) {
        return status;
    }
    HAL_Delay(50);

    /* 4. Configura filtro passa-baixas digital (DLPF_CFG = 3 -> ~44 Hz accel / 42 Hz gyro, Fs = 1 kHz) */
    status = mpu6050_write_reg(dev, MPU6050_REG_CONFIG, 0x03U);
    if (status != HAL_OK) {
        return status;
    }

    /* 5. Configura taxa de amostragem interna: Sample Rate = 1000 Hz / (1 + 9) = 100 Hz */
    status = mpu6050_write_reg(dev, MPU6050_REG_SMPLRT_DIV, 0x09U);
    if (status != HAL_OK) {
        return status;
    }

    /* 6. Configura fundo de escala do acelerometro */
    status = mpu6050_write_reg(dev, MPU6050_REG_ACCEL_CONFIG, (uint8_t)accel_range);
    if (status != HAL_OK) {
        return status;
    }

    /* 7. Configura fundo de escala do giroscopio */
    status = mpu6050_write_reg(dev, MPU6050_REG_GYRO_CONFIG, (uint8_t)gyro_range);
    if (status != HAL_OK) {
        return status;
    }

    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_ReadRaw(MPU6050_Handle_t *dev, MPU6050_Data_t *data)
{
    uint8_t raw_buf[14];
    HAL_StatusTypeDef status;

    if ((dev == NULL) || (data == NULL)) {
        return HAL_ERROR;
    }

    /* Leitura em rajada de 14 bytes (0x3B a 0x48) garante coerencia temporal entre todos os eixos */
    status = mpu6050_read_regs(dev, MPU6050_REG_ACCEL_XOUT_H, raw_buf, sizeof(raw_buf));
    if (status != HAL_OK) {
        return status;
    }

    /* Combina MSB e LSB (big-endian) em inteiros de 16 bits com sinal */
    data->accel_raw_x = (int16_t)((uint16_t)raw_buf[0]  << 8 | raw_buf[1]);
    data->accel_raw_y = (int16_t)((uint16_t)raw_buf[2]  << 8 | raw_buf[3]);
    data->accel_raw_z = (int16_t)((uint16_t)raw_buf[4]  << 8 | raw_buf[5]);
    data->temp_raw    = (int16_t)((uint16_t)raw_buf[6]  << 8 | raw_buf[7]);
    data->gyro_raw_x  = (int16_t)((uint16_t)raw_buf[8]  << 8 | raw_buf[9]);
    data->gyro_raw_y  = (int16_t)((uint16_t)raw_buf[10] << 8 | raw_buf[11]);
    data->gyro_raw_z  = (int16_t)((uint16_t)raw_buf[12] << 8 | raw_buf[13]);

    return HAL_OK;
}

void MPU6050_ConvertToEngineeringUnits(const MPU6050_Handle_t *dev, MPU6050_Data_t *data)
{
    if ((dev == NULL) || (data == NULL)) {
        return;
    }

    /* Conversao de aceleracao bruta para g e m/s^2 */
    data->accel_g_x = (float)data->accel_raw_x / dev->accel_scale;
    data->accel_g_y = (float)data->accel_raw_y / dev->accel_scale;
    data->accel_g_z = (float)data->accel_raw_z / dev->accel_scale;

    data->accel_ms2_x = data->accel_g_x * MPU6050_GRAVITY_MS2;
    data->accel_ms2_y = data->accel_g_y * MPU6050_GRAVITY_MS2;
    data->accel_ms2_z = data->accel_g_z * MPU6050_GRAVITY_MS2;

    /* Conversao de velocidade angular bruta (compensada de bias) para graus/s */
    data->gyro_dps_x = ((float)data->gyro_raw_x - dev->gyro_offset_x) / dev->gyro_scale;
    data->gyro_dps_y = ((float)data->gyro_raw_y - dev->gyro_offset_y) / dev->gyro_scale;
    data->gyro_dps_z = ((float)data->gyro_raw_z - dev->gyro_offset_z) / dev->gyro_scale;

    /* Formula do datasheet do MPU6050: T(C) = TEMP_OUT / 340 + 36.53 */
    data->temp_c = ((float)data->temp_raw / 340.0f) + 36.53f;
}

HAL_StatusTypeDef MPU6050_ReadAll(MPU6050_Handle_t *dev, MPU6050_Data_t *data)
{
    HAL_StatusTypeDef status = MPU6050_ReadRaw(dev, data);
    if (status != HAL_OK) {
        return status;
    }

    MPU6050_ConvertToEngineeringUnits(dev, data);
    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_CalibrateGyro(MPU6050_Handle_t *dev,
                                        uint16_t num_samples,
                                        void (*progress_cb)(uint8_t percent))
{
    int32_t sum_x = 0;
    int32_t sum_y = 0;
    int32_t sum_z = 0;
    MPU6050_Data_t sample;
    uint8_t last_pct = 255U;

    if ((dev == NULL) || (num_samples == 0U)) {
        return HAL_ERROR;
    }

    for (uint16_t i = 0U; i < num_samples; i++) {
        HAL_StatusTypeDef status = MPU6050_ReadRaw(dev, &sample);
        if (status != HAL_OK) {
            return status;
        }

        sum_x += sample.gyro_raw_x;
        sum_y += sample.gyro_raw_y;
        sum_z += sample.gyro_raw_z;

        if (progress_cb != NULL) {
            uint8_t pct = (uint8_t)(((uint32_t)(i + 1U) * 100U) / num_samples);
            /* Atualiza callback a cada 10% para nao sobrecarregar o barramento I2C */
            if ((pct == 100U) || (last_pct == 255U) || ((pct - last_pct) >= 10U)) {
                progress_cb(pct);
                last_pct = pct;
            }
        }

        HAL_Delay(5);
    }

    dev->gyro_offset_x = (float)sum_x / (float)num_samples;
    dev->gyro_offset_y = (float)sum_y / (float)num_samples;
    dev->gyro_offset_z = (float)sum_z / (float)num_samples;

    return HAL_OK;
}
