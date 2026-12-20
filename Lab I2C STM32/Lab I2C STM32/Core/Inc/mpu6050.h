/**
 * @file    mpu6050.h
 * @brief   Biblioteca bare-metal/HAL para comunicacao I2C com o sensor IMU MPU6050.
 *
 * Fornece inicializacao, calibracao de offset do giroscopio, leitura em rajada
 * (burst read) dos registradores de aceleracao e velocidade angular (eixos X, Y, Z)
 * e conversao dos valores brutos para unidades de engenharia (g, m/s^2 e deg/s).
 */

#ifndef __MPU6050_H__
#define __MPU6050_H__

#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Enderecos I2C de 8 bits (formato esperado pela HAL do STM32) */
#define MPU6050_I2C_ADDR_AD0_LOW    (0x68U << 1)
#define MPU6050_I2C_ADDR_AD0_HIGH   (0x69U << 1)
#define MPU6050_WHO_AM_I_EXPECTED   0x68U

/* Mapa de registradores principais do MPU6050 */
#define MPU6050_REG_SMPLRT_DIV      0x19U   /* Divisor de taxa de amostragem */
#define MPU6050_REG_CONFIG          0x1AU   /* Configuracao do filtro passa-baixas (DLPF) */
#define MPU6050_REG_GYRO_CONFIG     0x1BU   /* Fundo de escala do giroscopio */
#define MPU6050_REG_ACCEL_CONFIG    0x1CU   /* Fundo de escala do acelerometro */
#define MPU6050_REG_ACCEL_XOUT_H    0x3BU   /* Inicio dos 14 bytes de dados (Accel, Temp, Gyro) */
#define MPU6050_REG_TEMP_OUT_H      0x41U   /* Registrador de temperatura (MSB) */
#define MPU6050_REG_GYRO_XOUT_H     0x43U   /* Registrador do giroscopio X (MSB) */
#define MPU6050_REG_PWR_MGMT_1      0x6BU   /* Gerenciamento de energia e selecao de clock */
#define MPU6050_REG_WHO_AM_I        0x75U   /* Identificacao do dispositivo */

/* Constante gravitacional padrao (m/s^2) */
#define MPU6050_GRAVITY_MS2         9.80665f

/* Timeout padrao para transacoes I2C (ms) */
#define MPU6050_I2C_TIMEOUT_MS      100U

/**
 * @brief Faixas de fundo de escala do acelerometro (bits AFS_SEL[4:3]).
 */
typedef enum {
    MPU6050_ACCEL_RANGE_2G  = 0x00U,  /* +/- 2g  -> 16384 LSB/g */
    MPU6050_ACCEL_RANGE_4G  = 0x08U,  /* +/- 4g  ->  8192 LSB/g */
    MPU6050_ACCEL_RANGE_8G  = 0x10U,  /* +/- 8g  ->  4096 LSB/g */
    MPU6050_ACCEL_RANGE_16G = 0x18U   /* +/- 16g ->  2048 LSB/g */
} MPU6050_AccelRange_t;

/**
 * @brief Faixas de fundo de escala do giroscopio (bits FS_SEL[4:3]).
 */
typedef enum {
    MPU6050_GYRO_RANGE_250DPS  = 0x00U, /* +/- 250 deg/s  -> 131.0 LSB/(deg/s) */
    MPU6050_GYRO_RANGE_500DPS  = 0x08U, /* +/- 500 deg/s  ->  65.5 LSB/(deg/s) */
    MPU6050_GYRO_RANGE_1000DPS = 0x10U, /* +/- 1000 deg/s ->  32.8 LSB/(deg/s) */
    MPU6050_GYRO_RANGE_2000DPS = 0x18U  /* +/- 2000 deg/s ->  16.4 LSB/(deg/s) */
} MPU6050_GyroRange_t;

/**
 * @brief Handle de configuracao e estado do dispositivo MPU6050.
 */
typedef struct {
    I2C_HandleTypeDef *hi2c;    /* Ponteiro para o periferico I2C da HAL */
    uint16_t dev_addr;          /* Endereco I2C de 8 bits */
    uint8_t who_am_i;           /* Valor lido do registrador WHO_AM_I */
    float accel_scale;          /* Sensibilidade do acelerometro (LSB/g) */
    float gyro_scale;           /* Sensibilidade do giroscopio (LSB/(deg/s)) */
    float gyro_offset_x;        /* Offset (bias) do giroscopio eixo X (LSB) */
    float gyro_offset_y;        /* Offset (bias) do giroscopio eixo Y (LSB) */
    float gyro_offset_z;        /* Offset (bias) do giroscopio eixo Z (LSB) */
} MPU6050_Handle_t;

/**
 * @brief Estrutura com medicoes brutas e convertidas em unidades de engenharia.
 */
typedef struct {
    /* Valores brutos de 16 bits em complemento de 2 */
    int16_t accel_raw_x;
    int16_t accel_raw_y;
    int16_t accel_raw_z;
    int16_t temp_raw;
    int16_t gyro_raw_x;
    int16_t gyro_raw_y;
    int16_t gyro_raw_z;

    /* Aceleracao linear em unidades de gravidade (g) */
    float accel_g_x;
    float accel_g_y;
    float accel_g_z;

    /* Aceleracao linear no SI (m/s^2) */
    float accel_ms2_x;
    float accel_ms2_y;
    float accel_ms2_z;

    /* Velocidade angular em graus por segundo (deg/s), compensada de bias */
    float gyro_dps_x;
    float gyro_dps_y;
    float gyro_dps_z;

    /* Temperatura interna do chip (deg C) */
    float temp_c;
} MPU6050_Data_t;

/**
 * @brief Inicializa o MPU6050 via I2C, configura clock, DLPF, taxa e escalas.
 *
 * @param dev         Ponteiro para o handle do MPU6050.
 * @param hi2c        Ponteiro para o handle I2C (ex.: &hi2c1).
 * @param dev_addr    Endereco I2C de 8 bits (ex.: MPU6050_I2C_ADDR_AD0_LOW).
 * @param accel_range Fundo de escala do acelerometro.
 * @param gyro_range  Fundo de escala do giroscopio.
 * @return HAL_OK em caso de sucesso ou codigo de erro da HAL.
 */
HAL_StatusTypeDef MPU6050_Init(MPU6050_Handle_t *dev,
                               I2C_HandleTypeDef *hi2c,
                               uint16_t dev_addr,
                               MPU6050_AccelRange_t accel_range,
                               MPU6050_GyroRange_t gyro_range);

/**
 * @brief Le em rajada (14 bytes) os valores brutos de aceleracao, temperatura e giroscopio.
 *
 * @param dev   Ponteiro para o handle do MPU6050.
 * @param data  Ponteiro para a estrutura de dados de saida.
 * @return HAL_OK em caso de sucesso.
 */
HAL_StatusTypeDef MPU6050_ReadRaw(MPU6050_Handle_t *dev, MPU6050_Data_t *data);

/**
 * @brief Converte os campos brutos de uma estrutura MPU6050_Data_t para unidades de engenharia.
 *
 * @param dev   Ponteiro para o handle do MPU6050 (contem escalas e offsets).
 * @param data  Ponteiro para a estrutura de dados a ser convertida.
 */
void MPU6050_ConvertToEngineeringUnits(const MPU6050_Handle_t *dev, MPU6050_Data_t *data);

/**
 * @brief Realiza leitura completa (bruto + conversao para unidades de engenharia).
 *
 * @param dev   Ponteiro para o handle do MPU6050.
 * @param data  Ponteiro para a estrutura de dados de saida.
 * @return HAL_OK em caso de sucesso.
 */
HAL_StatusTypeDef MPU6050_ReadAll(MPU6050_Handle_t *dev, MPU6050_Data_t *data);

/**
 * @brief Calibra o offset (bias) do giroscopio com o sensor em repouso.
 *
 * @param dev          Ponteiro para o handle do MPU6050.
 * @param num_samples  Numero de amostras para media (ex.: 200).
 * @param progress_cb  Callback opcional de progresso (0..100%), pode ser NULL.
 * @return HAL_OK em caso de sucesso.
 */
HAL_StatusTypeDef MPU6050_CalibrateGyro(MPU6050_Handle_t *dev,
                                        uint16_t num_samples,
                                        void (*progress_cb)(uint8_t percent));

#ifdef __cplusplus
}
#endif

#endif /* __MPU6050_H__ */
