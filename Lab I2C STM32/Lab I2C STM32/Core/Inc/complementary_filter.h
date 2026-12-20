/**
 * @file    complementary_filter.h
 * @brief   Filtro complementar para estimacao de pose (Roll, Pitch e Yaw).
 *
 * Combina as medicoes de alta frequencia do giroscopio (integracao temporal)
 * com as medicoes de baixa frequencia do acelerometro (referencia gravitacional)
 * para estimar os angulos de Euler de uma aeronave (Roll, Pitch e Yaw).
 */

#ifndef __COMPLEMENTARY_FILTER_H__
#define __COMPLEMENTARY_FILTER_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Constante de conversao de radianos para graus */
#define CF_RAD_TO_DEG               57.2957795f

/* Coeficiente alpha padrao (0.96 = 96% giroscopio + 4% acelerometro) */
#define CF_DEFAULT_ALPHA            0.96f

/* Zona morta para integracao de Yaw (evita deriva por ruido em repouso) */
#define CF_YAW_DEADBAND_DPS         0.50f

/**
 * @brief Estrutura de estado e parametros do filtro complementar.
 */
typedef struct {
    float alpha;        /* Peso do giroscopio (0.0 a 1.0, tipicamente 0.95 - 0.98) */
    float roll;         /* Angulo de Roll estimado em graus [-180, +180] */
    float pitch;        /* Angulo de Pitch estimado em graus [-90, +90] */
    float yaw;          /* Angulo de Yaw estimado em graus [-180, +180] */

    /* Angulos instantaneos calculados apenas pelo acelerometro (para diagnostico) */
    float roll_acc;
    float pitch_acc;

    uint8_t initialized;
} ComplementaryFilter_t;

/**
 * @brief Inicializa o filtro complementar com o coeficiente alpha desejado.
 *
 * @param cf     Ponteiro para a estrutura do filtro.
 * @param alpha  Fator de ponderacao do giroscopio (ex.: 0.96f).
 */
void ComplementaryFilter_Init(ComplementaryFilter_t *cf, float alpha);

/**
 * @brief Alinha a estimativa inicial de Roll e Pitch com a gravidade medida.
 *
 * @param cf  Ponteiro para a estrutura do filtro.
 * @param ax  Aceleracao no eixo X (em g).
 * @param ay  Aceleracao no eixo Y (em g).
 * @param az  Aceleracao no eixo Z (em g).
 */
void ComplementaryFilter_ResetFromAccel(ComplementaryFilter_t *cf, float ax, float ay, float az);

/**
 * @brief Executa uma iteracao do filtro complementar.
 *
 * @param cf  Ponteiro para a estrutura do filtro.
 * @param ax  Aceleracao no eixo X (em g).
 * @param ay  Aceleracao no eixo Y (em g).
 * @param az  Aceleracao no eixo Z (em g).
 * @param gx  Velocidade angular no eixo X (em deg/s) - Roll rate.
 * @param gy  Velocidade angular no eixo Y (em deg/s) - Pitch rate.
 * @param gz  Velocidade angular no eixo Z (em deg/s) - Yaw rate.
 * @param dt  Intervalo de tempo desde a ultima amostra (em segundos).
 */
void ComplementaryFilter_Update(ComplementaryFilter_t *cf,
                                float ax, float ay, float az,
                                float gx, float gy, float gz,
                                float dt);

#ifdef __cplusplus
}
#endif

#endif /* __COMPLEMENTARY_FILTER_H__ */
