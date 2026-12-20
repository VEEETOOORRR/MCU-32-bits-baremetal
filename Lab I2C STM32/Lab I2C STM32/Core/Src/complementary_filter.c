/**
 * @file    complementary_filter.c
 * @brief   Implementacao do filtro complementar para estimacao de Roll, Pitch e Yaw.
 */

#include "complementary_filter.h"
#include <math.h>
#include <stddef.h>

/* -------------------------------------------------------------------------- */
/* Funcoes auxiliares privadas                                                */
/* -------------------------------------------------------------------------- */

/**
 * @brief Normaliza um angulo em graus para o intervalo [-180, +180].
 */
static float wrap_angle_180(float angle)
{
    while (angle > 180.0f) {
        angle -= 360.0f;
    }
    while (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

/**
 * @brief Calcula Roll e Pitch instantaneos a partir do vetor aceleracao (gravidade).
 *
 * Convencao aeroespacial (eixos do aviao):
 *  - Roll  (eixo X): atan2(ay, az)
 *  - Pitch (eixo Y): atan2(-ax, sqrt(ay^2 + az^2))
 */
static void compute_accel_angles(float ax, float ay, float az, float *roll_deg, float *pitch_deg)
{
    *roll_deg  = atan2f(ay, az) * CF_RAD_TO_DEG;
    *pitch_deg = atan2f(-ax, sqrtf((ay * ay) + (az * az))) * CF_RAD_TO_DEG;
}

/* -------------------------------------------------------------------------- */
/* Funcoes publicas                                                           */
/* -------------------------------------------------------------------------- */

void ComplementaryFilter_Init(ComplementaryFilter_t *cf, float alpha)
{
    if (cf == NULL) {
        return;
    }

    if (alpha < 0.0f) {
        alpha = 0.0f;
    } else if (alpha > 1.0f) {
        alpha = 1.0f;
    }

    cf->alpha       = alpha;
    cf->roll        = 0.0f;
    cf->pitch       = 0.0f;
    cf->yaw         = 0.0f;
    cf->roll_acc    = 0.0f;
    cf->pitch_acc   = 0.0f;
    cf->initialized = 0U;
}

void ComplementaryFilter_ResetFromAccel(ComplementaryFilter_t *cf, float ax, float ay, float az)
{
    if (cf == NULL) {
        return;
    }

    compute_accel_angles(ax, ay, az, &cf->roll_acc, &cf->pitch_acc);
    cf->roll        = cf->roll_acc;
    cf->pitch       = cf->pitch_acc;
    cf->yaw         = 0.0f;
    cf->initialized = 1U;
}

void ComplementaryFilter_Update(ComplementaryFilter_t *cf,
                                float ax, float ay, float az,
                                float gx, float gy, float gz,
                                float dt)
{
    if ((cf == NULL) || (dt <= 0.0f)) {
        return;
    }

    /* Primeira amostra: inicializa diretamente pelos angulos do acelerometro */
    if (!cf->initialized) {
        ComplementaryFilter_ResetFromAccel(cf, ax, ay, az);
        return;
    }

    /* 1. Estimativa instantanea pelo acelerometro */
    compute_accel_angles(ax, ay, az, &cf->roll_acc, &cf->pitch_acc);

    /* 2. Predicao pela integracao da velocidade angular do giroscopio */
    float roll_pred  = wrap_angle_180(cf->roll + (gx * dt));
    float pitch_pred = cf->pitch + (gy * dt);

    /* 3. Verifica magnitude da aceleracao para rejeitar choques lineares bruscos */
    float accel_norm = sqrtf((ax * ax) + (ay * ay) + (az * az));
    if ((accel_norm >= 0.5f) && (accel_norm <= 1.8f)) {
        /* Fusao complementar com diferenca angular segura na fronteira +/-180 deg */
        float roll_err = wrap_angle_180(cf->roll_acc - roll_pred);
        cf->roll  = wrap_angle_180(roll_pred + ((1.0f - cf->alpha) * roll_err));
        cf->pitch = (cf->alpha * pitch_pred) + ((1.0f - cf->alpha) * cf->pitch_acc);
    } else {
        /* Durante aceleracao linear forte, confia temporariamente apenas no giroscopio */
        cf->roll  = roll_pred;
        cf->pitch = pitch_pred;
    }

    /* Limita Pitch ao intervalo [-90, +90] graus */
    if (cf->pitch > 90.0f) {
        cf->pitch = 90.0f;
    } else if (cf->pitch < -90.0f) {
        cf->pitch = -90.0f;
    }

    /* 4. Estimacao de Yaw por integracao do giroscopio Z com zona morta anti-deriva */
    if (fabsf(gz) >= CF_YAW_DEADBAND_DPS) {
        cf->yaw = wrap_angle_180(cf->yaw + (gz * dt));
    }
}
