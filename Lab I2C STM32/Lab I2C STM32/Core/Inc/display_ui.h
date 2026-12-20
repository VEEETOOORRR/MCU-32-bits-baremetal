/**
 * @file    display_ui.h
 * @brief   Interface grafica e animacao de pose no display OLED SSD1306 (128x64).
 *
 * Implementa:
 *  - Telas de inicializacao, calibracao (com barra de progresso) e erro;
 *  - Tela 1: Telemetria numerica completa (Aceleracao XYZ em m/s^2,
 *            Velocidade angular XYZ em deg/s e Pose Roll/Pitch/Yaw em graus);
 *  - Tela 2: Animacao em tempo real (Horizonte Artificial para Roll/Pitch,
 *            Bussola/Aeronave giratoria para Yaw e leitura numerica R/P/Y).
 */

#ifndef __DISPLAY_UI_H__
#define __DISPLAY_UI_H__

#include "mpu6050.h"
#include "complementary_filter.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Paginas disponiveis na interface do display OLED.
 */
typedef enum {
    UI_PAGE_TELEMETRY = 0,  /* Dados numericos: Accel XYZ, Gyro XYZ, Roll/Pitch/Yaw */
    UI_PAGE_ANIMATION = 1   /* Animacao: Horizonte Artificial + Bussola de Yaw + R/P/Y */
} DisplayUI_Page_t;

/**
 * @brief Inicializa o display SSD1306 e exibe a tela de boas-vindas.
 */
void DisplayUI_Init(void);

/**
 * @brief Exibe a tela de calibracao do giroscopio com barra de progresso.
 *
 * @param percent Progresso da calibracao (0 a 100).
 */
void DisplayUI_ShowCalibrating(uint8_t percent);

/**
 * @brief Exibe uma mensagem de erro no display OLED.
 *
 * @param line1 Primeira linha de mensagem.
 * @param line2 Segunda linha de mensagem (pode ser NULL).
 */
void DisplayUI_ShowError(const char *line1, const char *line2);

/**
 * @brief Renderiza a pagina selecionada no display OLED com os dados atuais.
 *
 * @param page  Pagina a ser exibida (telemetria ou animacao).
 * @param imu   Dados atuais do MPU6050 em unidades de engenharia.
 * @param pose  Angulos de Roll, Pitch e Yaw estimados pelo filtro complementar.
 */
void DisplayUI_Render(DisplayUI_Page_t page,
                      const MPU6050_Data_t *imu,
                      const ComplementaryFilter_t *pose);

#ifdef __cplusplus
}
#endif

#endif /* __DISPLAY_UI_H__ */
