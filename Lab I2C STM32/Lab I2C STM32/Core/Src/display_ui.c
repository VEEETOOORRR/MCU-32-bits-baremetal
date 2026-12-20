/**
 * @file    display_ui.c
 * @brief   Implementacao das telas de telemetria e animacao 3D/2D no OLED SSD1306.
 */

#include "display_ui.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include <math.h>
#include <stdio.h>

/* Constante de conversao de graus para radianos */
#define UI_DEG_TO_RAD   0.0174532925f

/* -------------------------------------------------------------------------- */
/* Funcoes auxiliares de formatacao (sem depender de -u _printf_float)        */
/* -------------------------------------------------------------------------- */

/**
 * @brief Formata float com sinal e 1 casa decimal (ex.: "+9.8", "-0.4").
 */
static void fmt_f1(char *buf, size_t size, float val)
{
    int32_t scaled = (val >= 0.0f) ? (int32_t)(val * 10.0f + 0.5f)
                                   : (int32_t)(val * 10.0f - 0.5f);
    char sign = (scaled < 0) ? '-' : '+';
    uint32_t abs_val = (scaled < 0) ? (uint32_t)(-scaled) : (uint32_t)scaled;

    snprintf(buf, size, "%c%lu.%lu",
             sign,
             (unsigned long)(abs_val / 10U),
             (unsigned long)(abs_val % 10U));
}

/**
 * @brief Formata float como inteiro com sinal arredondado (ex.: "+90", "-180").
 */
static void fmt_i0(char *buf, size_t size, float val)
{
    int32_t rounded = (val >= 0.0f) ? (int32_t)(val + 0.5f)
                                    : (int32_t)(val - 0.5f);
    char sign = (rounded < 0) ? '-' : '+';
    uint32_t abs_val = (rounded < 0) ? (uint32_t)(-rounded) : (uint32_t)rounded;

    snprintf(buf, size, "%c%lu", sign, (unsigned long)abs_val);
}

/**
 * @brief Limita um valor inteiro ao intervalo [min_v, max_v].
 */
static int clamp_int(int val, int min_v, int max_v)
{
    if (val < min_v) {
        return min_v;
    }
    if (val > max_v) {
        return max_v;
    }
    return val;
}

/**
 * @brief Desenha segmento de reta com recorte seguro aos limites do display.
 */
static void draw_line_safe(int x1, int y1, int x2, int y2, SSD1306_COLOR color)
{
    uint8_t cx1 = (uint8_t)clamp_int(x1, 0, SSD1306_WIDTH - 1);
    uint8_t cy1 = (uint8_t)clamp_int(y1, 0, SSD1306_HEIGHT - 1);
    uint8_t cx2 = (uint8_t)clamp_int(x2, 0, SSD1306_WIDTH - 1);
    uint8_t cy2 = (uint8_t)clamp_int(y2, 0, SSD1306_HEIGHT - 1);
    ssd1306_Line(cx1, cy1, cx2, cy2, color);
}

/* -------------------------------------------------------------------------- */
/* Renderizacao das paginas                                                   */
/* -------------------------------------------------------------------------- */

/**
 * @brief Pagina 1: Telemetria completa (Aceleracao XYZ, Giroscopio XYZ e R/P/Y).
 */
static void render_telemetry_page(const MPU6050_Data_t *imu, const ComplementaryFilter_t *pose)
{
    char line[36];
    char s1[10], s2[10], s3[10];

    /* Cabecalho */
    ssd1306_SetCursor(0, 0);
    ssd1306_WriteString("MPU6050 IMU     [1/2]", Font_6x8, White);
    ssd1306_Line(0, 9, 127, 9, White);

    /* Aceleracao linear em m/s^2 (3 eixos) */
    ssd1306_SetCursor(0, 12);
    ssd1306_WriteString("ACC (m/s2):", Font_6x8, White);
    fmt_f1(s1, sizeof(s1), imu->accel_ms2_x);
    fmt_f1(s2, sizeof(s2), imu->accel_ms2_y);
    fmt_f1(s3, sizeof(s3), imu->accel_ms2_z);
    snprintf(line, sizeof(line), "X%s Y%s Z%s", s1, s2, s3);
    ssd1306_SetCursor(0, 20);
    ssd1306_WriteString(line, Font_6x8, White);

    /* Velocidade angular em graus/s (3 eixos) */
    ssd1306_SetCursor(0, 30);
    ssd1306_WriteString("GYR (deg/s):", Font_6x8, White);
    fmt_i0(s1, sizeof(s1), imu->gyro_dps_x);
    fmt_i0(s2, sizeof(s2), imu->gyro_dps_y);
    fmt_i0(s3, sizeof(s3), imu->gyro_dps_z);
    snprintf(line, sizeof(line), "X%s Y%s Z%s", s1, s2, s3);
    ssd1306_SetCursor(0, 38);
    ssd1306_WriteString(line, Font_6x8, White);

    /* Pose estimada pelo filtro complementar (Roll, Pitch, Yaw) */
    ssd1306_SetCursor(0, 48);
    ssd1306_WriteString("POSE (deg):", Font_6x8, White);
    fmt_i0(s1, sizeof(s1), pose->roll);
    fmt_i0(s2, sizeof(s2), pose->pitch);
    fmt_i0(s3, sizeof(s3), pose->yaw);
    snprintf(line, sizeof(line), "R%s P%s Y%s", s1, s2, s3);
    ssd1306_SetCursor(0, 56);
    ssd1306_WriteString(line, Font_6x8, White);
}

/**
 * @brief Desenha um segmento paralelo ao horizonte recortado dentro do circulo do instrumento.
 */
static void draw_horizon_chord(int cx, int cy, float radius_in,
                               float ux, float uy,
                               float nx, float ny,
                               float offset_px, float max_half_len)
{
    if (fabsf(offset_px) >= radius_in) {
        return;
    }

    float chord_half = sqrtf((radius_in * radius_in) - (offset_px * offset_px));
    if ((max_half_len > 0.0f) && (chord_half > max_half_len)) {
        chord_half = max_half_len;
    }

    float hx = (float)cx + (nx * offset_px);
    float hy = (float)cy + (ny * offset_px);

    int x1 = (int)lroundf(hx - (ux * chord_half));
    int y1 = (int)lroundf(hy - (uy * chord_half));
    int x2 = (int)lroundf(hx + (ux * chord_half));
    int y2 = (int)lroundf(hy + (uy * chord_half));

    draw_line_safe(x1, y1, x2, y2, White);
}

/**
 * @brief Desenha o Horizonte Artificial (Roll e Pitch) no lado esquerdo do display.
 */
static void draw_artificial_horizon(int cx, int cy, int radius, float roll_deg, float pitch_deg)
{
    float roll_rad  = roll_deg * UI_DEG_TO_RAD;
    float radius_in = (float)(radius - 2);

    /* Vetor unitario ao longo do horizonte (inclina em sentido oposto ao Roll da aeronave) */
    float ux =  cosf(roll_rad);
    float uy = -sinf(roll_rad);

    /* Vetor normal apontando para o "solo" (para baixo na tela quando Roll = 0) */
    float nx = sinf(roll_rad);
    float ny = cosf(roll_rad);

    /* Deslocamento vertical proporcional ao Pitch (+Pitch -> nariz sobe -> horizonte desce) */
    float pitch_px = (pitch_deg / 90.0f) * (radius_in - 2.0f);
    if (pitch_px > (radius_in - 2.0f)) {
        pitch_px = radius_in - 2.0f;
    } else if (pitch_px < -(radius_in - 2.0f)) {
        pitch_px = -(radius_in - 2.0f);
    }

    /* Moldura circular do instrumento */
    ssd1306_DrawCircle((uint8_t)cx, (uint8_t)cy, (uint8_t)radius, White);

    /* Linha principal do horizonte */
    draw_horizon_chord(cx, cy, radius_in, ux, uy, nx, ny, pitch_px, 0.0f);

    /* Marcas de referencia de Pitch (+30 deg e -30 deg) */
    float step_30 = (30.0f / 90.0f) * (radius_in - 2.0f);
    draw_horizon_chord(cx, cy, radius_in, ux, uy, nx, ny, pitch_px - step_30, 8.0f);
    draw_horizon_chord(cx, cy, radius_in, ux, uy, nx, ny, pitch_px + step_30, 8.0f);

    /* Linhas curtas no lado do solo para diferenciar ceu e terra */
    draw_horizon_chord(cx, cy, radius_in, ux, uy, nx, ny, pitch_px + 5.0f, 14.0f);
    draw_horizon_chord(cx, cy, radius_in, ux, uy, nx, ny, pitch_px + 10.0f, 10.0f);

    /* Reticulo fixo da aeronave no centro (asas + nariz) */
    draw_line_safe(cx - 11, cy, cx - 4, cy, White);
    draw_line_safe(cx - 4, cy, cx, cy + 3, White);
    draw_line_safe(cx, cy + 3, cx + 4, cy, White);
    draw_line_safe(cx + 4, cy, cx + 11, cy, White);
    ssd1306_DrawPixel((uint8_t)cx, (uint8_t)cy, White);
}

/**
 * @brief Desenha a bussola / aeronave giratoria de Yaw no quadrante superior direito.
 */
static void draw_yaw_compass(int cx, int cy, int radius, float yaw_deg)
{
    float yaw_rad = yaw_deg * UI_DEG_TO_RAD;
    float sin_y   = sinf(yaw_rad);
    float cos_y   = cosf(yaw_rad);

    /* Circulo externo da bussola */
    ssd1306_DrawCircle((uint8_t)cx, (uint8_t)cy, (uint8_t)radius, White);

    /* Marcas cardeais (N, S, L, O) */
    draw_line_safe(cx, cy - radius, cx, cy - radius + 2, White);
    draw_line_safe(cx, cy + radius - 2, cx, cy + radius, White);
    draw_line_safe(cx - radius, cy, cx - radius + 2, cy, White);
    draw_line_safe(cx + radius - 2, cy, cx + radius, cy, White);

    /* Ponta do nariz (0 deg aponta para cima) */
    float r_nose = (float)(radius - 3);
    int nx = cx + (int)lroundf(r_nose * sin_y);
    int ny = cy - (int)lroundf(r_nose * cos_y);

    /* Cauda (oposta ao nariz) */
    float r_tail = (float)(radius - 5);
    int tx = cx - (int)lroundf(r_tail * sin_y);
    int ty = cy + (int)lroundf(r_tail * cos_y);

    /* Asas (perpendiculares ao eixo longitudinal) */
    float r_wing = (float)(radius - 6);
    int lx = cx - (int)lroundf(r_wing * cos_y);
    int ly = cy - (int)lroundf(r_wing * sin_y);
    int rx = cx + (int)lroundf(r_wing * cos_y);
    int ry = cy + (int)lroundf(r_wing * sin_y);

    /* Desenha silhueta da aeronave rotacionada por Yaw */
    draw_line_safe(tx, ty, nx, ny, White);
    draw_line_safe(lx, ly, rx, ry, White);
    draw_line_safe(nx, ny, cx + (int)lroundf(0.45f * r_wing * (sin_y - cos_y)),
                           cy - (int)lroundf(0.45f * r_wing * (cos_y + sin_y)), White);
    draw_line_safe(nx, ny, cx + (int)lroundf(0.45f * r_wing * (sin_y + cos_y)),
                           cy - (int)lroundf(0.45f * r_wing * (cos_y - sin_y)), White);
}

/**
 * @brief Pagina 2: Animacao de Pose (Horizonte Artificial + Bussola de Yaw + Angulos).
 */
static void render_animation_page(const ComplementaryFilter_t *pose)
{
    char line[16];
    char val_str[10];

    /* Horizonte Artificial (Roll e Pitch) a esquerda */
    draw_artificial_horizon(31, 32, 29, pose->roll, pose->pitch);

    /* Bussola/Aeronave de Yaw no canto superior direito */
    draw_yaw_compass(96, 17, 15, pose->yaw);

    /* Indicador de pagina discreto */
    ssd1306_SetCursor(116, 0);
    ssd1306_WriteString("2", Font_6x8, White);

    /* Leitura numerica de Roll, Pitch e Yaw com 0.1 deg de resolucao */
    fmt_f1(val_str, sizeof(val_str), pose->roll);
    snprintf(line, sizeof(line), "R:%s", val_str);
    ssd1306_SetCursor(68, 37);
    ssd1306_WriteString(line, Font_6x8, White);

    fmt_f1(val_str, sizeof(val_str), pose->pitch);
    snprintf(line, sizeof(line), "P:%s", val_str);
    ssd1306_SetCursor(68, 46);
    ssd1306_WriteString(line, Font_6x8, White);

    fmt_f1(val_str, sizeof(val_str), pose->yaw);
    snprintf(line, sizeof(line), "Y:%s", val_str);
    ssd1306_SetCursor(68, 55);
    ssd1306_WriteString(line, Font_6x8, White);
}

/* -------------------------------------------------------------------------- */
/* Funcoes publicas                                                           */
/* -------------------------------------------------------------------------- */

void DisplayUI_Init(void)
{
    ssd1306_Init();
    ssd1306_Fill(Black);
    ssd1306_DrawRectangle(0, 0, 127, 63, White);
    ssd1306_SetCursor(16, 14);
    ssd1306_WriteString("LAB I2C - STM32", Font_6x8, White);
    ssd1306_SetCursor(10, 28);
    ssd1306_WriteString("MPU6050 + SSD1306", Font_6x8, White);
    ssd1306_SetCursor(16, 44);
    ssd1306_WriteString("Inicializando...", Font_6x8, White);
    ssd1306_UpdateScreen();
}

void DisplayUI_ShowCalibrating(uint8_t percent)
{
    char buf[20];
    uint8_t bar_w;

    if (percent > 100U) {
        percent = 100U;
    }

    ssd1306_Fill(Black);
    ssd1306_SetCursor(12, 8);
    ssd1306_WriteString("Calibrando Gyro", Font_6x8, White);
    ssd1306_SetCursor(12, 20);
    ssd1306_WriteString("Mantenha parado!", Font_6x8, White);

    /* Moldura e preenchimento da barra de progresso */
    ssd1306_DrawRectangle(14, 34, 114, 46, White);
    bar_w = (uint8_t)(((uint32_t)percent * 96U) / 100U);
    if (bar_w > 0U) {
        ssd1306_FillRectangle(16, 36, (uint8_t)(16U + bar_w), 44, White);
    }

    snprintf(buf, sizeof(buf), "%u%%", (unsigned int)percent);
    ssd1306_SetCursor(54, 52);
    ssd1306_WriteString(buf, Font_6x8, White);

    ssd1306_UpdateScreen();
}

void DisplayUI_ShowError(const char *line1, const char *line2)
{
    ssd1306_Fill(Black);
    ssd1306_DrawRectangle(0, 0, 127, 63, White);
    ssd1306_SetCursor(12, 12);
    ssd1306_WriteString("ERRO NO SISTEMA", Font_6x8, White);

    if (line1 != NULL) {
        ssd1306_SetCursor(8, 28);
        ssd1306_WriteString((char *)line1, Font_6x8, White);
    }
    if (line2 != NULL) {
        ssd1306_SetCursor(8, 40);
        ssd1306_WriteString((char *)line2, Font_6x8, White);
    }

    ssd1306_UpdateScreen();
}

void DisplayUI_Render(DisplayUI_Page_t page,
                      const MPU6050_Data_t *imu,
                      const ComplementaryFilter_t *pose)
{
    if ((imu == NULL) || (pose == NULL)) {
        return;
    }

    ssd1306_Fill(Black);

    if (page == UI_PAGE_ANIMATION) {
        render_animation_page(pose);
    } else {
        render_telemetry_page(imu, pose);
    }

    ssd1306_UpdateScreen();
}
