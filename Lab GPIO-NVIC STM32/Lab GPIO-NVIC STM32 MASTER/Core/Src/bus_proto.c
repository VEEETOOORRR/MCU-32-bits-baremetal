/**
 * @file    bus_proto.c
 * @brief   Implementacao do protocolo paralelo sincrono half-duplex de 8 bits
 *          (GPIO + EXTI/NVIC) com arbitragem Open-Drain (OWN), CRC-8 e ACK/NACK.
 */
#include "bus_proto.h"
#include <string.h>

/* Tempo padrao de meio periodo do CLK (3 us -> ~6 us/byte -> ~166 KB/s).
 * Pode ser reduzido em tempo real via Live Expressions para testar limites de velocidade. */
volatile uint32_t bus_half_period_us = 10U;

static volatile Bus_State_t bus_state = BUS_IDLE;
static volatile uint8_t     rx_buf[BUS_MAX_FRAME];
static volatile uint16_t    rx_idx = 0U;
static volatile uint16_t    rx_frame_len = 0U;
static volatile bool        rx_frame_ready = false;

static uint32_t cycles_per_us = 64U;

/* --- Temporizacao exata via DWT->CYCCNT (sem consumir periferico Timer) --- */
static void DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cycles_per_us = SystemCoreClock / 1000000U;
  if (cycles_per_us == 0U)
  {
    cycles_per_us = 1U;
  }
}

static inline void Bus_DelayUs(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = us * cycles_per_us;
  while ((DWT->CYCCNT - start) < ticks)
  {
    __NOP();
  }
}

uint32_t Bus_GetCycles(void)
{
  return DWT->CYCCNT;
}

float Bus_CyclesToUs(uint32_t cycles)
{
  return (float)cycles / (float)cycles_per_us;
}

/* --- Controle seguro de direcao dos pinos (D0..D7, CLK, OWN) --- */
static inline void Bus_SetDataInput(void)
{
#if defined(STM32F1) || defined(STM32F103xB)
  /* PA0..PA7 -> Input com Pull-Down (nao toca em CRH / PA13-PA14 SWD) */
  D0_GPIO_Port->CRL  = 0x88888888U;
  D0_GPIO_Port->BSRR = 0x00FF0000U;
#else
  /* PD0..PD7 -> Input com Pull-Down */
  D0_GPIO_Port->MODER &= ~0x0000FFFFU;
  D0_GPIO_Port->PUPDR  = (D0_GPIO_Port->PUPDR & ~0x0000FFFFU) | 0x0000AAAAU;
#endif
}

static inline void Bus_SetDataOutput(void)
{
#if defined(STM32F1) || defined(STM32F103xB)
  /* PA0..PA7 -> Output Push-Pull 50 MHz (nao toca em CRH / PA13-PA14 SWD) */
  D0_GPIO_Port->CRL = 0x33333333U;
#else
  /* PD0..PD7 -> Output Push-Pull Very High Speed */
  D0_GPIO_Port->OTYPER  &= ~0x00FFU;
  D0_GPIO_Port->OSPEEDR |=  0x0000FFFFU;
  D0_GPIO_Port->PUPDR   &= ~0x0000FFFFU;
  D0_GPIO_Port->MODER    = (D0_GPIO_Port->MODER & ~0x0000FFFFU) | 0x00005555U;
#endif
}

static void Bus_SetClkInput(void)
{
  GPIO_InitTypeDef cfg = {0};
  cfg.Pin  = CLK_Pin;
  cfg.Mode = GPIO_MODE_IT_RISING;
  cfg.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(CLK_GPIO_Port, &cfg);
}

static void Bus_SetClkOutput(void)
{
  GPIO_InitTypeDef cfg = {0};
  CLK_GPIO_Port->BSRR = (uint32_t)CLK_Pin << 16U; /* Garante LOW antes de virar saida */
  cfg.Pin  = CLK_Pin;
  cfg.Mode = GPIO_MODE_OUTPUT_PP;
  cfg.Pull = GPIO_NOPULL;
#if defined(STM32F1) || defined(STM32F103xB)
  cfg.Speed = GPIO_SPEED_FREQ_HIGH;
#else
  cfg.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
#endif
  HAL_GPIO_Init(CLK_GPIO_Port, &cfg);
}

static void Bus_SetOwnInput(void)
{
  GPIO_InitTypeDef cfg = {0};
  cfg.Pin  = OWN_Pin;
  cfg.Mode = GPIO_MODE_IT_RISING_FALLING;
  cfg.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(OWN_GPIO_Port, &cfg);
}

static void Bus_SetOwnLowOpenDrain(void)
{
  GPIO_InitTypeDef cfg = {0};
  OWN_GPIO_Port->BSRR = (uint32_t)OWN_Pin << 16U; /* LOW */
  cfg.Pin  = OWN_Pin;
  cfg.Mode = GPIO_MODE_OUTPUT_OD;
  cfg.Pull = GPIO_PULLUP;
#if defined(STM32F1) || defined(STM32F103xB)
  cfg.Speed = GPIO_SPEED_FREQ_HIGH;
#else
  cfg.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
#endif
  HAL_GPIO_Init(OWN_GPIO_Port, &cfg);
}

static void Bus_ClearAndEnableEXTI(void)
{
  __HAL_GPIO_EXTI_CLEAR_IT(CLK_Pin);
  __HAL_GPIO_EXTI_CLEAR_IT(OWN_Pin);
  NVIC_ClearPendingIRQ(CLK_EXTI_IRQn);
  NVIC_ClearPendingIRQ(OWN_EXTI_IRQn);
  HAL_NVIC_EnableIRQ(CLK_EXTI_IRQn);
  HAL_NVIC_EnableIRQ(OWN_EXTI_IRQn);
}

/* --- Arbitragem segura (OWN ativo-baixo em Open-Drain) --- */
static bool Bus_Acquire(uint32_t timeout_us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t limit = timeout_us * cycles_per_us;

  while (1)
  {
    __disable_irq();
    if ((bus_state == BUS_IDLE) && ((OWN_GPIO_Port->IDR & OWN_Pin) != 0U))
    {
      /* Tomou posse: desliga EXTI locais, puxa OWN=LOW (Open-Drain) */
      bus_state = BUS_TX;
      HAL_NVIC_DisableIRQ(CLK_EXTI_IRQn);
      HAL_NVIC_DisableIRQ(OWN_EXTI_IRQn);
      Bus_SetOwnLowOpenDrain();
      __enable_irq();

      /* Aguarda o outro no processar EXTI1 (borda de descida de OWN) e entrar em BUS_RX */
      Bus_DelayUs(4U);

      /* Agora e 100% seguro habilitar D0..D7 e CLK como saida Push-Pull */
      Bus_SetDataOutput();
      Bus_SetClkOutput();
      return true;
    }
    __enable_irq();

    if ((DWT->CYCCNT - start) >= limit)
    {
      return false;
    }
  }
}

static void Bus_Release(void)
{
  /* 1. Garante CLK em LOW */
  CLK_GPIO_Port->BSRR = (uint32_t)CLK_Pin << 16U;

  /* 2. PRIMEIRO devolve D0..D7 e CLK para INPUT (High-Z) antes de soltar OWN */
  Bus_SetDataInput();
  Bus_SetClkInput();
  Bus_DelayUs(1U);

  /* 3. Solta OWN (Open-Drain -> HIGH pelo pull-up), disparando borda de subida no receptor */
  OWN_GPIO_Port->BSRR = OWN_Pin;
  Bus_DelayUs(3U);
  Bus_SetOwnInput();

  /* 4. Limpa interrupcoes pendentes geradas pela propria transicao e volta a IDLE */
  __disable_irq();
  bus_state = BUS_IDLE;
  Bus_ClearAndEnableEXTI();
  __enable_irq();
}

static inline void Bus_WriteByte(uint8_t byte)
{
  uint32_t hp = bus_half_period_us;
  if (hp == 0U)
  {
    hp = 1U;
  }

  /* Coloca 8 bits no barramento em 1 instrucao atomica (so toca bits 0..7) */
  D0_GPIO_Port->BSRR = 0x00FF0000U | (uint32_t)byte;
  Bus_DelayUs(hp);

  /* Borda de subida do CLK: receptor amostra D0..D7 via EXTI0 */
  CLK_GPIO_Port->BSRR = CLK_Pin;
  Bus_DelayUs(hp);

  /* Borda de descida do CLK */
  CLK_GPIO_Port->BSRR = (uint32_t)CLK_Pin << 16U;
}

/* --- API Publica --- */
void Bus_Init(void)
{
  DWT_Init();

  HAL_NVIC_DisableIRQ(CLK_EXTI_IRQn);
  HAL_NVIC_DisableIRQ(OWN_EXTI_IRQn);

  bus_state      = BUS_IDLE;
  rx_idx         = 0U;
  rx_frame_len   = 0U;
  rx_frame_ready = false;

  /* Estado inicial seguro: todas as linhas em alta impedancia */
  Bus_SetDataInput();
  Bus_SetClkInput();
  Bus_SetOwnInput();

  Bus_ClearAndEnableEXTI();
}

uint8_t Bus_CRC8(const uint8_t *data, uint16_t len)
{
  uint8_t crc = 0x00U;
  for (uint16_t i = 0U; i < len; i++)
  {
    crc ^= data[i];
    for (uint8_t b = 0U; b < 8U; b++)
    {
      crc = (crc & 0x80U) ? (uint8_t)((crc << 1U) ^ 0x07U) : (uint8_t)(crc << 1U);
    }
  }
  return crc;
}

Bus_Status_t Bus_SendFrame(uint8_t type, const uint8_t *payload, uint8_t len, uint32_t timeout_us)
{
  uint8_t frame[BUS_MAX_FRAME];

  if (len > BUS_MAX_PAYLOAD)
  {
    return BUS_ERR_LEN;
  }

  frame[0] = type;
  frame[1] = len;
  if ((len > 0U) && (payload != NULL))
  {
    memcpy(&frame[2], payload, len);
  }
  frame[2U + len] = Bus_CRC8(frame, (uint16_t)(2U + len));

  if (!Bus_Acquire(timeout_us))
  {
    return BUS_ERR_BUSY;
  }

  uint16_t total = (uint16_t)(3U + len);
  for (uint16_t i = 0U; i < total; i++)
  {
    Bus_WriteByte(frame[i]);
  }

  Bus_Release();
  return BUS_OK;
}

bool Bus_FrameAvailable(void)
{
  return rx_frame_ready;
}

bool Bus_ReadFrame(uint8_t *type, uint8_t *payload, uint8_t *len, bool *crc_ok)
{
  uint8_t local[BUS_MAX_FRAME];
  uint16_t n;

  if (!rx_frame_ready)
  {
    return false;
  }

  __disable_irq();
  n = rx_frame_len;
  if (n > BUS_MAX_FRAME)
  {
    n = BUS_MAX_FRAME;
  }
  for (uint16_t i = 0U; i < n; i++)
  {
    local[i] = rx_buf[i];
  }
  rx_frame_ready = false;
  __enable_irq();

  if (n < 3U)
  {
    if (crc_ok != NULL) { *crc_ok = false; }
    return false;
  }

  uint8_t f_type = local[0];
  uint8_t f_len  = local[1];
  bool valid     = false;

  if ((uint16_t)(f_len + 3U) == n)
  {
    uint8_t calc = Bus_CRC8(local, (uint16_t)(2U + f_len));
    valid = (calc == local[2U + f_len]);
    if (valid && (payload != NULL) && (f_len > 0U))
    {
      memcpy(payload, &local[2], f_len);
    }
  }

  if (type != NULL)   { *type = f_type; }
  if (len != NULL)    { *len = f_len; }
  if (crc_ok != NULL) { *crc_ok = valid; }
  return true;
}

/* --- Interrupcoes Externas (EXTI0 = CLK, EXTI1 = OWN) --- */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == CLK_Pin)
  {
    if ((bus_state == BUS_RX) && (rx_idx < BUS_MAX_FRAME))
    {
      rx_buf[rx_idx++] = (uint8_t)(D0_GPIO_Port->IDR & 0xFFU);
    }
  }
  else if (GPIO_Pin == OWN_Pin)
  {
    if ((OWN_GPIO_Port->IDR & OWN_Pin) == 0U)
    {
      /* Borda de descida de OWN: outro no tomou posse do barramento */
      if (bus_state == BUS_IDLE)
      {
        rx_idx = 0U;
        bus_state = BUS_RX;
      }
    }
    else
    {
      /* Borda de subida de OWN: outro no liberou o barramento (fim do frame) */
      if (bus_state == BUS_RX)
      {
        rx_frame_len   = rx_idx;
        rx_frame_ready = true;
        bus_state      = BUS_IDLE;
      }
    }
  }
}
