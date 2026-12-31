/**
 * @file    bus_proto.h
 * @brief   Protocolo paralelo sincrono half-duplex de 8 bits via GPIO + NVIC (EXTI)
 *          com arbitragem por linha OWN (Open-Drain), CRC-8 e handshake ACK/NACK.
 */
#ifndef __BUS_PROTO_H
#define __BUS_PROTO_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Tipos de frame */
#define BUS_FRAME_DATA        0xAAU
#define BUS_FRAME_ACK         0x06U
#define BUS_FRAME_NACK        0x15U

/* Tamanhos maximos */
#define BUS_MAX_PAYLOAD       128U
#define BUS_HEADER_SIZE       2U    /* TYPE + LEN */
#define BUS_CRC_SIZE          1U    /* CRC-8 */
#define BUS_MAX_FRAME         (BUS_HEADER_SIZE + BUS_MAX_PAYLOAD + BUS_CRC_SIZE)

/* Estados do barramento */
typedef enum {
  BUS_IDLE = 0,
  BUS_TX,
  BUS_RX
} Bus_State_t;

/* Resultado da transmissao */
typedef enum {
  BUS_OK = 0,
  BUS_ERR_BUSY,
  BUS_ERR_LEN
} Bus_Status_t;

/* Tempo de meio periodo do clock em microssegundos (ajustavel em tempo real) */
extern volatile uint32_t bus_half_period_us;

/* API publica */
void         Bus_Init(void);
uint8_t      Bus_CRC8(const uint8_t *data, uint16_t len);
Bus_Status_t Bus_SendFrame(uint8_t type, const uint8_t *payload, uint8_t len, uint32_t timeout_us);
bool         Bus_FrameAvailable(void);
bool         Bus_ReadFrame(uint8_t *type, uint8_t *payload, uint8_t *len, bool *crc_ok);
uint32_t     Bus_GetCycles(void);
float        Bus_CyclesToUs(uint32_t cycles);


#endif /* __BUS_PROTO_H */
