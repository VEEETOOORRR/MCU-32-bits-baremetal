# Protocolo Paralelo Síncrono Half-Duplex via GPIO e NVIC (STM32F103C8T6 ↔ STM32F407VET6)

**Aluno:** Antonni Guedes Alves de Moraes  
**Critério Otimizado:** **Velocidade** (barramento paralelo de 8 bits com acesso direto a registradores `BSRR`/`IDR`)

Projeto referente ao Laboratório de GPIO e NVIC, implementando do zero um protocolo de comunicação digital síncrono paralelo **half-duplex** de 8 bits utilizando exclusivamente pinos **GPIO** e interrupções externas (**EXTI/NVIC**), sem periféricos dedicados (UART/SPI/I²C). Inclui arbitragem segura por linha de posse (**`OWN`** em *Open-Drain*), verificação de integridade por **CRC-8** e handshake **ACK/NACK**.

**Vídeo de demonstração:** [Link do YouTube](https://youtu.be/ZswXYCGI_rQ)

---

## Visão Geral e Hardware

* **Módulo A (MASTER):** STM32F103C8T6 (*BluePill*), `SYSCLK = 64 MHz` (HSI + PLL).
* **Módulo B (SLAVE):** STM32F407VET6 (*Black Board*), `SYSCLK = 168 MHz` (HSI + PLL).
* **Acesso rápido de 8 bits:** os pinos `D0..D7` ocupam os bits `0..7` contíguos da mesma porta em ambas as placas, permitindo leitura (`IDR & 0xFF`) e escrita atômica (`BSRR = 0x00FF0000 | byte`) em **1 instrução**, sem afetar os pinos SWD (`PA13`/`PA14`).
* **Temporização:** contagem de ciclos pelo registrador `DWT->CYCCNT` (resolução de 1 ciclo de CPU, sem consumir Timer).

### Mapeamento de Pinos e Proteção Elétrica

| Sinal | MASTER (`F103C8T6`) | SLAVE (`F407VET6`) | Repouso (`IDLE`) | Transmitindo (`TX`) |
| :--- | :---: | :---: | :--- | :--- |
| **`D0..D7`** | `PA0..PA7` | `PD0..PD7` | `Input` (`Pull-Down`) | `Output Push-Pull` |
| **`CLK`** | `PB0` (`EXTI0`, prio 0) | `PC0` (`EXTI0`, prio 0) | `EXTI Rising` (`Pull-Down`) | `Output Push-Pull` |
| **`OWN`** | `PB1` (`EXTI1`, prio 1) | `PC1` (`EXTI1`, prio 1) | `EXTI Rising/Falling` (`Pull-Up`) | `Output Open-Drain` (`LOW`) |
| **`GND`** | `GND` | `GND` | Referência comum | Referência comum |

Para evitar contenção de barramento: `D0..D7` e `CLK` permanecem em alta impedância (`INPUT`) em repouso; só viram saída *Push-Pull* após a placa confirmar `OWN == HIGH` e puxar `OWN = LOW` (*Open-Drain*), e voltam para `INPUT` **antes** de liberar `OWN`.

---

## Especificação do Protocolo

### Formato do Frame

| Campo | Tamanho | Descrição |
| :--- | :---: | :--- |
| **`TYPE`** | 1 byte | `0xAA` (`DATA`), `0x06` (`ACK`), `0x15` (`NACK`) |
| **`LEN`** | 1 byte | Tamanho do payload (`0..128`; `100` para o teste principal, `0` para ACK/NACK) |
| **`PAYLOAD`** | `LEN` bytes | Dados úteis (`uint8_t[LEN]`) |
| **`CRC-8`** | 1 byte | CRC-8 (polinômio `0x07`, init `0x00`) calculado sobre `TYPE + LEN + PAYLOAD` |

### Equações de Desempenho

$$T_{\text{TX}} = \frac{\Delta \text{CYCCNT}}{f_{\text{CPU}} / 10^6}\ [\mu\text{s}], \qquad \text{Throughput} = \frac{\text{LEN} \cdot 1000}{T_{\text{TX}}}\ [\text{KB/s}]$$

---

## Diagramas

### Máquina de Estados (Cada Nó)

```mermaid
stateDiagram-v2
    [*] --> IDLE: Bus_Init() (D0..D7, CLK, OWN = Input)
    IDLE --> TX: Bus_Acquire() [OWN == HIGH -> OWN = LOW (OD)]
    TX --> IDLE: Bus_Release() [D0..D7/CLK = Input -> OWN = HIGH]
    IDLE --> RX: EXTI1 Falling (OWN = LOW) [rx_idx = 0]
    RX --> RX: EXTI0 Rising (CLK) [rx_buf[rx_idx++] = IDR & 0xFF]
    RX --> IDLE: EXTI1 Rising (OWN = HIGH) [rx_frame_ready = true]
```

### Sequência Half-Duplex (Dados + Handshake ACK/NACK)

```mermaid
sequenceDiagram
    participant M as MASTER (F103)
    participant S as SLAVE (F407)
    Note over M,S: Barramento IDLE (OWN = HIGH, D0..D7 e CLK = Input)
    M->>S: OWN = LOW (Open-Drain) — toma posse
    M->>S: 103 pulsos de CLK + D0..D7 [0xAA | 100 | PAYLOAD(100B) | CRC8]
    M->>S: D0..D7/CLK = Input, depois OWN = HIGH — libera barramento
    Note over S: Valida LEN e CRC-8
    S->>M: OWN = LOW (Open-Drain) — inverte posse
    S->>M: 3 pulsos de CLK + D0..D7 [0x06 (ACK) ou 0x15 (NACK) | 0 | CRC8]
    S->>M: D0..D7/CLK = Input, depois OWN = HIGH — volta a IDLE
```

---

## Roteiro de Testes (Array de 100 bytes)

Transmissão contínua de um array de **100 inteiros de 8 bits** (`tx_payload[100]`) do MASTER para o SLAVE, variando `bus_half_period_us` (meio período do clock) e medindo taxa de entrega (ACK vs. NACK/Timeout), tempo de transmissão (`tx_time_us`), tempo de ida e volta com handshake (`rtt_time_us`) e vazão efetiva (`throughput_kbps`):

| `bus_half_period_us` (µs) | Pacotes Enviados | `ACK` OK | `NACK` / Timeout | Taxa de Entrega | `tx_time_us` (µs) | `rtt_time_us` (µs) | `throughput` (KB/s) |
| :-: | --: | --: | --: | :-: | --: | --: | --: |
| 1 | 100 | 100 | 0 | 100% | 988,75 | 1 221,98 | 101,14 (~809 kbps) |
| 3 | 100 | 100 | 0 | 100% | 1 393,75 | 1 627,09 | 71,75 (~574 kbps) |
| 5 | 100 | 100 | 0 | 100% | 1 799,33 | 2 033,56 | 55,58 (~445 kbps) |
| 10 | 100 | 100 | 0 | 100% | 2 841,80 | 3 075,08 | 35,19 (~282 kbps) |

![Desempenho do barramento paralelo](desempenho_barramento.png)

* **Desempenho:** a `1 µs`, o pacote de 100 bytes é transmitido em **< 1 ms** (`988,75 µs`, **101,14 KB/s ≈ 809 kbps** — cerca de 7× a 9× acima de uma UART a 115200 bps). O custo de validação de CRC-8 + inversão do barramento + retorno do ACK (`rtt_time_us - tx_time_us`) manteve-se constante em **~233 µs** em todas as faixas.
* **Estabilidade e limite de velocidade:** embora todas as baterias de 100 pacotes da tabela tenham atingido **100% de entrega (0 NACK / 0 timeout)**, em testes prolongados no período mais curto (`bus_half_period_us = 1 µs`) observaram-se erros intermitentes de transmissão (detectados pelo **CRC-8** e sinalizados via **NACK**), indicando proximidade do limite físico de *hold time* dos jumpers e da latência de interrupção `EXTI0` em modo Debug (`-O0`). Para operação contínua com margem de segurança, `3 µs` (**71,75 KB/s**) é o ponto de equilíbrio ideal.

---

## Como Utilizar

1. Interligue `PA0..PA7 ↔ PD0..PD7`, `PB0 ↔ PC0` (`CLK`), `PB1 ↔ PC1` (`OWN`) e `GND ↔ GND` entre a BluePill (MASTER) e a F407 (SLAVE).
2. Compile e grave primeiro o projeto [SLAVE](Lab%20GPIO-NVIC%20STM32%20SLAVE/Core/Src/main.c) e em seguida o [MASTER](Lab%20GPIO-NVIC%20STM32%20MASTER/Core/Src/main.c).
3. Acompanhe nas *Live Expressions* do STM32CubeIDE:
   * **MASTER:** `tx_packets_sent`, `tx_ack_ok`, `tx_nack_count`, `tx_timeout_count`, `tx_time_us`, `rtt_time_us`, `throughput_kbps` e `bus_half_period_us`.
   * **SLAVE:** `rx_packets_ok`, `rx_crc_errors`, `rx_last_len` e `rx_payload[0..99]`.
