# Potenciômetro Digital Óptico (Digipot) via ADC, DAC e DMA (STM32F407VET6)

**Aluno:** Antonni Guedes Alves de Moraes

Projeto referente ao Laboratório de ADC, DAC e DMA, implementando um potenciômetro digital óptico (**LED + LDR** acoplados) controlado por uma palavra digital `uint8_t res` (0–255), com leitura da resistência via **ADC1**, atuação por **DAC (8 bits)** via *Look-Up Table* (**LUT**), recalibração em tempo real por **UART + DMA** e aplicação exemplo em rampa/fader.

**Vídeo de demonstração:** [Link do YouTube](https://youtu.be/jLaW7yhFJFs)

---

## Visão Geral e Hardware

* **MCU:** STM32F407VET6, `SYSCLK = 168 MHz` (HSI + PLL), `APB1 = 42 MHz`, `APB2 = 84 MHz`.
* **DAC (`PA4` – `DAC_OUT1`):** resolução de **8 bits** (`DAC_ALIGN_8B_R`, valores `0..255`, buffer interno habilitado), acionando o LED acoplado ao LDR (isolados da luz ambiente com fita isolante).
* **ADC1 (`PA5` – `ADC1_IN5`):** resolução de **12 bits** (`0..4095`), tempo de amostragem de **480 ciclos** (alta impedância do LDR) e média móvel de **32 amostras** por leitura, medindo o ponto médio do divisor de tensão (`3,3 V → LDR → PA5 → R_fixo (10 kΩ) → GND`).
* **LUT + UART/DMA (`USART1` – `PA9` TX / `PA10` RX, 115200 bps 8N1):** tabela `uint8_t digipot_lut[256]` (256 bytes) sobrescrita diretamente em memória pelo **DMA2 Stream 2** (`HAL_UART_Receive_DMA`) para recalibração caso o LED ou o LDR seja trocado.
* **Aplicação exemplo:** fader/atenuador em rampa automática `res = 0 → 255 → 0` (`demo_mode = 1`). Para testes estáticos com multímetro, basta definir `demo_mode = 0` e alterar `res` nas *Live Expressions*.

---

## Equações

### Tensão de Saída do DAC (8 bits)

$$V_{\text{DAC}} = V_{\text{DDA}} \cdot \frac{\text{LUT}[\text{res}]}{255}, \qquad V_{\text{DDA}} \approx 3{,}3\ \text{V}$$

### Resistência do LDR via Divisor de Tensão

No divisor $V_{CC} \rightarrow R_{\text{LDR}} \rightarrow V_{\text{ADC}} \rightarrow R_{\text{fixo}} \rightarrow \text{GND}$ com $R_{\text{fixo}} = 10\ \text{k}\Omega$ e ADC de 12 bits:

$$V_{\text{ADC}} = V_{CC} \cdot \frac{R_{\text{fixo}}}{R_{\text{LDR}} + R_{\text{fixo}}} \implies R_{\text{LDR}} = R_{\text{fixo}} \cdot \frac{4095 - \overline{\text{ADC}}}{\overline{\text{ADC}}}$$

### Erro Quadrático Médio (RMSE)

$$\text{RMSE} = \sqrt{\frac{1}{N}\sum_{i=1}^{N}\left(R_{\text{multímetro},i} - R_{\text{ADC},i}\right)^2}$$

---

## Curva Característica (`Resistência_digipot × uint8_t res`)

Os dados completos da varredura (`0..255`) estão em [curva_digipot.csv](curva_digipot.csv).

![Curva Característica do Digipot](curva_digipot.png)

Comportamento observado nas 3 regiões:
* **Saturação clara (`res = 0..40`, `DAC = 255..215`):** LED próximo ao brilho máximo; $R_{\text{LDR}}$ estabiliza em **~318–323 Ω**.
* **Região ativa (`res = 40..106`, `DAC = 215..149`):** transição útil do digipot, variando de **323 Ω** até **~188 kΩ** com resposta fortemente exponencial (característica típica da junção LED + fotocondutividade do LDR).
* **Corte do LED / escuro (`res = 107..255`, `DAC = 148..0`):** $V_{\text{DAC}}$ cai abaixo da tensão direta do LED ($V_f \approx 1{,}9\ \text{V}$), apagando o emissor e saturando o LDR na resistência de escuro (**~189–226 kΩ**).

---

## Diagrama de Arquitetura

```mermaid
flowchart LR
    PC["PC (UART 115200)"] -->|"256 bytes (Nova LUT)"| DMA["DMA2 Stream 2"]
    DMA -->|"Sobrescreve RAM"| LUT["digipot_lut[256] (8-bit)"]
    RES["uint8_t res (0..255)"] --> LUT
    LUT --> DAC["DAC_OUT1 (PA4, 8-bit)"]
    DAC --> LED["LED + LDR (Acoplados)"]
    LED --> DIV["Divisor (LDR + 10 kΩ)"]
    DIV --> ADC["ADC1_IN5 (PA5, 12-bit, média 32x)"]
    ADC --> CALC["R_LDR (Ω)"]
    CALC -->|"CSV / ACK"| PC
```

---

## Roteiro de Testes e RMSE

Foram selecionados **10 pontos** distribuídos ao longo da região ativa (`res = 40..105`) para validação com multímetro nos terminais A–B do LDR (desconectado do divisor durante a medição ôhmica, com `demo_mode = 0`):

| # | `uint8_t res` | `dac_8b` | $R_{\text{ADC}}$ (Ω) | $R_{\text{multímetro}}$ (Ω) | Erro (Ω) | Erro Rel. (%) |
| :-: | :-: | :-: | --: | --: | --: | --: |
| 1 | 40 | 215 | 323 | 379 | +56 | 14,78% |
| 2 | 60 | 195 | 458 | 535 | +77 | 14,39% |
| 3 | 75 | 180 | 851 | 971 | +120 | 12,36% |
| 4 | 82 | 173 | 1 699 | 1 850 | +151 | 8,16% |
| 5 | 86 | 169 | 3 509 | 3 630 | +121 | 3,33% |
| 6 | 89 | 166 | 7 618 | 7 780 | +162 | 2,08% |
| 7 | 92 | 163 | 19 682 | 20 700 | +1 018 | 4,92% |
| 8 | 95 | 160 | 52 451 | 58 900 | +6 449 | 10,95% |
| 9 | 98 | 157 | 108 578 | 128 000 | +19 422 | 15,17% |
| 10 | 105 | 150 | 184 335 | 210 000 | +25 665 | 12,22% |

* **RMSE global (10 pontos):** **10 385,66 Ω (~10,39 kΩ)**
* **RMSE até ~20 kΩ (pontos 1 a 7):** **400,62 Ω**
* **Erro relativo médio (MAPE):** **9,84%**

![Comparação R_ADC vs R_multímetro](comparacao_radc_multimetro.png)

**O erro é aceitável?**
Sim para aplicações analógicas tolerantes (controle de ganho/volume, *faders* e filtros ajustáveis), especialmente na região central próxima a $R_{\text{fixo}} = 10\ \text{k}\Omega$ (`res = 86..92`), onde o erro relativo ficou entre **2% e 5%**. O RMSE global (~10,39 kΩ) é dominado pelos três últimos pontos ($> 50\ \text{k}\Omega$), onde o divisor com $10\ \text{k}\Omega$ entrega tensões muito baixas ao ADC, amplificando o impacto de tolerância do resistor, inércia/oscilação do LDR e quantização de 8 bits do DAC. Para instrumentação de precisão, esse erro não seria aceitável sem malha fechada ou calibração em múltiplos divisores.

---

## Como Utilizar

1. **Montagem:** conecte o LED em `PA4` (`DAC_OUT1`), o divisor `3,3 V → LDR → PA5 → 10 kΩ → GND` em `PA5` (`ADC1_IN5`) e o conversor USB-Serial em `PA9` (TX) / `PA10` (RX) a **115200 bps**.
2. **Coleta da curva:** mantenha `RUN_SWEEP_ON_BOOT 1` em [main.c](Lab%20ADC-DAC-DMA%20STM32/Core/Src/main.c) e capture a saída CSV no terminal serial ao reiniciar a placa.
3. **Recalibração da LUT via UART + DMA:** envie 256 bytes (`uint8_t`) usando [send_lut_test.py](send_lut_test.py):
   ```bash
   python3 send_lut_test.py /dev/cu.SUA_PORTA step
   ```
   O STM32 sobrescreve `digipot_lut` via DMA e responde `LUT atualizada via UART+DMA!`.
