# Estimador de Pose via I2C (STM32F103C8T6 + MPU6050 + SSD1306)

**Aluno:** Antonni Guedes Alves de Moraes

Projeto referente ao Laboratório de I2C, implementando a leitura de um sensor inercial **MPU6050**, estimação dos ângulos de **Roll, Pitch e Yaw** por **Filtro Complementar** e exibição de telemetria e animação em tempo real em um display **OLED SSD1306**.

**Vídeo de demonstração:** [Link do YouTube](https://youtube.com/shorts/ie_olJ_XFGA)

---

## Visão Geral e Hardware

* **MCU:** STM32F103C8T6 (*WeAct Studio BluePill Plus*), clock `SYSCLK = 8 MHz` (HSI) e `APB1 = 4 MHz`.
* **Barramento I2C1 (100 kHz, 7 bits):** `PB6` (`SCL`) e `PB7` (`SDA`), compartilhado entre:
  * **MPU6050:** endereço `0x68` (`AD0 = GND`, *fallback* para `0x69`), configurado em $\pm 2g$, $\pm 250\ \text{deg/s}$, DLPF em ~42 Hz e taxa de 100 Hz.
  * **OLED SSD1306 (128×64):** endereço `0x3C`, controlado por biblioteca externa (`ssd1306`).
* **Botão `KEY` (`PA0`):** configurado com *pull-down* interno e interrupção externa (`EXTI0`, borda de subida, *debounce* de 200 ms) para alternar entre as telas do display.

---

## Equações

### Conversão para Unidades de Engenharia

Para $\pm 2g$ ($S_a = 16384\ \text{LSB}/g$) e $\pm 250\ \text{deg/s}$ ($S_g = 131{,}0\ \text{LSB}/(\text{deg/s})$):

$$a_{x,y,z}\,[g] = \frac{A_{\text{raw},x,y,z}}{S_a}, \qquad a_{x,y,z}\,[\text{m/s}^2] = a_{x,y,z}\,[g] \cdot 9{,}80665$$

$$g_{x,y,z}\,[\text{deg/s}] = \frac{G_{\text{raw},x,y,z} - \text{bias}_{x,y,z}}{S_g}$$

### Filtro Complementar (Roll, Pitch e Yaw)

Ângulos instantâneos obtidos pelo acelerômetro:

$$\phi_{\text{acc}} = \operatorname{atan2}(a_y, a_z) \cdot \frac{180}{\pi}, \qquad \theta_{\text{acc}} = \operatorname{atan2}\left(-a_x, \sqrt{a_y^2 + a_z^2}\right) \cdot \frac{180}{\pi}$$

Fusão complementar com $\alpha = 0{,}96$ (96% giroscópio, 4% acelerômetro) e integração do giroscópio $Z$ com zona morta anti-deriva para o Yaw:

$$\phi[k] = \alpha \cdot (\phi[k-1] + g_x \Delta t) + (1 - \alpha) \cdot \phi_{\text{acc}}[k]$$

$$\theta[k] = \alpha \cdot (\theta[k-1] + g_y \Delta t) + (1 - \alpha) \cdot \theta_{\text{acc}}[k]$$

$$\psi[k] = \psi[k-1] + g_z \Delta t \qquad (|g_z| \ge 0{,}5\ \text{deg/s})$$

---

## Diagramas

### Filtro Complementar

```mermaid
flowchart LR
    A["Acelerômetro (ax, ay, az)"] --> B["atan2 (Roll_acc, Pitch_acc)"]
    B --> C["(1 - alpha)"]
    G["Giroscópio (gx, gy)"] --> I["angle[k-1] + g * dt"]
    I --> H["alpha"]
    C --> S(("+"))
    H --> S
    S --> O["Roll, Pitch"]
    O -.-> I

    GZ["Giroscópio (gz)"] --> DB["|gz| >= 0.5 deg/s"]
    DB --> IY["yaw[k-1] + gz * dt"]
    IY --> OY["Yaw"]
```

### Máquina de Estados

```mermaid
stateDiagram-v2
    [*] --> Init: Boot (HAL + I2C1 + OLED + PA0)
    Init --> Erro: MPU6050 ausente
    Erro --> Init: Nova tentativa (1 s)
    Init --> Calibracao: WHO_AM_I OK
    Calibracao --> Operacao: 200 amostras (bias giroscópio)

    state Operacao {
        [*] --> Telemetria
        Telemetria --> Animacao: Botão PA0 (EXTI0)
        Animacao --> Telemetria: Botão PA0 (EXTI0)
    }
```

---

## Como Utilizar

1. Ligue o conjunto com o MPU6050 em repouso sobre uma superfície plana até concluir a calibração do giroscópio (~1 s).
2. Pressione o botão **KEY (`PA0`)** para alternar entre as duas telas:
   * **Tela 1 (`[1/2]`):** aceleração linear (`m/s²`), velocidade angular (`deg/s`) e pose (`R`, `P`, `Y` em graus).
   * **Tela 2 (`2`):** horizonte artificial animado (Roll/Pitch), bússola/aeronave giratória (Yaw) e leitura numérica de `R`, `P` e `Y`.
3. Gire o sensor em incrementos de $90^{\circ}$ nos eixos $X$ (Roll), $Y$ (Pitch) e $Z$ (Yaw) para validar os ângulos estimados.
