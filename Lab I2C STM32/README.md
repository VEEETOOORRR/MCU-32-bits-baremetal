# Estimador de Pose de Aeronave via I2C (STM32F103C8T6 + MPU6050 + OLED SSD1306)

Projeto referente ao **Lab – I2C STM32** (Curso 2: Introdução aos Microcontroladores de 32 bits – Bare Metal, Virtus-CC), implementando a aquisição de dados inerciais de 6 graus de liberdade com o sensor **MPU6050**, fusão sensorial por **Filtro Complementar** para estimação dos ângulos de **Roll, Pitch e Yaw**, e exibição de telemetria + animação gráfica em tempo real em um display **OLED SSD1306 (128×64)** compartilhando o barramento **I2C1**.

---

## Arquitetura e Hardware

* **Microcontrolador:** STM32F103C8T6 (*Blue Pill*, Cortex-M3, `SYSCLK = 8 MHz` HSI, `APB1 = 4 MHz`).
* **Barramento I2C1 (100 kHz, endereçamento 7 bits):**
  * `PB6` → `I2C1_SCL`
  * `PB7` → `I2C1_SDA`
* **Botão de Usuário (`KEY` — WeAct BluePill Plus):** `PA0` configurado como entrada com *pull-down* interno e interrupção externa na borda de subida (`EXTI0`, ativo em nível alto com *debounce* de 200 ms) para alternar entre as telas do display.
* **Dispositivos no barramento I2C1:**
  * **MPU6050 (IMU 6-DOF):** endereço `0x68` (`AD0 = GND`, com *fallback* automático para `0x69`).
  * **Display OLED SSD1306 (128×64):** endereço `0x3C`, controlado por biblioteca externa (`ssd1306.c` / `ssd1306.h` / `ssd1306_fonts.c`).

### Estrutura de Módulos

| Arquivo | Responsabilidade |
| :--- | :--- |
| `Core/Inc/mpu6050.h` / `Core/Src/mpu6050.c` | Biblioteca I2C para o MPU6050: verificação de `WHO_AM_I`, configuração de clock/DLPF/escalas, leitura em rajada (*burst read*) de 14 bytes, calibração de *bias* do giroscópio e conversão para unidades de engenharia ($g$, $\text{m/s}^2$, $^{\circ}/\text{s}$ e $^{\circ}\text{C}$). |
| `Core/Inc/complementary_filter.h` / `Core/Src/complementary_filter.c` | Filtro Complementar para cálculo de Roll, Pitch e Yaw com proteção na fronteira $\pm 180^{\circ}$, rejeição de acelerações lineares bruscas e zona morta anti-deriva no Yaw. |
| `Core/Inc/display_ui.h` / `Core/Src/display_ui.c` | Interface gráfica no OLED SSD1306: tela de calibração com barra de progresso, **Tela 1 (Telemetria Completa)** e **Tela 2 (Animação de Horizonte Artificial + Bússola de Yaw)**. |
| `Core/Src/main.c` | Inicialização dos periféricos (I2C1, GPIO/EXTI0 em `PA0`), calibração na partida, escalonamento não-bloqueante (100 Hz para IMU, ~8 Hz para display) e troca de tela sob demanda via interrupção do botão. |

---

## Equações Utilizadas

### 1. Conversão para Unidades de Engenharia

Configurando o MPU6050 em $\pm 2g$ ($S_a = 16384\text{ LSB}/g$) e $\pm 250^{\circ}/\text{s}$ ($S_g = 131{,}0\text{ LSB}/(^{\circ}/\text{s})$):

$$a_{x,y,z}\,[g] = \frac{\text{ACCEL\_RAW}_{x,y,z}}{S_a}, \qquad a_{x,y,z}\,[\text{m/s}^2] = a_{x,y,z}\,[g] \cdot 9{,}80665$$

$$g_{x,y,z}\,[^{\circ}/\text{s}] = \frac{\text{GYRO\_RAW}_{x,y,z} - \text{bias}_{x,y,z}}{S_g}$$

### 2. Ângulos Instantâneos pelo Acelerômetro

Seguindo a convenção aeroespacial (Roll em torno de $X$, Pitch em torno de $Y$, Yaw em torno de $Z$):

$$\phi_{\text{acc}} = \operatorname{atan2}\left(a_y,\; a_z\right) \cdot \frac{180}{\pi}$$

$$\theta_{\text{acc}} = \operatorname{atan2}\left(-a_x,\; \sqrt{a_y^2 + a_z^2}\right) \cdot \frac{180}{\pi}$$

### 3. Filtro Complementar (Roll, Pitch e Yaw)

Com $\alpha = 0{,}96$ (96% giroscópio em altas frequências + 4% acelerômetro em baixas frequências para corrigir a deriva):

$$\phi[k] = \alpha \cdot \left(\phi[k-1] + g_x \cdot \Delta t\right) + (1 - \alpha) \cdot \phi_{\text{acc}}[k]$$

$$\theta[k] = \alpha \cdot \left(\theta[k-1] + g_y \cdot \Delta t\right) + (1 - \alpha) \cdot \theta_{\text{acc}}[k]$$

Como o MPU6050 é um sensor de 6 eixos (sem magnetômetro), o ângulo de guinada (**Yaw**) é estimado por integração da velocidade angular $g_z$ compensada de *bias*, com zona morta de $0{,}5^{\circ}/\text{s}$ para minimizar deriva em repouso:

$$\psi[k] = \psi[k-1] + g_z \cdot \Delta t \quad (\text{para } |g_z| \ge 0{,}5^{\circ}/\text{s})$$

---

## Diagramas

### Diagrama de Blocos do Filtro Complementar

```mermaid
flowchart LR
    A["Acelerômetro (ax, ay, az)"] --> B["Cálculo Trigonométrico<br/>atan2 (Roll_acc, Pitch_acc)"]
    B --> C["Ganho Passa-Baixas<br/>(1 - alpha)"]
    G["Giroscópio (gx, gy)"] --> I["Integração<br/>angle[k-1] + g * dt"]
    I --> H["Ganho Passa-Altas<br/>(alpha)"]
    C --> S(("+"))
    H --> S
    S --> O["Roll, Pitch Estimados"]
    O -.->|"Realimentação [k-1]"| I

    GZ["Giroscópio (gz)"] --> DB["Zona Morta<br/>|gz| >= 0.5 deg/s"]
    DB --> IY["Integração<br/>yaw[k-1] + gz * dt"]
    IY --> OY["Yaw Estimado"]
```

### Fluxo de Estados do Firmware

```mermaid
stateDiagram-v2
    [*] --> InitPeripherals: Reset / Boot
    InitPeripherals --> InitOLED: HAL + Clock + I2C1
    InitOLED --> InitMPU6050: Tela de Boas-Vindas
    InitMPU6050 --> ErrorLoop: MPU6050 ausente
    ErrorLoop --> InitMPU6050: Nova tentativa (1s)
    InitMPU6050 --> CalibrateGyro: WHO_AM_I OK
    CalibrateGyro --> InitFilter: 200 amostras (bias XYZ)
    InitFilter --> Running: Alinha Roll/Pitch inicial

    state Running {
        [*] --> TelemetryPage
        TelemetryPage --> AnimationPage: Botão PA0 (EXTI0)
        AnimationPage --> TelemetryPage: Botão PA0 (EXTI0)
    }
```

---

## Telas no Display OLED

O usuário alterna entre duas telas pressionando o botão **KEY** da placa (`PA0`):

1. **Tela 1 — Telemetria Completa (`[1/2]`):** exibe simultaneamente a aceleração linear nos 3 eixos (`m/s²`), a velocidade angular nos 3 eixos (`deg/s`) e os ângulos de **Roll, Pitch e Yaw** (`deg`).
2. **Tela 2 — Animação de Pose (`2`):**
   * **Horizonte Artificial (esquerda):** linha do horizonte que inclina com **Roll** e desloca verticalmente com **Pitch**, acompanhada de marcas de $\pm 30^{\circ}$, hachuras de solo e retículo fixo da aeronave no centro.
   * **Bússola / Aeronave (topo direito):** silhueta de aeronave em vista superior que rotaciona conforme o ângulo de **Yaw**.
   * **Leitura Numérica (base direita):** valores de `R`, `P` e `Y` com resolução de $0{,}1^{\circ}$.

---

## Roteiro de Testes (Incrementos de 90°)

1. Ligue o conjunto com o MPU6050 apoiado sobre uma superfície plana e aguarde a conclusão da barra **Calibrando Gyro** (~1 s).
2. Verifique em repouso: `ACC Z ≈ +9.8 m/s²`, `GYR ≈ 0 deg/s` e `R ≈ 0°, P ≈ 0°, Y ≈ 0°`.
3. **Teste de Roll:** gire a montagem $+90^{\circ}$ e $-90^{\circ}$ em torno do eixo $X$ e observe `R` aproximar-se de $\pm 90^{\circ}$ e o horizonte artificial ficar vertical.
4. **Teste de Pitch:** incline o nariz $+90^{\circ}$ e $-90^{\circ}$ em torno do eixo $Y$ e observe `P` atingir $\pm 90^{\circ}$ e o horizonte deslocar-se verticalmente.
5. **Teste de Yaw:** gire a montagem sobre a mesa em incrementos de $90^{\circ}$ em torno do eixo $Z$ e observe `Y` avançar em passos de $90^{\circ}$ acompanhado pela rotação da aeronave na bússola.
