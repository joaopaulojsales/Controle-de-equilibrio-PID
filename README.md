# Robô Equilibrista com Controle PID (Arduino Uno)

Projeto prático de estabilização vertical de um robô equilibrista de duas rodas (análogo a um pêndulo invertido sobre base móvel) utilizando controlador **PID discreto** embarcado em **Arduino Uno**, sensor inercial **MPU-6050 (HW-123)** e driver de ponte H **L298N**.

## Visão Geral do Hardware e Montagem

A partir das inspeções físicas e do esquemático do projeto, o protótipo conta com:
- **Microcontrolador:** Arduino Uno R3
- **Sensor inercial (IMU):** MPU-6050 (módulo HW-123, barramento I²C no endereço `0x68`)
- **Driver de potência:** Ponte H dupla L298N com dissipador térmico e bornes de parafuso para alimentação e motores
- **Atuadores:** Dois motores DC amarelos com caixa de redução e rodas de borracha
- **Alimentação e estrutura:** Chassi com suporte superior/estrutural, chave liga/desliga e suporte de pilhas/baterias recarregáveis AA (Multilaser 2500 mAh Ni-MH 1,2 V) com referência de terra (`GND`) comum entre os módulos

### Registros Visuais do Protótipo

| Vista Superior (Alimentação e Chassi) | Vista Frontal (Eletrônica e Motores) |
| :---: | :---: |
| ![Vista superior do robô equilibrista com suporte de pilhas e chave](<img width="1280" height="720" alt="WhatsApp Image 2026-11-29 at 17 43 33" src="https://github.com/user-attachments/assets/225c56b7-72d5-4842-859d-9202c3303e7b" />) | ![Vista frontal com Arduino Uno, ponte H L298N, MPU-6050 e motores DC](<img width="720" height="1280" alt="WhatsApp Image 2026-11-29 at 17 43 25" src="https://github.com/user-attachments/assets/9c502a8a-cc1a-4328-87ef-23c479da2f54" />)
 |

> **Esquemático:** O diagrama elétrico do projeto encontra-se em `hardware/Schematic_Carrinho-PID_2026-12-03.pdf`.

## Pinagem e Conexões

| Componente / Pino | Conexão no Arduino Uno | Função |
| :--- | :--- | :--- |
| `ENA` (L298N) | `D5` (PWM) | Controle PWM do motor esquerdo (Motor A) |
| `IN1` (L298N) | `D6` | Sentido de rotação do motor esquerdo |
| `IN2` (L298N) | `D7` | Sentido de rotação do motor esquerdo |
| `IN3` (L298N) | `D8` | Sentido de rotação do motor direito |
| `IN4` (L298N) | `D9` | Sentido de rotação do motor direito |
| `ENB` (L298N) | `D10` (PWM) | Controle PWM do motor direito (Motor B) |
| `SDA` (MPU-6050) | `A4` (`SDA`) | Dados I²C |
| `SCL` (MPU-6050) | `A5` (`SCL`) | Clock I²C |
| `VCC` / `GND` | `5V` / `GND` (comum) | Alimentação lógica e referência de terra unificada |

## Parâmetros do Firmware (`carrinho_pid.ino`)

- **Frequência de controle:** `100 Hz` (`dt = 0.01 s`, a cada `10000 µs` via `micros()`)
- **Configuração do MPU-6050:** Giroscópio em `±250 °/s` (`0x1B` -> `0x00`) e filtro digital interno **DLPF em `42 Hz`** (`0x1A` -> `0x03`)
- **Estimação de ângulo:**
  - Ângulo do acelerômetro calculado via `atan2(rawAccY, rawAccZ)` com compensação de `zeroOffset`
  - **Filtro complementar:** `0.98` (giroscópio eixo X calibrado com `gyroOffsetX` e escala `131.0`) + `0.02` (ângulo do acelerômetro)
  - **Velocidade angular filtrada:** `0.85 * filteredGyroX + 0.15 * gyroRateX` para a parcela derivativa
- **Ganhos PID configurados no código:**
  - `Kp = 16.0`
  - `Ki = 15.0` (com *anti-windup* limitando `integral` em `[-3.0, 3.0]`)
  - `Kd = 1.0` (`derivative = -filteredGyroX`)
  - `setpoint = 0.0` graus
- **Zona morta e segurança:**
  - Motores desligados se `|output| < 0.3`
  - Compensação de zona morta com `minPWM = 48` (`pwm = minPWM + abs(output)`, limitado entre `0` e `255`)
  - **Trava de segurança:** Desliga os motores e zera `integral` se `|pitchAngle - setpoint| > 35.0` graus

## Como Executar e Ajustar

1. Abra `firmware/carrinho_pid.ino` na IDE do Arduino e faça o upload para o **Arduino Uno**.
2. **Calibração inicial:** Logo após ligar, mantenha o robô na posição vertical por cerca de 2 segundos enquanto `calibrateSensors()` coleta **500 amostras** para calcular `gyroOffsetX` e `zeroOffset`.
3. **Monitoramento e telemetria:** Abra o Serial Monitor ou Serial Plotter a **115200 bps**. A cada `50 ms`, o código envia dados no formato CSV:
   `Tempo(ms), Ângulo, Setpoint, P, I, D, Saída_PID, Vel_Angular`
4. **Ajuste em tempo real via Serial:** Envie comandos seguidos do valor numérico:
   - `p<valor>` — ajusta `Kp` (ex.: `p18.0`)
   - `i<valor>` — ajusta `Ki` (ex.: `i12.0`)
   - `d<valor>` — ajusta `Kd` (ex.: `d1.2`)
   - `s<valor>` — ajusta `setpoint` (ex.: `s0.0`)
   - `m<valor>` — ajusta `minPWM` (ex.: `m45`)
   - `r` — zera o integrador (`integral = 0`)
   - `h` — exibe as instruções no Monitor Serial

## Estrutura do Repositório

```text
├── firmware/
│   └── carrinho_pid.ino
├── hardware/
│   └── Schematic_Carrinho-PID_2026-12-03.pdf
├── imagens/
│   ├── vista_superior_baterias.jpeg
│   └── vista_frontal_eletronica.jpeg
└── README.md
