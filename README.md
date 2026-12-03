# Robô Equilibrista com Controle PID (Arduino Uno)

Projeto prático de estabilização vertical de um robô equilibrista de duas rodas (análogo ao pêndulo invertido) utilizando controlador PID discreto embarcado em **Arduino Uno**, sensor inercial **MPU-6050** e ponte H **L298N**, desenvolvido no contexto do artigo para a **XXIII CEEL**.

## Parâmetros Principais do Sistema
- **Microcontrolador:** Arduino Uno
- **Sensor inercial (IMU):** MPU-6050 (I²C `0x68`, giroscópio `±250 °/s`, DLPF em `42 Hz`)
- **Acionamento:** Ponte H L298N + motores DC de 7 V com redução 1:48 em chassi de acrílico de dois níveis
- **Frequência de controle:** `100 Hz` (`dt = 0,01 s` via `micros()`)
- **Estimativa angular:** Filtro complementar (`0,98` giroscópio / `0,02` acelerômetro) após 500 amostras de calibração inicial
- **Ganhos PID iniciais:** `Kp = 25,0`, `Ki = 65,0` (anti-windup em `[-3,0; 3,0]`), `Kd = 1,45` (taxa filtrada com `0,7` anterior + `0,3` atual)
- **Compensação de zona morta e segurança:** `minPWM = 48` para `|u[k]| >= 0,3`; corte de segurança acima de `35°`

## Estrutura do Repositório
```text
├── firmware/           # Código do Arduino (.ino)
├── dados_testes/       # Logs (.csv) e scripts de gráficos
├── figuras/            # Esquemáticos, fotos do protótipo e gráficos
├── artigo/             # Rascunhos e arquivos do artigo (XXIII CEEL)
└── README.md           # Documentação principal do repositório
