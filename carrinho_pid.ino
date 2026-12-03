#include <Wire.h>

// Pinos de controle da Ponte H L298N
const int ENA = 5;   // PWM Motor Esquerdo (Motor A)
const int IN1 = 6;   // Sentido Motor Esquerdo
const int IN2 = 7;   // Sentido Motor Esquerdo
const int IN3 = 8;   // Sentido Motor Direito (Motor B)
const int IN4 = 9;   // Sentido Motor Direito (Motor B)
const int ENB = 10;  // PWM Motor Direito (Motor B)

// Endereço MPU-6050 (HW-123)
const int MPU_ADDR = 0x68;

// Tempo de amostragem (10ms = 100Hz)
unsigned long lastTime = 0;
const float dt = 0.01; 

// Variáveis do MPU-6050
int16_t rawAccX, rawAccY, rawAccZ;
int16_t rawGyroX, rawGyroY, rawGyroZ;

// Calibração dos eixos corretos
float gyroOffsetX = 0.0;
float gyroRateX = 0.0;
float filteredGyroX = 0.0; // Derivada filtrada contra vibração dos motores
float zeroOffset = 0.0;
float pitchAngle = 0.0;

// Setpoint centralizado em 0.0 graus
float setpoint = 0.0; 

// Parâmetros PID Calibrados para P25 com Amortecimento
float Kp = 16.0;     // Base para erguer o carrinho
float Ki = 15.0;     // Mantém o carrinho no mesmo ponto e corrige desvios lentos
float Kd = 1.0;     // Freio para impedir extrapolação do centro
int minPWM = 48;     // Compensação de zona morta

// Estado do PID
float error = 0.0;
float integral = 0.0;
float pidOutput = 0.0;

// Controle da telemetria serial
unsigned long lastPrintTime = 0;

void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  Wire.begin();
  
  // Ativa MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); 
  Wire.write(0x00); 
  Wire.endTransmission(true);

  // Escala Giroscópio (+/- 250 deg/s)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Filtro digital interno do MPU-6050 (DLPF em 42Hz - elimina vibração das engrenagens)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission(true);

  // Calibra o giroscópio e captura o ângulo inicial
  calibrateSensors();
  printInstructions();

  lastTime = micros();
}

void loop() {
  processSerialCommands();

  unsigned long currentTime = micros();

  if ((currentTime - lastTime) >= 10000) {
    lastTime = currentTime;

    readMPU6050();

    // 1. Leitura e filtragem suave do Giroscópio no eixo X
    gyroRateX = (rawGyroX - gyroOffsetX) / 131.0;
    filteredGyroX = 0.85 * filteredGyroX + 0.15 * gyroRateX;
    
    // 2. Cálculo do ângulo usando AccY e AccZ
    float rawAngle = atan2(rawAccY, rawAccZ) * 180.0 / M_PI;
    float accelAngle = rawAngle - zeroOffset;

    // 3. Normaliza o ângulo entre -180° e +180°
    while (accelAngle > 180.0) accelAngle -= 360.0;
    while (accelAngle < -180.0) accelAngle += 360.0;

    // 4. Filtro Complementar (98% Giroscópio / 2% Acelerômetro)
    pitchAngle = 0.98 * (pitchAngle + gyroRateX * dt) + 0.02 * accelAngle;

    // 5. Trava de Segurança (+/- 35 graus a partir da vertical)
    if (abs(pitchAngle - setpoint) > 35.0) {
      stopMotors();
      integral = 0;
    } else {
      // 6. Algoritmo PID
      error = setpoint - pitchAngle;
      
      // Acúmulo integral com anti-windup ajustado
      integral += error * dt;
      integral = constrain(integral, -3.0, 3.0); 

      // Derivada usando o giroscópio filtrado
      float derivative = -filteredGyroX;

      pidOutput = (Kp * error) + (Ki * integral) + (Kd * derivative);

      driveMotors(pidOutput);
    }

    if (millis() - lastPrintTime >= 50) {
      lastPrintTime = millis();
      sendPlotterData();
    }
  }
}

void processSerialCommands() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    float val = Serial.parseFloat();

    switch (cmd) {
      case 'p': case 'P': Kp = val; break;
      case 'i': case 'I': Ki = val; break;
      case 'd': case 'D': Kd = val; break;
      case 's': case 'S': setpoint = val; break;
      case 'm': case 'M': minPWM = (int)val; break;
      case 'r': case 'R': integral = 0; break;
      case 'h': case 'H': printInstructions(); break;
    }
  }
}

void sendPlotterData() {
  float pTerm = Kp * error;
  float iTerm = Ki * integral;
  float dTerm = Kd * (-filteredGyroX); // Corrigido para a derivada filtrada do eixo X

  // Formato CSV: Tempo(ms), Ângulo, Setpoint, P, I, D, Saída_PID, Vel_Angular
  Serial.print(millis());
  Serial.print(",");
  Serial.print(pitchAngle, 2);
  Serial.print(",");
  Serial.print(setpoint, 2);
  Serial.print(",");
  Serial.print(pTerm, 2);
  Serial.print(",");
  Serial.print(iTerm, 2);
  Serial.print(",");
  Serial.print(dTerm, 2);
  Serial.print(",");
  Serial.print(pidOutput, 2);
  Serial.print(",");
  Serial.println(filteredGyroX, 2); // Corrigido para enviar a velocidade angular filtrada no eixo X
}

void readMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  rawAccX = Wire.read() << 8 | Wire.read();
  rawAccY = Wire.read() << 8 | Wire.read();
  rawAccZ = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  rawGyroX = Wire.read() << 8 | Wire.read();
  rawGyroY = Wire.read() << 8 | Wire.read();
  rawGyroZ = Wire.read() << 8 | Wire.read();
}

void calibrateSensors() {
  long sumGyroX = 0;
  float sumAngle = 0;

  for (int i = 0; i < 500; i++) {
    readMPU6050();
    sumGyroX += rawGyroX;
    sumAngle += atan2(rawAccY, rawAccZ) * 180.0 / M_PI;
    delay(2);
  }
  gyroOffsetX = sumGyroX / 500.0;
  zeroOffset = sumAngle / 500.0;
  pitchAngle = 0.0;
}

void driveMotors(float output) {
  if (abs(output) < 0.3) {
    stopMotors();
    return;
  }

  float absOutput = abs(output);
  int pwm = (int)(minPWM + absOutput);
  pwm = constrain(pwm, 0, 255);

  if (output > 0) {
    // FRENTE
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else if (output < 0) {
    // TRÁS
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void printInstructions() {
  Serial.println(F("--- PID AMORTECIDO (BASE P25) ---"));
  Serial.println(F("Segure na vertical nos 2 primeiros segundos ao ligar."));
  Serial.println(F("Comandos: p (Kp), i (Ki), d (Kd), s (Setpoint), m (minPWM)"));
  Serial.println(F("---------------------------------"));
}