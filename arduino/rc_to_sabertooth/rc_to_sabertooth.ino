#include <Arduino.h>
#include <SoftwareSerial.h>

/*
 * rc_to_sabertooth.ino
 *
 * Lê 3 canais de um receptor RC (PWM 1000–2000 µs) e envia comandos
 * diretamente para a placa Sabertooth via protocolo Packetized Serial,
 * sem passar pela Jetson/ROS2. Serve como controle direto/failsafe.
 *
 * Conexões sugeridas:
 *   Pino 2  ← CH1 do receptor (analógico: deslocamento longitudinal)
 *   Pino 3  ← CH2 do receptor (analógico: giro)
 *   Pino 4  ← CH3 do receptor (switch de ativação / segurança)
 *   Pino 8  → S1 do Sabertooth (TX da SoftwareSerial)
 *   Pino 9  ← não usado (RX da SoftwareSerial; Sabertooth não responde)
 *   GND     ← GND do receptor e do Sabertooth
 *
 * A comunicação com o Sabertooth usa SoftwareSerial em pinos dedicados
 * (em vez da Serial de hardware nos pinos 0/1), deixando a porta USB
 * livre para upload/debug sem interferir no link com o Sabertooth.
 *
 * Protocolo e matemática replicam exatamente sabertooth_node.py
 * (src/sabertooth_controller/sabertooth_controller/sabertooth_node.py):
 *   pacote = [address, command, value, checksum]
 *   checksum = (address + command + value) & 0x7F
 *   command 0/1 = motor esquerdo frente/ré, 5/4 = motor direito frente/ré
 *
 * Quando travado (enabled = false) linear_x e angular_z são zerados
 * antes do envio como camada extra de segurança, e os pacotes de
 * velocidade zero continuam sendo enviados a cada frame.
 *
 * Debug: a cada frame enviado, imprime no Monitor Serial (USB, 115200
 * baud) os valores lidos, os comandos enviados ao Sabertooth e o
 * comportamento esperado do robô, para facilitar testes de bancada.
 */

// ── Pinos dos canais RC ──────────────────────────────────────────────
const int PIN_CH_LINEAR  = 3;   // CH2 – stick longitudinal
const int PIN_CH_ANGULAR = 2;   // CH1 – stick de giro
const int PIN_CH_ENABLE  = 4;   // CH3 – switch de ativação (segurança)

// ── Pinos da SoftwareSerial para o Sabertooth ────────────────────────
const int PIN_SABERTOOTH_RX = 9;   // não usado (Sabertooth não responde)
const int PIN_SABERTOOTH_TX = 8;   // → S1 do Sabertooth
SoftwareSerial sabertoothSerial(PIN_SABERTOOTH_RX, PIN_SABERTOOTH_TX);

// ── Limites PWM padrão RC (µs) ──────────────────────────────────────
const int PWM_MIN  = 1000;
const int PWM_MAX  = 2000;
const int PWM_MID  = 1500;

// Zona morta ao redor do centro dos sticks para evitar drift
const int PWM_DEAD = 50;

// ── Parâmetros do Sabertooth (mesmos valores de sabertooth_node.py) ──
const int SABERTOOTH_ADDRESS = 128;
const float WHEEL_BASE       = 0.55;  // distância entre lados da base (m)
const int MAX_SPEED_CMD      = 100;   // valor máximo para Sabertooth (0-127)
const float TURN_FACTOR      = 2.0;   // reduz rotação para evitar derrapagem

// ── Taxa de envio serial ─────────────────────────────────────────────
const unsigned long SEND_INTERVAL_MS = 50;  // 50 ms → 20 Hz
unsigned long lastSendTime = 0;

// ────────────────────────────────────────────────────────────────────
// Lê um canal PWM. Retorna `fallback` se não houver sinal (timeout).
// timeout de 25 ms cobre um período RC completo (20 ms) com folga.
// ────────────────────────────────────────────────────────────────────
int readChannel(int pin, int fallback, int *rawOut = nullptr) {
  int val = pulseIn(pin, HIGH, 25000);
  if (rawOut != nullptr) *rawOut = val;  // 0 = nenhum pulso detectado (timeout)
  return (val == 0) ? fallback : val;
}

// ────────────────────────────────────────────────────────────────────
// Leitura de CH1 (linear) e CH2 (angular) por interrupção de borda.
//
// pulseIn() bloqueia o programa esperando a borda de subida e depois a
// de descida em UM único pino. Enquanto o Arduino está bloqueado
// esperando o pulso de um canal, o pulso do outro canal pode chegar e
// passar despercebido — por isso os dois juntos não liam corretamente,
// embora cada um sozinho funcionasse. Medindo a largura do pulso via
// interrupção (registrando micros() a cada mudança de nível) os dois
// canais são capturados de forma independente, sem bloquear a CPU e
// sem perder pulsos um do outro.
// ────────────────────────────────────────────────────────────────────
volatile unsigned long linearRiseMicros    = 0;
volatile int           linearPulseWidth    = 0;
volatile unsigned long linearLastEdgeMicros = 0;

volatile unsigned long angularRiseMicros    = 0;
volatile int           angularPulseWidth    = 0;
volatile unsigned long angularLastEdgeMicros = 0;

void isrLinear() {
  unsigned long now = micros();
  if (digitalRead(PIN_CH_LINEAR) == HIGH) {
    linearRiseMicros = now;
  } else {
    linearPulseWidth = (int)(now - linearRiseMicros);
    linearLastEdgeMicros = now;
  }
}

void isrAngular() {
  unsigned long now = micros();
  if (digitalRead(PIN_CH_ANGULAR) == HIGH) {
    angularRiseMicros = now;
  } else {
    angularPulseWidth = (int)(now - angularRiseMicros);
    angularLastEdgeMicros = now;
  }
}

// Lê o último valor medido pela ISR. `fallback` se não houve borda nova
// dentro do timeout (sinal perdido/receptor desconectado). A leitura das
// variáveis volatile é protegida com noInterrupts()/interrupts() porque
// no AVR um `int` (16 bits) não é lido de forma atômica.
int readChannelISR(volatile int &pulseWidth, volatile unsigned long &lastEdge,
                    int fallback, int *rawOut = nullptr) {
  noInterrupts();
  int width = pulseWidth;
  unsigned long lastEdgeCopy = lastEdge;
  interrupts();

  bool signalOk = (micros() - lastEdgeCopy) <= 25000UL;
  if (rawOut != nullptr) *rawOut = signalOk ? width : 0;
  return signalOk ? width : fallback;
}

// ────────────────────────────────────────────────────────────────────
// Converte largura de pulso para float normalizado -1.0 .. 1.0.
// Aplica zona morta central para eliminar ruído nos sticks em repouso.
// `invert`: inverte o sinal quando a convenção do transmissor é oposta.
// ────────────────────────────────────────────────────────────────────
float pwmToFloat(int pwm, bool invert = false) {
  int deviation = pwm - PWM_MID;
  if (abs(deviation) < PWM_DEAD) return 0.0f;
  float val = constrain(
    (float)deviation / (float)(PWM_MAX - PWM_MID),
    -1.0f, 1.0f
  );
  return invert ? -val : val;
}

// ────────────────────────────────────────────────────────────────────
// Monta e envia um pacote Packetized Serial para o Sabertooth.
// Mesma lógica de send_packet() em sabertooth_node.py.
// ────────────────────────────────────────────────────────────────────
void sendPacket(int address, int command, int value) {
  int checksum = (address + command + value) & 0x7F;
  sabertoothSerial.write((byte)address);
  sabertoothSerial.write((byte)command);
  sabertoothSerial.write((byte)value);
  sabertoothSerial.write((byte)checksum);
}

// ────────────────────────────────────────────────────────────────────
// Descreve o comportamento esperado do robô a partir dos valores já
// tratados (após zerar por segurança quando travado), para conferência
// durante testes de bancada.
// ────────────────────────────────────────────────────────────────────
String expectedBehavior(bool enabled, float linear_x, float angular_z) {
  if (!enabled) return "TRAVADO (motores parados)";

  String desc = "";
  if (linear_x > 0.05)       desc += "FRENTE ";
  else if (linear_x < -0.05) desc += "RE ";

  if (angular_z > 0.05)       desc += "GIRO ESQUERDA ";
  else if (angular_z < -0.05) desc += "GIRO DIREITA ";

  if (desc == "") desc = "PARADO";
  return desc;
}

// ────────────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);          // Monitor Serial (USB) para debug
  sabertoothSerial.begin(9600);  // mesmo baud usado por sabertooth_node.py
  pinMode(PIN_CH_LINEAR,  INPUT);
  pinMode(PIN_CH_ANGULAR, INPUT);
  pinMode(PIN_CH_ENABLE,  INPUT);

  // CH1/CH2 via interrupção (pinos 2 e 3 = INT0/INT1 no Uno/Nano) para
  // ler os dois canais em paralelo sem o bloqueio do pulseIn().
  attachInterrupt(digitalPinToInterrupt(PIN_CH_LINEAR),  isrLinear,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_CH_ANGULAR), isrAngular, CHANGE);
}

void loop() {
  // Leitura dos canais. Fallback seguro: sticks no centro, trava ativa.
  // *Raw = valor bruto do pulseIn (0 = nenhum pulso PWM detectado no pino,
  // ou seja, receptor/fiação daquele canal com problema).
  int pwmLinearRaw, pwmAngularRaw, pwmEnableRaw;
  int pwmLinear  = readChannelISR(linearPulseWidth,  linearLastEdgeMicros,  PWM_MID, &pwmLinearRaw);
  int pwmAngular = readChannelISR(angularPulseWidth, angularLastEdgeMicros, PWM_MID, &pwmAngularRaw);
  int pwmEnable  = readChannel(PIN_CH_ENABLE, PWM_MIN, &pwmEnableRaw);  // MIN = travado

  // Decodificação dos valores
  float linear_x  = pwmToFloat(pwmLinear);
  float angular_z = pwmToFloat(pwmAngular, true);  // invert: stick dir → +z ROS
  bool  enabled    = (pwmEnable > PWM_MID);

  enabled = true; // Alterar para contar com a chave de segurança

  // Segurança: zera velocidades enquanto travado, independente do stick
  if (!enabled) {
    linear_x  = 0.0f;
    angular_z = 0.0f;
  }

  // Envio no intervalo definido: converte Twist → comandos diferenciais
  // e envia pacotes Sabertooth, replicando listener_callback() de
  // sabertooth_node.py.
  unsigned long now = millis();
  if (now - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = now;

    float angular_speed = -angular_z;

    float vLeft  = linear_x - (angular_speed * TURN_FACTOR * WHEEL_BASE / 2.0);
    float vRight = linear_x + (angular_speed * TURN_FACTOR * WHEEL_BASE / 2.0);

    int leftCmd  = (int)constrain(vLeft  * MAX_SPEED_CMD, -MAX_SPEED_CMD, MAX_SPEED_CMD);
    int rightCmd = (int)constrain(vRight * MAX_SPEED_CMD, -MAX_SPEED_CMD, MAX_SPEED_CMD);

    if (leftCmd >= 0) {
      sendPacket(SABERTOOTH_ADDRESS, 0, leftCmd);
    } else {
      sendPacket(SABERTOOTH_ADDRESS, 1, abs(leftCmd));
    }

    if (rightCmd >= 0) {
      sendPacket(SABERTOOTH_ADDRESS, 5, rightCmd);
    } else {
      sendPacket(SABERTOOTH_ADDRESS, 4, abs(rightCmd));
    }

    // Print de debug: sinal recebido, comandos enviados e comportamento esperado
    Serial.print("CH1raw=");
    Serial.print(pwmLinearRaw);
    Serial.print(" CH2raw=");
    Serial.print(pwmAngularRaw);
    Serial.print(" CH3raw=");
    Serial.print(pwmEnableRaw);
    Serial.print(" (raw=0 => sem pulso PWM detectado nesse pino) | RC lin=");
    Serial.print(linear_x, 2);
    Serial.print(" ang=");
    Serial.print(angular_z, 2);
    Serial.print(enabled ? " ATIVO" : " TRAVADO");
    Serial.print(" | Sabertooth L=");
    Serial.print(leftCmd);
    Serial.print(" R=");
    Serial.print(rightCmd);
    Serial.print(" | Esperado: ");
    Serial.println(expectedBehavior(enabled, linear_x, angular_z));
  }
}
