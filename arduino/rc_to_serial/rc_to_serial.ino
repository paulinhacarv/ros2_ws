#include <Arduino.h>

/*
 * rc_to_serial.ino
 *
 * Lê 5 canais de um receptor RC (PWM 1000–2000 µs) e envia os dados
 * formatados por serial para a Jetson a 20 Hz.
 *
 * Conexões sugeridas:
 *   Pino 2  ← CH1 do receptor (analógico: deslocamento longitudinal)
 *   Pino 3  ← CH2 do receptor (analógico: giro)
 *   Pino 4  ← CH3 do receptor (switch de ativação / segurança)
 *   Pino 5  ← CH4 do receptor (switch 2 posições: manual vs autônomo)
 *   Pino 6  ← CH5 do receptor (switch 3 posições: sub-modo autônomo)
 *   GND     ← GND do receptor e da Jetson
 *   TX (1)  → RX da Jetson  (serial compartilhada ou usar SoftwareSerial)
 *
 * Lógica de decodificação de modo (2 switches combinados):
 *
 *   SW_AUTO (2 pos) | SW_SELECT (3 pos) | Modo
 *   ────────────────┼───────────────────┼──────────────────
 *   LOW  (~1000 µs) | qualquer          | 0 = radio_control
 *   HIGH (~2000 µs) | LOW  (~1000 µs)   | 1 = follower
 *   HIGH (~2000 µs) | MID  (~1500 µs)   | 2 = autonomous
 *   HIGH (~2000 µs) | HIGH (~2000 µs)   | 3 = return_base
 *
 * Protocolo de saída — uma linha por frame:
 *   $RC,<linear_x>,<angular_z>,<mode>,<enabled>
 *
 *   linear_x  : float -1.000 .. 1.000  (longitudinal; positivo = frente)
 *   angular_z : float -1.000 .. 1.000  (giro; positivo = esquerda, conv. ROS)
 *   mode      : 0 = radio_control | 1 = follower | 2 = autonomous | 3 = return_base
 *   enabled   : 0 = travado | 1 = liberado
 *
 * Quando travado (enabled = 0) linear_x e angular_z são zerados
 * antes do envio como camada extra de segurança.
 */

// ── Pinos dos canais RC ──────────────────────────────────────────────
const int PIN_CH_LINEAR    = 2;   // CH1 – stick longitudinal
const int PIN_CH_ANGULAR   = 3;   // CH2 – stick de giro
const int PIN_CH_ENABLE    = 4;   // CH3 – switch de ativação (segurança)
const int PIN_CH_SW_AUTO   = 5;   // CH4 – switch 2 pos: manual (LOW) / autônomo (HIGH)
const int PIN_CH_SW_SELECT = 6;   // CH5 – switch 3 pos: seleciona sub-modo autônomo

// ── Limites PWM padrão RC (µs) ──────────────────────────────────────
const int PWM_MIN  = 1000;
const int PWM_MAX  = 2000;
const int PWM_MID  = 1500;

// Zona morta ao redor do centro dos sticks para evitar drift
const int PWM_DEAD = 50;

// ── Modos de operação ───────────────────────────────────────────────
const int MODE_RADIO_CONTROL = 0;
const int MODE_FOLLOWER      = 1;
const int MODE_AUTONOMOUS    = 2;
const int MODE_RETURN_BASE   = 3;

// ── Taxa de envio serial ─────────────────────────────────────────────
const unsigned long SEND_INTERVAL_MS = 50;  // 50 ms → 20 Hz
unsigned long lastSendTime = 0;

// ────────────────────────────────────────────────────────────────────
// Lê um canal PWM. Retorna `fallback` se não houver sinal (timeout).
// timeout de 25 ms cobre um período RC completo (20 ms) com folga.
// ────────────────────────────────────────────────────────────────────
int readChannel(int pin, int fallback) {
  int val = pulseIn(pin, HIGH, 25000);
  return (val == 0) ? fallback : val;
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
// Combina dois switches para determinar o modo de operação.
//
// swAuto (2 posições):
//   LOW  → modo manual (radio_control), ignora swSelect
//   HIGH → modo autônomo, usa swSelect para definir qual
//
// swSelect (3 posições):
//   LOW  (~1000) → follower
//   MID  (~1500) → autonomous
//   HIGH (~2000) → return_base
// ────────────────────────────────────────────────────────────────────
int decodeMode(int swAuto, int swSelect) {
  if (swAuto < PWM_MID) return MODE_RADIO_CONTROL;  // switch manual = LOW
  if (swSelect < 1250)  return MODE_FOLLOWER;
  if (swSelect < 1750)  return MODE_AUTONOMOUS;
  return MODE_RETURN_BASE;
}

// ────────────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  pinMode(PIN_CH_LINEAR,    INPUT);
  pinMode(PIN_CH_ANGULAR,   INPUT);
  pinMode(PIN_CH_ENABLE,    INPUT);
  pinMode(PIN_CH_SW_AUTO,   INPUT);
  pinMode(PIN_CH_SW_SELECT, INPUT);
}

void loop() {
  // Leitura dos canais. Fallback seguro: sticks no centro, trava ativa, manual
  int pwmLinear   = readChannel(PIN_CH_LINEAR,    PWM_MID);
  int pwmAngular  = readChannel(PIN_CH_ANGULAR,   PWM_MID);
  int pwmEnable   = readChannel(PIN_CH_ENABLE,    PWM_MIN);  // MIN = travado
  int pwmSwAuto   = readChannel(PIN_CH_SW_AUTO,   PWM_MIN);  // MIN = manual
  int pwmSwSelect = readChannel(PIN_CH_SW_SELECT, PWM_MIN);  // MIN = follower

  // Decodificação dos valores
  float linear_x  = pwmToFloat(pwmLinear);
  float angular_z = pwmToFloat(pwmAngular, true);  // invert: stick dir → +z ROS
  bool  enabled   = (pwmEnable > PWM_MID);
  int   mode      = decodeMode(pwmSwAuto, pwmSwSelect);

  // Segurança: zera velocidades enquanto travado, independente do stick
  if (!enabled) {
    linear_x  = 0.0f;
    angular_z = 0.0f;
  }

  // Envio serial no intervalo definido: $RC,linear,angular,mode,enabled
  unsigned long now = millis();
  if (now - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = now;
    Serial.print("$RC,");
    Serial.print(linear_x,  3);
    Serial.print(",");
    Serial.print(angular_z, 3);
    Serial.print(",");
    Serial.print(mode);
    Serial.print(",");
    Serial.println(enabled ? 1 : 0);
  }
}
