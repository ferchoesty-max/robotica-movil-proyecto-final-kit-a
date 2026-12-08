#ifndef ROBOT_HARDWARE_H
#define ROBOT_HARDWARE_H

#include <Arduino.h>
#include "RobotConfig.h"

// ============================================================================
// Capa de abstraccion de hardware para Kit A (LaVIRIA - UGTO)
// Incluye control del puente H L298N, interrupciones de encoders,
// calculo de velocidad con filtro EMA y lectura alternada de HC-SR04.
// ============================================================================
namespace RobotHardware {

// Antirrebote por software en ISR para encoders opticos (us) y tiempo maximo sin flanco
constexpr uint32_t ENC_DEBOUNCE_US   = 2500UL;
constexpr uint32_t SPEED_TIMEOUT_US  = 250000UL;
constexpr uint8_t  SLOTS_PER_REV     = 20;

// Estado interno volatil compartido con las rutinas de interrupcion (ISRs)
static volatile int32_t  g_posTicksL   = 0;
static volatile int32_t  g_posTicksR   = 0;
static volatile uint32_t g_absTicksL   = 0;
static volatile uint32_t g_absTicksR   = 0;
static volatile int8_t   g_dirL        = 1;
static volatile int8_t   g_dirR        = 1;

static volatile uint32_t g_lastEdgeUsL = 0;
static volatile uint32_t g_prevEdgeUsL = 0;
static volatile uint32_t g_fullSlotUsL = 0;

static volatile uint32_t g_lastEdgeUsR = 0;
static volatile uint32_t g_prevEdgeUsR = 0;
static volatile uint32_t g_fullSlotUsR = 0;

static CalibConfig *g_cfgPtr = nullptr;
static float g_emaSpeedL = 0.0f;
static float g_emaSpeedR = 0.0f;

// ISR Encoder Izquierdo (D2 / INT0): cuenta ticks y mide periodo de ranura
inline void isrEncoderL() {
  uint32_t now = micros();
  uint32_t dt = now - g_lastEdgeUsL;
  if (dt < ENC_DEBOUNCE_US) return; // Descarta rebotes electricos menores a 2.5 ms

  g_absTicksL++;
  g_posTicksL += g_dirL;

  if (g_cfgPtr && g_cfgPtr->useChangeEdges) {
    // En modo CHANGE, medir entre flancos de igual polaridad (prevEdge -> now)
    // elimina la asimetria entre el ancho de la ranura y el brazo del disco.
    if (g_prevEdgeUsL != 0) {
      g_fullSlotUsL = now - g_prevEdgeUsL;
    }
    g_prevEdgeUsL = g_lastEdgeUsL;
  } else {
    if (g_lastEdgeUsL != 0) {
      g_fullSlotUsL = dt;
    }
  }
  g_lastEdgeUsL = now;
}

// ISR Encoder Derecho (D3 / INT1): cuenta ticks y mide periodo de ranura
inline void isrEncoderR() {
  uint32_t now = micros();
  uint32_t dt = now - g_lastEdgeUsR;
  if (dt < ENC_DEBOUNCE_US) return; // Descarta rebotes electricos menores a 2.5 ms

  g_absTicksR++;
  g_posTicksR += g_dirR;

  if (g_cfgPtr && g_cfgPtr->useChangeEdges) {
    // Mide una ranura completa (subida-subida o bajada-bajada) para evitar jitter
    if (g_prevEdgeUsR != 0) {
      g_fullSlotUsR = now - g_prevEdgeUsR;
    }
    g_prevEdgeUsR = g_lastEdgeUsR;
  } else {
    if (g_lastEdgeUsR != 0) {
      g_fullSlotUsR = dt;
    }
  }
  g_lastEdgeUsR = now;
}

// Configura INT0/INT1 en modo CHANGE (40 flancos/rev) o RISING (20 flancos/rev)
inline void configureEncoderInterrupts() {
  detachInterrupt(digitalPinToInterrupt(RobotPins::ENC_L));
  detachInterrupt(digitalPinToInterrupt(RobotPins::ENC_R));
  int mode = (g_cfgPtr && g_cfgPtr->useChangeEdges) ? CHANGE : RISING;
  attachInterrupt(digitalPinToInterrupt(RobotPins::ENC_L), isrEncoderL, mode);
  attachInterrupt(digitalPinToInterrupt(RobotPins::ENC_R), isrEncoderR, mode);
}

// Apaga ambos canales del puente H L298N (rueda libre)
inline void stopMotors() {
  analogWrite(RobotPins::MOT_L_EN, 0);
  analogWrite(RobotPins::MOT_R_EN, 0);
  digitalWrite(RobotPins::MOT_L_INA, LOW);
  digitalWrite(RobotPins::MOT_L_INB, LOW);
  digitalWrite(RobotPins::MOT_R_INA, LOW);
  digitalWrite(RobotPins::MOT_R_INB, LOW);
}

// Inicializa pines del L298N, encoders, sensores HC-SR04 y jumper de pausa D8
inline void begin(CalibConfig &cfg) {
  g_cfgPtr = &cfg;

  pinMode(RobotPins::MOT_L_EN, OUTPUT);
  pinMode(RobotPins::MOT_L_INA, OUTPUT);
  pinMode(RobotPins::MOT_L_INB, OUTPUT);
  pinMode(RobotPins::MOT_R_EN, OUTPUT);
  pinMode(RobotPins::MOT_R_INA, OUTPUT);
  pinMode(RobotPins::MOT_R_INB, OUTPUT);
  stopMotors();

  pinMode(RobotPins::ENC_L, INPUT_PULLUP);
  pinMode(RobotPins::ENC_R, INPUT_PULLUP);
  configureEncoderInterrupts();

  pinMode(RobotPins::US_L_TRIG, OUTPUT);
  digitalWrite(RobotPins::US_L_TRIG, LOW);
  pinMode(RobotPins::US_L_ECHO, INPUT);

  pinMode(RobotPins::US_R_TRIG, OUTPUT);
  digitalWrite(RobotPins::US_R_TRIG, LOW);
  pinMode(RobotPins::US_R_ECHO, INPUT);

  pinMode(RobotPins::MODE_PIN, INPUT_PULLUP);
}

// Aplica PWM con signo a un motor: side 0=izq (Canal B), 1=der (Canal A), [-255, 255]
inline void setMotorRaw(uint8_t side, int16_t signedPwm) {
  if (signedPwm > 255)  signedPwm = 255;
  if (signedPwm < -255) signedPwm = -255;

  int8_t logicalDir = (signedPwm >= 0) ? 1 : -1;
  uint8_t pwmMag = static_cast<uint8_t>(abs(signedPwm));

  bool inv = false;
  uint8_t pinEn, pinInA, pinInB;

  if (side == 0) {
    pinEn = RobotPins::MOT_L_EN;
    pinInA = RobotPins::MOT_L_INA;
    pinInB = RobotPins::MOT_L_INB;
    inv = (g_cfgPtr && g_cfgPtr->invertLeft != 0);
    if (pwmMag > 0) g_dirL = logicalDir;
  } else {
    pinEn = RobotPins::MOT_R_EN;
    pinInA = RobotPins::MOT_R_INA;
    pinInB = RobotPins::MOT_R_INB;
    inv = (g_cfgPtr && g_cfgPtr->invertRight != 0);
    if (pwmMag > 0) g_dirR = logicalDir;
  }

  if (pwmMag == 0) {
    analogWrite(pinEn, 0);
    digitalWrite(pinInA, LOW);
    digitalWrite(pinInB, LOW);
    return;
  }

  bool forwardPins = (logicalDir > 0);
  if (inv) forwardPins = !forwardPins;

  if (forwardPins) {
    digitalWrite(pinInA, HIGH);
    digitalWrite(pinInB, LOW);
  } else {
    digitalWrite(pinInA, LOW);
    digitalWrite(pinInB, HIGH);
  }
  analogWrite(pinEn, pwmMag);
}

// Freno activo corto (INx=HIGH) para detener inercia al terminar una primitiva
inline void brakeMotors(uint16_t holdMs = 50) {
  digitalWrite(RobotPins::MOT_L_INA, HIGH);
  digitalWrite(RobotPins::MOT_L_INB, HIGH);
  digitalWrite(RobotPins::MOT_R_INA, HIGH);
  digitalWrite(RobotPins::MOT_R_INB, HIGH);
  analogWrite(RobotPins::MOT_L_EN, 255);
  analogWrite(RobotPins::MOT_R_EN, 255);
  if (holdMs > 0) delay(holdMs);
  stopMotors();
}

// Reinicia contadores relativos de la primitiva actual y el estado del filtro EMA
inline void resetMoveTicks() {
  noInterrupts();
  g_absTicksL   = 0;
  g_absTicksR   = 0;
  g_lastEdgeUsL = 0;
  g_prevEdgeUsL = 0;
  g_fullSlotUsL = 0;
  g_lastEdgeUsR = 0;
  g_prevEdgeUsR = 0;
  g_fullSlotUsR = 0;
  interrupts();
  g_emaSpeedL = 0.0f;
  g_emaSpeedR = 0.0f;
}

inline void resetAllPositions() {
  noInterrupts();
  g_posTicksL = 0;
  g_posTicksR = 0;
  interrupts();
  resetMoveTicks();
}

inline uint32_t getAbsTicksL() {
  noInterrupts();
  uint32_t v = g_absTicksL;
  interrupts();
  return v;
}

inline uint32_t getAbsTicksR() {
  noInterrupts();
  uint32_t v = g_absTicksR;
  interrupts();
  return v;
}

inline int32_t getPosTicksL() {
  noInterrupts();
  int32_t v = g_posTicksL;
  interrupts();
  return v;
}

inline int32_t getPosTicksR() {
  noInterrupts();
  int32_t v = g_posTicksR;
  interrupts();
  return v;
}

inline uint32_t getLastSlotUsL() {
  noInterrupts();
  uint32_t v = g_fullSlotUsL;
  interrupts();
  return v;
}

inline uint32_t getLastSlotUsR() {
  noInterrupts();
  uint32_t v = g_fullSlotUsR;
  interrupts();
  return v;
}

// Calcula distancia lineal (cm) correspondiente a una ranura completa del disco
inline float cmPerSlot() {
  float d = (g_cfgPtr) ? g_cfgPtr->wheelDiameterCm : 6.5f;
  return (3.14159265f * d) / static_cast<float>(SLOTS_PER_REV);
}

// Convierte periodo entre ranuras a cm/s y aplica filtro EMA (0.55 muestra nueva)
inline float computeWheelSpeedCmS(uint32_t fullSlotUs, uint32_t lastEdgeUs, float &emaState) {
  uint32_t now = micros();
  uint32_t sinceEdge = now - lastEdgeUs;
  float raw = 0.0f;

  if (lastEdgeUs != 0 && fullSlotUs > 0 && sinceEdge < SPEED_TIMEOUT_US) {
    // Si la rueda esta desacelerando, toma el mayor entre el ultimo periodo y el tiempo transcurrido
    uint32_t effUs = (sinceEdge > fullSlotUs) ? sinceEdge : fullSlotUs;
    raw = (cmPerSlot() * 1000000.0f) / static_cast<float>(effUs);
    if (raw > 80.0f) raw = 80.0f; // Tope anti-espiga ante ruido de conmutacion
  } else {
    // Decaimiento rapido a cero cuando no llegan flancos dentro de SPEED_TIMEOUT_US
    emaState *= 0.4f;
    if (emaState < 0.1f) emaState = 0.0f;
    return emaState;
  }

  emaState = (0.55f * raw) + (0.45f * emaState);
  return emaState;
}

inline float getSpeedCmPerSecL() {
  noInterrupts();
  uint32_t slot = g_fullSlotUsL;
  uint32_t last = g_lastEdgeUsL;
  interrupts();
  return computeWheelSpeedCmS(slot, last, g_emaSpeedL);
}

inline float getSpeedCmPerSecR() {
  noInterrupts();
  uint32_t slot = g_fullSlotUsR;
  uint32_t last = g_lastEdgeUsR;
  interrupts();
  return computeWheelSpeedCmS(slot, last, g_emaSpeedR);
}

// Lectura unica HC-SR04 (side: 0=izq, 1=der). Retorna 999.0f si no hay eco.
inline float readUltrasonicOnceCm(uint8_t side, uint16_t timeoutUs = 25000) {
  uint8_t trigPin = (side == 0) ? RobotPins::US_L_TRIG : RobotPins::US_R_TRIG;
  uint8_t echoPin = (side == 0) ? RobotPins::US_L_ECHO : RobotPins::US_R_ECHO;

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long dur = pulseIn(echoPin, HIGH, timeoutUs);
  if (dur == 0) return 999.0f;
  float cm = static_cast<float>(dur) * 0.0343f * 0.5f;
  if (cm < 2.0f) cm = 2.0f;
  return cm;
}

// Toma N muestras de un HC-SR04 y devuelve la mediana para rechazar ecos falsos
inline float readUltrasonicMedianCm(uint8_t side, uint8_t samples = 5) {
  if (samples > 7) samples = 7;
  if (samples < 1) samples = 1;
  float vals[7];
  for (uint8_t i = 0; i < samples; ++i) {
    if (i > 0) delay(30);
    vals[i] = readUltrasonicOnceCm(side, 25000);
  }
  // Insertion sort pequeno
  for (uint8_t i = 1; i < samples; ++i) {
    float key = vals[i];
    int8_t j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && vals[j] > key) {
      vals[j + 1] = vals[j];
      --j;
    }
    vals[j + 1] = key;
  }
  return vals[samples / 2];
}

// Disparo alternado L -> pausa -> R para evitar diafonia acustica
inline void readBothUltrasonics(float &dL, float &dR, uint8_t samples = 5) {
  if (samples > 7) samples = 7;
  if (samples < 1) samples = 1;
  float vL[7], vR[7];
  for (uint8_t i = 0; i < samples; ++i) {
    vL[i] = readUltrasonicOnceCm(0, 25000);
    delay(25);
    vR[i] = readUltrasonicOnceCm(1, 25000);
    if (i + 1 < samples) delay(25);
  }
  for (uint8_t i = 1; i < samples; ++i) {
    float kL = vL[i], kR = vR[i];
    int8_t j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && vL[j] > kL) { vL[j + 1] = vL[j]; --j; }
    vL[j + 1] = kL;
    j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && vR[j] > kR) { vR[j + 1] = vR[j]; --j; }
    vR[j + 1] = kR;
  }
  dL = vL[samples / 2];
  dR = vR[samples / 2];
}

// Evalua si hay obstaculo frontal: ambos sensores bajo obsBothCm o uno bajo obsSingleCm
inline bool isFrontBlocked(float dL, float dR, const CalibConfig &cfg) {
  if (dL < cfg.obsBothCm && dR < cfg.obsBothCm) return true;
  if (dL < cfg.obsSingleCm || dR < cfg.obsSingleCm) return true;
  return false;
}

// Lee el jumper fisico D8 (LOW = pausa de emergencia / modo consola PC)
inline bool isForcePcModePin() {
  return digitalRead(RobotPins::MODE_PIN) == LOW;
}

} // namespace RobotHardware

#endif // ROBOT_HARDWARE_H
