#ifndef MOTION_PRIMITIVES_H
#define MOTION_PRIMITIVES_H

#include <Arduino.h>
#include "RobotConfig.h"
#include "RobotHardware.h"
#include "WheelPID.h"

// Resultado de una primitiva de movimiento en rejilla
enum MoveResult : uint8_t {
  MOVE_OK      = 0,
  MOVE_BLOCKED = 1,
  MOVE_STALLED = 2
};

// ============================================================================
// Primitivas de movimiento por ticks (avance, retroceso y giros de 90 grados)
// ============================================================================
namespace MotionPrimitives {

static WheelPID pidLeft;
static WheelPID pidRight;

constexpr uint16_t LOOP_PERIOD_MS   = 25;   // Lazo de control a 40 Hz
constexpr uint16_t STALL_TIMEOUT_MS = 1100; // Tiempo sin ticks antes de declarar atasco
constexpr uint8_t  BREAKAWAY_PWM    = 90;   // Piso inicial para romper friccion estatica

// Perfil trapezoidal de velocidad en funcion de los ticks recorridos y restantes
inline float computeTrapezoidSpeed(uint32_t ticksDone, uint32_t ticksTarget, float maxSpeed) {
  if (ticksTarget == 0) return 0.0f;
  float minSpeed = maxSpeed * 0.55f;
  if (minSpeed < 7.0f) minSpeed = 7.0f;
  if (minSpeed > maxSpeed) minSpeed = maxSpeed;

  uint32_t accelTicks = ticksTarget / 5;
  if (accelTicks < 4) accelTicks = 4;
  if (accelTicks > 12) accelTicks = 12;

  uint32_t rem = (ticksTarget > ticksDone) ? (ticksTarget - ticksDone) : 0;
  float sp = maxSpeed;
  if (ticksDone < accelTicks) {
    float frac = static_cast<float>(ticksDone) / static_cast<float>(accelTicks);
    sp = minSpeed + frac * (maxSpeed - minSpeed);
  }
  if (rem < accelTicks) {
    float frac = static_cast<float>(rem) / static_cast<float>(accelTicks);
    float decelSp = minSpeed + frac * (maxSpeed - minSpeed);
    if (decelSp < sp) sp = decelSp;
  }
  return sp;
}

// Nucleo generico de movimiento con PID independiente por rueda + sincronizacion
// simetrica de ticks + guardia de atasco + freno activo.
inline MoveResult runTicksMove(int8_t dirL, int8_t dirR,
                               uint16_t targetTicksL, uint16_t targetTicksR,
                               float maxSpeedCmS, const CalibConfig &cfg,
                               bool checkSafety) {
  RobotHardware::resetMoveTicks();
  pidLeft.reset();
  pidRight.reset();
  pidLeft.loadGains(cfg, false);
  pidRight.loadGains(cfg, true);

  uint32_t startMs    = millis();
  uint32_t lastLoopMs = startMs;
  uint32_t lastTickMs = startMs;
  uint32_t prevSumTicks = 0;
  uint16_t loopCount  = 0;

  while (true) {
    uint32_t nowMs = millis();
    if (nowMs - lastLoopMs < LOOP_PERIOD_MS) {
      continue;
    }
    float dtSec = static_cast<float>(nowMs - lastLoopMs) / 1000.0f;
    lastLoopMs = nowMs;
    loopCount++;

    uint32_t tL = RobotHardware::getAbsTicksL();
    uint32_t tR = RobotHardware::getAbsTicksR();

    if (tL >= targetTicksL && tR >= targetTicksR) {
      break;
    }

    // Deteccion de atasco: si ninguna rueda suma ticks en STALL_TIMEOUT_MS
    uint32_t sumTicks = tL + tR;
    if (sumTicks > prevSumTicks) {
      prevSumTicks = sumTicks;
      lastTickMs = nowMs;
    } else if (nowMs - lastTickMs > STALL_TIMEOUT_MS) {
      RobotHardware::stopMotors();
      return MOVE_STALLED;
    }

    // Seguridad en avance: lectura alternada rapida cada 3 ciclos (~75 ms)
    if (checkSafety && dirL > 0 && dirR > 0 && (loopCount % 3 == 0)) {
      uint8_t side = ((loopCount / 3) % 2 == 0) ? 0 : 1;
      float d = RobotHardware::readUltrasonicOnceCm(side, 4000);
      if (d < cfg.safetyStopCm) {
        RobotHardware::brakeMotors(45);
        uint16_t avgDone = static_cast<uint16_t>((tL + tR) / 2);
        // Retroceder los mismos ticks recorridos para quedar centrado en celda previa
        if (avgDone > 2) {
          runTicksMove(-1, -1, avgDone, avgDone, cfg.revSpeedCmS, cfg, false);
        }
        return MOVE_BLOCKED;
      }
    }

    uint32_t avgDone = (tL + tR) / 2;
    uint32_t avgTarget = (static_cast<uint32_t>(targetTicksL) + targetTicksR) / 2;
    float baseSp = computeTrapezoidSpeed(avgDone, avgTarget, maxSpeedCmS);

    // Sincronizacion simetrica sobre diferencia de ticks (corrige desvio en recta/giro)
    int32_t diff = static_cast<int32_t>(tL) - static_cast<int32_t>(tR);
    float corr = cfg.kSync * static_cast<float>(diff);
    if (corr > 5.0f)  corr = 5.0f;
    if (corr < -5.0f) corr = -5.0f;

    // Cada rueda se detiene exactamente al alcanzar su meta individual de ticks
    float spL = (tL < targetTicksL) ? (baseSp - corr) : 0.0f;
    float spR = (tR < targetTicksR) ? (baseSp + corr) : 0.0f;
    if (tL < targetTicksL && spL < 5.0f) spL = 5.0f;
    if (tR < targetTicksR && spR < 5.0f) spR = 5.0f;

    float measL = RobotHardware::getSpeedCmPerSecL();
    float measR = RobotHardware::getSpeedCmPerSecR();

    uint8_t pwmL = (tL < targetTicksL) ? pidLeft.compute(spL, measL, dtSec) : 0;
    uint8_t pwmR = (tR < targetTicksR) ? pidRight.compute(spR, measR, dtSec) : 0;

    // Impulso inicial para romper friccion estatica en el primer tick (0 -> 1)
    if (tL == 0 && targetTicksL > 0 && pwmL > 0 && pwmL < BREAKAWAY_PWM) pwmL = BREAKAWAY_PWM;
    if (tR == 0 && targetTicksR > 0 && pwmR > 0 && pwmR < BREAKAWAY_PWM) pwmR = BREAKAWAY_PWM;

    RobotHardware::setMotorRaw(0, static_cast<int16_t>(dirL) * static_cast<int16_t>(pwmL));
    RobotHardware::setMotorRaw(1, static_cast<int16_t>(dirR) * static_cast<int16_t>(pwmR));
  }

  RobotHardware::brakeMotors(50);
  return MOVE_OK;
}

// Avanza una celda hacia adelante con proteccion de seguridad opcional
inline MoveResult moveForwardCell(const CalibConfig &cfg, bool checkSafety = true) {
  return runTicksMove(1, 1, cfg.ticksPerCellFwd, cfg.ticksPerCellFwd,
                      cfg.cruiseSpeedCmS, cfg, checkSafety);
}

// Retrocede una celda (sin paro frontal ultrasonico)
inline MoveResult moveBackwardCell(const CalibConfig &cfg) {
  return runTicksMove(-1, -1, cfg.ticksPerCellRev, cfg.ticksPerCellRev,
                      cfg.revSpeedCmS, cfg, false);
}

// Gira 90 grados en sitio hacia la izquierda (sentido antihorario)
inline MoveResult turnLeft90(const CalibConfig &cfg) {
  return runTicksMove(-1, 1, cfg.ticksTurnLeft90, cfg.ticksTurnLeft90,
                      cfg.turnSpeedCmS, cfg, false);
}

// Gira 90 grados en sitio hacia la derecha (sentido horario)
inline MoveResult turnRight90(const CalibConfig &cfg) {
  return runTicksMove(1, -1, cfg.ticksTurnRight90, cfg.ticksTurnRight90,
                      cfg.turnSpeedCmS, cfg, false);
}

// Orienta el robot desde curDir hacia targetDir usando el minimo numero de giros.
// Convenciones de orientacion: 0=N(+Y), 1=E(+X), 2=S(-Y), 3=O(-X).
inline MoveResult turnToDir(uint8_t &curDir, uint8_t targetDir, const CalibConfig &cfg) {
  uint8_t delta = (targetDir + 4 - curDir) & 0x03;
  MoveResult res = MOVE_OK;
  if (delta == 1) {
    res = turnRight90(cfg);
    if (res == MOVE_OK) curDir = targetDir;
  } else if (delta == 3) {
    res = turnLeft90(cfg);
    if (res == MOVE_OK) curDir = targetDir;
  } else if (delta == 2) {
    res = turnRight90(cfg);
    if (res != MOVE_OK) return res;
    delay(80);
    res = turnRight90(cfg);
    if (res == MOVE_OK) curDir = targetDir;
  }
  return res;
}

} // namespace MotionPrimitives

#endif // MOTION_PRIMITIVES_H
