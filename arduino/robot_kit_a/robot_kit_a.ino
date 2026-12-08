/*
 * robot_kit_a.ino
 * Firmware unificado para Kit A (LaVIRIA - UGTO):
 *   - Diagnostico de hardware, prueba de motores, sintonizacion PID y EEPROM
 *   - Exploracion autonoma 4-vecinos con mapa de ocupacion en EEPROM
 *   - Planificacion A* y navegacion autonoma por coordenadas (USB + Bluetooth HC-05)
 *
 * Comunicacion dual simultanea:
 *   - USB (CH340):        Serial   @ 115200 8N1
 *   - Bluetooth HC-05:    btSerial @   9600 8N1 (RX=A2 directo desde TXD, TX=A3 via divisor 1k/2k a RXD)
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <SoftwareSerial.h>
#include <avr/pgmspace.h>
#include <stddef.h>
#include <ctype.h>

#include <RobotConfig.h>
#include <RobotHardware.h>
#include <WheelPID.h>
#include <MotionPrimitives.h>
#include <OccupancyMap.h>
#include <PathPlanner.h>
#include "ArenaConfig.h"

#ifndef ARENA_DEFAULT_CM
#define ARENA_DEFAULT_CM 200
#endif

// ============================================================================
// Comunicacion dual (USB Hardware Serial + Bluetooth HC-05 SoftwareSerial)
// ============================================================================
SoftwareSerial btSerial(RobotPins::BT_RX_PIN, RobotPins::BT_TX_PIN);

// Transmite simultaneamente por USB y Bluetooth; util para telemetria entre celdas
// (no usar durante lazos de control a 40 Hz porque SoftwareSerial bloquea interrupciones).
class DualPrint : public Print {
public:
  size_t write(uint8_t b) override {
    Serial.write(b);
    btSerial.write(b);
    return 1;
  }
};

static DualPrint dualOut;

// Estado global de calibracion, mapa de ocupacion, meta y pose del robot
CalibConfig cfg;
OccupancyMap occMap;
GoalStorage goalStore;

uint8_t curX = START_X;
uint8_t curY = START_Y;
uint8_t curDir = START_DIR;
uint16_t arenaMaxCm = ARENA_DEFAULT_CM; // 100/200/300 segun 01_compilar_y_subir_todo.bat

// Banderas y temporizadores para streaming periodico de sensores (STREAM_SENS)
bool streamUsb = false;
bool streamBt = false;
uint32_t lastUsbStreamMs = 0;
uint32_t lastBtStreamMs = 0;

// Buffers de linea independiente para comandos recibidos por USB y por Bluetooth
char usbBuf[64];
uint8_t usbLen = 0;
char btBuf[64];
uint8_t btLen = 0;

// ============================================================================
// Tabla PROGMEM de parametros de CalibConfig (ahorra RAM y evita codigo duplicado)
// ============================================================================
enum CfgType : uint8_t { CFG_U8 = 0, CFG_U16 = 1, CFG_F2 = 2, CFG_F3 = 3, CFG_F4 = 4 };
struct CfgEntry {
  const char *nameP;
  uint8_t offset;
  CfgType type;
};

static const char CK_00[] PROGMEM = "wheelDiameterCm";
static const char CK_01[] PROGMEM = "trackWidthCm";
static const char CK_02[] PROGMEM = "cellSizeCm";
static const char CK_03[] PROGMEM = "useChangeEdges";
static const char CK_04[] PROGMEM = "ticksPerCellFwd";
static const char CK_05[] PROGMEM = "ticksPerCellRev";
static const char CK_06[] PROGMEM = "ticksTurnLeft90";
static const char CK_07[] PROGMEM = "ticksTurnRight90";
static const char CK_08[] PROGMEM = "invertLeft";
static const char CK_09[] PROGMEM = "invertRight";
static const char CK_10[] PROGMEM = "kpL";
static const char CK_11[] PROGMEM = "kiL";
static const char CK_12[] PROGMEM = "kdL";
static const char CK_13[] PROGMEM = "ffMinL";
static const char CK_14[] PROGMEM = "ffSlopeL";
static const char CK_15[] PROGMEM = "kpR";
static const char CK_16[] PROGMEM = "kiR";
static const char CK_17[] PROGMEM = "kdR";
static const char CK_18[] PROGMEM = "ffMinR";
static const char CK_19[] PROGMEM = "ffSlopeR";
static const char CK_20[] PROGMEM = "kSync";
static const char CK_21[] PROGMEM = "cruiseSpeedCmS";
static const char CK_22[] PROGMEM = "revSpeedCmS";
static const char CK_23[] PROGMEM = "turnSpeedCmS";
static const char CK_24[] PROGMEM = "obsBothCm";
static const char CK_25[] PROGMEM = "obsSingleCm";
static const char CK_26[] PROGMEM = "safetyStopCm";

static const CfgEntry CFG_TABLE[] PROGMEM = {
  { CK_00, offsetof(CalibConfig, wheelDiameterCm),  CFG_F3  },
  { CK_01, offsetof(CalibConfig, trackWidthCm),     CFG_F3  },
  { CK_02, offsetof(CalibConfig, cellSizeCm),       CFG_F2  },
  { CK_03, offsetof(CalibConfig, useChangeEdges),   CFG_U8  },
  { CK_04, offsetof(CalibConfig, ticksPerCellFwd),  CFG_U16 },
  { CK_05, offsetof(CalibConfig, ticksPerCellRev),  CFG_U16 },
  { CK_06, offsetof(CalibConfig, ticksTurnLeft90),  CFG_U16 },
  { CK_07, offsetof(CalibConfig, ticksTurnRight90), CFG_U16 },
  { CK_08, offsetof(CalibConfig, invertLeft),       CFG_U8  },
  { CK_09, offsetof(CalibConfig, invertRight),      CFG_U8  },
  { CK_10, offsetof(CalibConfig, kpL),              CFG_F4  },
  { CK_11, offsetof(CalibConfig, kiL),              CFG_F4  },
  { CK_12, offsetof(CalibConfig, kdL),              CFG_F4  },
  { CK_13, offsetof(CalibConfig, ffMinL),           CFG_F2  },
  { CK_14, offsetof(CalibConfig, ffSlopeL),         CFG_F3  },
  { CK_15, offsetof(CalibConfig, kpR),              CFG_F4  },
  { CK_16, offsetof(CalibConfig, kiR),              CFG_F4  },
  { CK_17, offsetof(CalibConfig, kdR),              CFG_F4  },
  { CK_18, offsetof(CalibConfig, ffMinR),           CFG_F2  },
  { CK_19, offsetof(CalibConfig, ffSlopeR),         CFG_F3  },
  { CK_20, offsetof(CalibConfig, kSync),            CFG_F3  },
  { CK_21, offsetof(CalibConfig, cruiseSpeedCmS),   CFG_F2  },
  { CK_22, offsetof(CalibConfig, revSpeedCmS),      CFG_F2  },
  { CK_23, offsetof(CalibConfig, turnSpeedCmS),     CFG_F2  },
  { CK_24, offsetof(CalibConfig, obsBothCm),        CFG_F2  },
  { CK_25, offsetof(CalibConfig, obsSingleCm),      CFG_F2  },
  { CK_26, offsetof(CalibConfig, safetyStopCm),     CFG_F2  },
};

constexpr uint8_t CFG_TABLE_LEN = sizeof(CFG_TABLE) / sizeof(CFG_TABLE[0]);

// Emite la pose actual (x, y, orientacion) por USB y Bluetooth
void broadcastPose() {
  dualOut.print(F("POSE,"));
  dualOut.print(curX); dualOut.print(',');
  dualOut.print(curY); dualOut.print(',');
  dualOut.println(curDir);
}

// Revisa sin bloquear si el usuario pidio paro por jumper D8 o por comando STOP / '!'
bool checkAbortRequested() {
  if (RobotHardware::isForcePcModePin()) return true;
  if (Serial.available()) {
    char c = static_cast<char>(Serial.peek());
    if (c == 'S' || c == 's' || c == '!') return true;
  }
  if (btSerial.available()) {
    char c = static_cast<char>(btSerial.peek());
    if (c == 'S' || c == 's' || c == '!') return true;
  }
  return false;
}

// Convierte un token de comando a mayusculas in-situ para comparacion insensible
void uppercaseToken(char *s) {
  while (*s) {
    *s = static_cast<char>(toupper(static_cast<unsigned char>(*s)));
    ++s;
  }
}

// Imprime todos los parametros de calibracion desde la tabla PROGMEM (CFG_BEGIN..CFG_END)
__attribute__((noinline)) void printConfig(Stream &out) {
  const uint8_t *base = reinterpret_cast<const uint8_t *>(&cfg);
  out.println(F("CFG_BEGIN"));
  for (uint8_t i = 0; i < CFG_TABLE_LEN; ++i) {
    CfgEntry e;
    memcpy_P(&e, &CFG_TABLE[i], sizeof(CfgEntry));
    out.print(F("CFG,"));
    out.print(reinterpret_cast<const __FlashStringHelper *>(e.nameP));
    out.print(',');
    if (e.type == CFG_U8) {
      out.println(base[e.offset]);
    } else if (e.type == CFG_U16) {
      uint16_t v = 0;
      memcpy(&v, base + e.offset, sizeof(v));
      out.println(v);
    } else {
      float v = 0.0f;
      memcpy(&v, base + e.offset, sizeof(v));
      uint8_t dec = (e.type == CFG_F4) ? 4 : ((e.type == CFG_F3) ? 3 : 2);
      out.println(v, dec);
    }
  }
  out.println(F("CFG_END"));
}

// Actualiza un campo de CalibConfig en RAM buscando su nombre en PROGMEM
__attribute__((noinline)) bool setConfigKey(const char *key, const char *valStr) {
  uint8_t *base = reinterpret_cast<uint8_t *>(&cfg);
  for (uint8_t i = 0; i < CFG_TABLE_LEN; ++i) {
    CfgEntry e;
    memcpy_P(&e, &CFG_TABLE[i], sizeof(CfgEntry));
    if (strcmp_P(key, e.nameP) == 0) {
      if (e.type == CFG_U8) {
        base[e.offset] = (atol(valStr) != 0) ? 1 : 0;
        if (e.offset == offsetof(CalibConfig, useChangeEdges)) {
          RobotHardware::configureEncoderInterrupts();
        }
      } else if (e.type == CFG_U16) {
        uint16_t v = static_cast<uint16_t>(atol(valStr));
        memcpy(base + e.offset, &v, sizeof(v));
      } else {
        float v = static_cast<float>(atof(valStr));
        memcpy(base + e.offset, &v, sizeof(v));
      }
      return true;
    }
  }
  return false;
}

// ============================================================================
// Pruebas de banco, diagnostico de sensores y verificacion CRC de EEPROM
// ============================================================================

// Envia una linea SENS con distancias ultrasonicas, ticks acumulados y estado de D8
void sendSensLine(Stream &out, bool medianMode) {
  float dL = 0.0f, dR = 0.0f;
  if (medianMode) {
    RobotHardware::readBothUltrasonics(dL, dR, 3);
  } else {
    dL = RobotHardware::readUltrasonicOnceCm(0, 10000);
    delay(15);
    dR = RobotHardware::readUltrasonicOnceCm(1, 10000);
  }
  out.print(F("SENS,"));
  out.print(dL, 2); out.print(',');
  out.print(dR, 2); out.print(',');
  out.print(RobotHardware::getPosTicksL()); out.print(',');
  out.print(RobotHardware::getPosTicksR()); out.print(',');
  out.println(digitalRead(RobotPins::MODE_PIN));
}

// Ejecuta un pulso en lazo abierto a PWM fijo durante durMs y reporta ticks/periodo medio
__attribute__((noinline)) void runMotorPulse(Stream &out, int16_t pwmL, int16_t pwmR, uint16_t durMs) {
  if (durMs > 3000) durMs = 3000;
  if (pwmL > 255) pwmL = 255; else if (pwmL < -255) pwmL = -255;
  if (pwmR > 255) pwmR = 255; else if (pwmR < -255) pwmR = -255;

  RobotHardware::resetMoveTicks();
  RobotHardware::setMotorRaw(0, pwmL);
  RobotHardware::setMotorRaw(1, pwmR);

  uint32_t t0 = millis();
  uint32_t sumSlotL = 0, sumSlotR = 0;
  uint16_t cntSlotL = 0, cntSlotR = 0;
  uint32_t prevSlotL = 0, prevSlotR = 0;

  while (millis() - t0 < durMs) {
    if (checkAbortRequested()) break;
    uint32_t sL = RobotHardware::getLastSlotUsL();
    if (sL > 0 && sL != prevSlotL) {
      sumSlotL += sL;
      cntSlotL++;
      prevSlotL = sL;
    }
    uint32_t sR = RobotHardware::getLastSlotUsR();
    if (sR > 0 && sR != prevSlotR) {
      sumSlotR += sR;
      cntSlotR++;
      prevSlotR = sR;
    }
    delay(5);
  }

  RobotHardware::brakeMotors(40);

  uint32_t avgL = (cntSlotL > 0) ? (sumSlotL / cntSlotL) : 0;
  uint32_t avgR = (cntSlotR > 0) ? (sumSlotR / cntSlotR) : 0;

  out.print(F("MOT_DONE,"));
  out.print(RobotHardware::getAbsTicksL()); out.print(',');
  out.print(RobotHardware::getAbsTicksR()); out.print(',');
  out.print(avgL); out.print(',');
  out.println(avgR);
}

// Ensayo al escalon del PID a 40 Hz; exclusivo de USB porque SoftwareSerial afectaria ISRs
__attribute__((noinline)) void runPidStepTest(Stream &out, float spL, float spR, uint16_t durMs) {
  if (&out == &btSerial) {
    out.println(F("ERR,PID_USB_ONLY"));
    return;
  }
  if (durMs > 6000) durMs = 6000;
  if (spL < 0.0f) spL = 0.0f;
  if (spR < 0.0f) spR = 0.0f;

  RobotHardware::resetMoveTicks();
  WheelPID testPidL, testPidR;
  testPidL.loadGains(cfg, false);
  testPidR.loadGains(cfg, true);

  uint32_t t0 = millis();
  uint32_t lastMs = t0;

  while (millis() - t0 < durMs) {
    if (checkAbortRequested()) break;
    uint32_t now = millis();
    if (now - lastMs < 25) continue;
    float dt = static_cast<float>(now - lastMs) / 1000.0f;
    lastMs = now;

    float vL = RobotHardware::getSpeedCmPerSecL();
    float vR = RobotHardware::getSpeedCmPerSecR();
    uint8_t pwmL = testPidL.compute(spL, vL, dt);
    uint8_t pwmR = testPidR.compute(spR, vR, dt);

    RobotHardware::setMotorRaw(0, pwmL);
    RobotHardware::setMotorRaw(1, pwmR);

    out.print(F("PID,"));
    out.print(now - t0); out.print(',');
    out.print(spL, 2);   out.print(',');
    out.print(vL, 2);    out.print(',');
    out.print(pwmL);     out.print(',');
    out.print(RobotHardware::getAbsTicksL()); out.print(',');
    out.print(spR, 2);   out.print(',');
    out.print(vR, 2);    out.print(',');
    out.print(pwmR);     out.print(',');
    out.println(RobotHardware::getAbsTicksR());
  }

  RobotHardware::brakeMotors(45);
  out.println(F("PID_DONE"));
}

// Calcula CRC-8 directamente sobre bytes almacenados en EEPROM sin copiar a RAM
static bool verifyEepromBlockCrc(int baseAddr, size_t totalBytes) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < totalBytes - 1; ++i) {
    uint8_t extract = EEPROM.read(baseAddr + static_cast<int>(i));
    for (uint8_t tempI = 8; tempI; --tempI) {
      uint8_t sum = (crc ^ extract) & 0x01;
      crc >>= 1;
      if (sum) crc ^= 0x8C;
      extract >>= 1;
    }
  }
  return crc == EEPROM.read(baseAddr + static_cast<int>(totalBytes - 1));
}

static uint16_t readEepromU16(int addr) {
  uint16_t lo = EEPROM.read(addr);
  uint16_t hi = EEPROM.read(addr + 1);
  return static_cast<uint16_t>(lo | (hi << 8));
}

// Verifica firma, dimensiones y CRC-8 de los tres bloques de EEPROM (0x000, 0x080, 0x140)
__attribute__((noinline)) void handleTestEeprom(Stream &out) {
  bool okCfg = (readEepromU16(EepromAddr::CALIB) == CALIB_MAGIC) &&
               (EEPROM.read(EepromAddr::CALIB + 2) == CALIB_VERSION) &&
               verifyEepromBlockCrc(EepromAddr::CALIB, sizeof(CalibConfig));

  bool okMap = (readEepromU16(EepromAddr::MAP) == MAP_MAGIC) &&
               (EEPROM.read(EepromAddr::MAP + offsetof(OccupancyMap, width)) == GRID_W) &&
               (EEPROM.read(EepromAddr::MAP + offsetof(OccupancyMap, height)) == GRID_H) &&
               (EEPROM.read(EepromAddr::MAP + offsetof(OccupancyMap, valid)) == 1) &&
               verifyEepromBlockCrc(EepromAddr::MAP, sizeof(OccupancyMap));

  bool okGoal = (readEepromU16(EepromAddr::GOAL) == GOAL_MAGIC) &&
                verifyEepromBlockCrc(EepromAddr::GOAL, sizeof(GoalStorage));

  out.print(F("EEPROM_STATUS,calib=")); out.print(okCfg ? 1 : 0);
  out.print(F(",map="));                out.print(okMap ? 1 : 0);
  out.print(F(",goal="));               out.println(okGoal ? 1 : 0);
}

// Reporta resumen de estado actual (pose, validez de mapa/meta, D8 y arena)
void printStatus(Stream &out) {
  out.print(F("STATUS,pose="));
  out.print(curX); out.print(':');
  out.print(curY); out.print(':');
  out.print(curDir);
  out.print(F(",map=")); out.print(occMap.valid ? 1 : 0);
  out.print(F(",goal="));
  out.print(goalStore.valid ? 1 : 0); out.print(':');
  out.print(goalStore.goalX); out.print(':');
  out.print(goalStore.goalY);
  out.print(F(",d8=")); out.print(digitalRead(RobotPins::MODE_PIN));
  out.print(F(",arena=")); out.println(arenaMaxCm);
}

// ============================================================================
// Alineacion frente a pared y autocalibracion de giros de 90 grados
// ============================================================================
static inline float absF(float v) {
  return (v >= 0.0f) ? v : -v;
}

// Da micro-pulsos diferenciales frente a una pared cercana hasta que |dL - dR| <= 1.0 cm
__attribute__((noinline)) bool alignToWall(bool emitLog) {
  float dL = 0.0f, dR = 0.0f;
  RobotHardware::readBothUltrasonics(dL, dR, 3);
  bool aligned = false;

  // Solo alinea si ambos sensores ven una pared valida dentro de rango cercano
  if (dL >= 5.0f && dL <= 35.0f && dR >= 5.0f && dR <= 35.0f && absF(dL - dR) <= 12.0f) {
    float prevAbsErr = absF(dL - dR);
    for (uint8_t iter = 0; iter < 7; ++iter) {
      if (checkAbortRequested()) {
        RobotHardware::stopMotors();
        return false;
      }
      float err = dL - dR;
      float ae = absF(err);
      if (ae <= 1.0f) {
        aligned = true;
        break;
      }
      if (iter > 0 && ae > prevAbsErr + 1.5f) {
        break;
      }
      int16_t dirL = (err > 0.0f) ? 1 : -1;
      int16_t dirR = -dirL;
      int16_t pwm = (iter >= 2 && ae >= prevAbsErr - 0.3f) ? 130 : 105;
      uint16_t ms = (ae > 4.0f) ? 65 : 42;

      RobotHardware::setMotorRaw(0, dirL * pwm);
      RobotHardware::setMotorRaw(1, dirR * pwm);
      delay(ms);
      RobotHardware::brakeMotors(35);
      delay(55);

      prevAbsErr = ae;
      RobotHardware::readBothUltrasonics(dL, dR, 3);
      if (dL < 5.0f || dL > 38.0f || dR < 5.0f || dR > 38.0f) {
        break;
      }
      if (absF(dL - dR) <= 1.0f) {
        aligned = true;
        break;
      }
    }
  }

  if (emitLog) {
    dualOut.print(F("ALIGN_DONE,"));
    dualOut.print(aligned ? 1 : 0); dualOut.print(',');
    dualOut.print(dL, 1); dualOut.print(',');
    dualOut.println(dR, 1);
  }
  return aligned;
}

// Autocalibra ticksTurnRight90 o ticksTurnLeft90 dando 4 giros (360 deg) frente a una pared
__attribute__((noinline)) bool calibrateTurnDirection(bool isRight) {
  uint16_t &ticksRef = isRight ? cfg.ticksTurnRight90 : cfg.ticksTurnLeft90;
  for (uint8_t round = 1; round <= 5; ++round) {
    if (checkAbortRequested()) return false;
    alignToWall(false); // Parte siempre perpendicular a la pared de referencia
    float dL = 0.0f, dR = 0.0f;
    RobotHardware::readBothUltrasonics(dL, dR, 3);
    if (dL >= 38.0f || dR >= 38.0f) {
      dualOut.println(F("AUTOCAL_ERR,NO_WALL"));
      return false;
    }

    // Ejecuta 4 giros consecutivos de 90 grados para amplificar el error angular 4x
    for (uint8_t t = 0; t < 4; ++t) {
      if (checkAbortRequested()) {
        RobotHardware::stopMotors();
        return false;
      }
      MoveResult tr = isRight ? MotionPrimitives::turnRight90(cfg) : MotionPrimitives::turnLeft90(cfg);
      if (tr == MOVE_STALLED) {
        dualOut.println(F("AUTOCAL_ERR,STALLED"));
        return false;
      }
      delay(90);
    }

    RobotHardware::readBothUltrasonics(dL, dR, 5);
    if (dL >= 45.0f && dR >= 45.0f) {
      dualOut.println(F("AUTOCAL_ERR,WALL_LOST"));
      return false;
    }
    float cL = (dL > 45.0f) ? 45.0f : dL;
    float cR = (dR > 45.0f) ? 45.0f : dR;
    float err = cL - cR;
    float ae = absF(err);

    dualOut.print(F("AUTOCAL_STEP,"));
    dualOut.print(isRight ? 'R' : 'L'); dualOut.print(',');
    dualOut.print(round); dualOut.print(',');
    dualOut.print(ticksRef); dualOut.print(',');
    dualOut.print(dL, 1); dualOut.print(',');
    dualOut.println(dR, 1);

    if (ae <= 1.2f) return true;

    int8_t step = (ae > 5.0f) ? 2 : 1;
    int8_t sign = isRight ? ((err > 0.0f) ? 1 : -1) : ((err < 0.0f) ? 1 : -1);
    int16_t nextTicks = static_cast<int16_t>(ticksRef) + (sign * step);
    if (nextTicks < 10) nextTicks = 10;
    else if (nextTicks > 60) nextTicks = 60;
    ticksRef = static_cast<uint16_t>(nextTicks);
  }
  return true;
}

// Corre autocalibracion secuencial (derecha e izquierda) y persiste en EEPROM
__attribute__((noinline)) void runAutoCalTurns() {
  dualOut.println(F("AUTOCAL_START"));
  if (calibrateTurnDirection(true)) {
    calibrateTurnDirection(false);
  }
  saveCalibConfig(cfg);
  dualOut.print(F("AUTOCAL_DONE,"));
  dualOut.print(cfg.ticksTurnLeft90); dualOut.print(',');
  dualOut.println(cfg.ticksTurnRight90);
}

// ============================================================================
// Exploracion autonoma guiada por fronteras y recuperacion de atascos
// ============================================================================

// Orienta el robot hacia targetDir, toma 5 lecturas medianas HC-SR04 y actualiza occMap
bool senseNeighborDir(uint8_t targetDir, uint16_t &movesExecuted) {
  int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[targetDir];
  int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[targetDir];
  if (!occMap.withinArenaSpan(nx, ny, cfg.cellSizeCm, arenaMaxCm)) {
    return true;
  }

  if (curDir != targetDir) {
    MoveResult tr = MotionPrimitives::turnToDir(curDir, targetDir, cfg);
    if (tr == MOVE_STALLED) return false;
    movesExecuted++;
    delay(80);
  }

  float dL = 0.0f, dR = 0.0f;
  RobotHardware::readBothUltrasonics(dL, dR, 5);
  bool blocked = RobotHardware::isFrontBlocked(dL, dR, cfg);
  CellState st = blocked ? CELL_OCCUPIED : CELL_FREE;

  if (occMap.getCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny)) != CELL_VISITED) {
    occMap.setCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny), st);
  }

  dualOut.print(F("SENSE,")); dualOut.print(nx); dualOut.print(',');
  dualOut.print(ny); dualOut.print(','); dualOut.print(dL, 1); dualOut.print(',');
  dualOut.print(dR, 1); dualOut.print(','); dualOut.println(blocked ? F("OCC") : F("FREE"));

  // Si hay pared frontal cercana ligeramente ladeada, corrige orientacion con ALIGN_WALL
  if (blocked && dL >= 5.0f && dL <= cfg.obsBothCm && dR >= 5.0f && dR <= cfg.obsBothCm) {
    float diff = absF(dL - dR);
    if (diff > 1.2f && diff <= 10.0f) {
      alignToWall(false);
    }
  }
  return true;
}

// Invalida en EEPROM la bandera de mapa valido antes de iniciar un recorrido nuevo
static void invalidateEepromMap() {
  EEPROM.update(EepromAddr::MAP + offsetof(OccupancyMap, valid), 0);
}

// Ante atasco fisico avanzando, retrocede ticks recorridos y marca la celda como ocupada
__attribute__((noinline)) static bool recoverForwardStall(int16_t nx, int16_t ny, uint8_t &consecStalls) {
  uint16_t avgDone = static_cast<uint16_t>(
    (RobotHardware::getAbsTicksL() + RobotHardware::getAbsTicksR()) / 2);
  if (avgDone > 2) {
    MotionPrimitives::runTicksMove(-1, -1, avgDone, avgDone, cfg.revSpeedCmS, cfg, false);
  }
  occMap.setCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny), CELL_OCCUPIED);
  dualOut.print(F("BLOCKED,")); dualOut.print(nx); dualOut.print(','); dualOut.println(ny);
  consecStalls++;
  return consecStalls >= 2;
}

// Avanza una celda hacia adelante actualizando pose, occMap y telemetria entre celdas
MoveResult tryAdvanceForward(uint16_t &movesExecuted) {
  int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[curDir];
  int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[curDir];
  if (!occMap.withinArenaSpan(nx, ny, cfg.cellSizeCm, arenaMaxCm)) return MOVE_BLOCKED;

  MoveResult mr = MotionPrimitives::moveForwardCell(cfg, true);
  if (mr == MOVE_OK) {
    movesExecuted++;
    curX = static_cast<uint8_t>(nx);
    curY = static_cast<uint8_t>(ny);
    occMap.setCell(curX, curY, CELL_VISITED);
    dualOut.print(F("STEP,")); dualOut.print(curX); dualOut.print(',');
    dualOut.print(curY); dualOut.print(','); dualOut.println(curDir);
    return MOVE_OK;
  }
  if (mr == MOVE_BLOCKED) {
    occMap.setCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny), CELL_OCCUPIED);
    dualOut.print(F("BLOCKED,")); dualOut.print(nx); dualOut.print(','); dualOut.println(ny);
    return MOVE_BLOCKED;
  }
  return MOVE_STALLED;
}

// Maquina de estados de exploracion autonoma:
//   1) Sensa celda frontal si es UNKNOWN -> 2) Avanza si es FREE ->
//   3) Sensa vecinos laterales/trasero -> 4) Entra a vecino FREE ->
//   5) Si no hay pendientes locales, planifica con findNearestFrontier hacia frontera.
__attribute__((noinline)) void runAutonomousExploration() {
  occMap.clear(static_cast<uint16_t>(cfg.cellSizeCm * 10.0f + 0.5f));
  invalidateEepromMap();
  curX = START_X;
  curY = START_Y;
  curDir = START_DIR;
  dualOut.println(F("EXPLORE_START"));
  broadcastPose();

  uint16_t movesExecuted = 0;
  uint8_t consecStalls = 0;
  bool abortExplore = false;
  bool stalledAbort = false;

  while (!abortExplore) {
    if (RobotHardware::isForcePcModePin()) {
      RobotHardware::stopMotors();
      dualOut.println(F("EXPLORE_PAUSED_D8"));
      break;
    }
    if (checkAbortRequested()) {
      RobotHardware::stopMotors();
      dualOut.println(F("EXPLORE_STOPPED_SERIAL"));
      break;
    }

    // Prioridad 1: si la celda frontal es desconocida, sensarla antes de intentar avanzar
    int16_t fx = static_cast<int16_t>(curX) + PathPlanner::DX[curDir];
    int16_t fy = static_cast<int16_t>(curY) + PathPlanner::DY[curDir];
    if (occMap.withinArenaSpan(fx, fy, cfg.cellSizeCm, arenaMaxCm) &&
        occMap.getCell(static_cast<uint8_t>(fx), static_cast<uint8_t>(fy)) == CELL_UNKNOWN) {
      if (!senseNeighborDir(curDir, movesExecuted)) {
        if (movesExecuted == 0 || ++consecStalls >= 2) {
          stalledAbort = true;
          abortExplore = true;
          break;
        }
        delay(60);
        continue;
      }
      consecStalls = 0;
    }

    // Prioridad 2: si la celda frontal esta libre, avanzar directamente
    if (occMap.withinArenaSpan(fx, fy, cfg.cellSizeCm, arenaMaxCm) &&
        occMap.getCell(static_cast<uint8_t>(fx), static_cast<uint8_t>(fy)) == CELL_FREE) {
      MoveResult mr = tryAdvanceForward(movesExecuted);
      if (mr == MOVE_STALLED) {
        if (movesExecuted == 0 || recoverForwardStall(fx, fy, consecStalls)) {
          stalledAbort = true;
          abortExplore = true;
          break;
        }
        delay(80);
        continue;
      }
      if (mr == MOVE_OK) {
        consecStalls = 0;
        delay(80);
      }
      continue;
    }

    // Prioridad 3: sensar vecinos inmediatos (derecha, izquierda, atras) aun desconocidos
    bool sensedLocal = false;
    const uint8_t order[3] = {
      static_cast<uint8_t>((curDir + 1) & 0x03),
      static_cast<uint8_t>((curDir + 3) & 0x03),
      static_cast<uint8_t>((curDir + 2) & 0x03)
    };
    for (uint8_t i = 0; i < 3; ++i) {
      uint8_t d = order[i];
      int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[d];
      int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[d];
      if (occMap.withinArenaSpan(nx, ny, cfg.cellSizeCm, arenaMaxCm) &&
          occMap.getCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny)) == CELL_UNKNOWN) {
        if (!senseNeighborDir(d, movesExecuted)) {
          if (movesExecuted == 0 || ++consecStalls >= 2) {
            stalledAbort = true;
            abortExplore = true;
          }
          break;
        }
        consecStalls = 0;
        sensedLocal = true;
        break;
      }
    }
    if (abortExplore) break;
    if (sensedLocal) {
      delay(60);
      continue;
    }

    // Prioridad 4: moverse hacia algun vecino inmediato ya marcado como FREE
    bool movedAdjacent = false;
    for (uint8_t i = 0; i < 3; ++i) {
      uint8_t d = order[i];
      int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[d];
      int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[d];
      if (occMap.withinArenaSpan(nx, ny, cfg.cellSizeCm, arenaMaxCm) &&
          occMap.getCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny)) == CELL_FREE) {
        if (MotionPrimitives::turnToDir(curDir, d, cfg) == MOVE_STALLED) {
          if (movesExecuted == 0 || ++consecStalls >= 2) {
            stalledAbort = true;
            abortExplore = true;
          }
          break;
        }
        movesExecuted++;
        delay(80);
        MoveResult ar = tryAdvanceForward(movesExecuted);
        if (ar == MOVE_OK) {
          consecStalls = 0;
        } else if (ar == MOVE_STALLED) {
          if (movesExecuted == 0 || recoverForwardStall(nx, ny, consecStalls)) {
            stalledAbort = true;
            abortExplore = true;
          }
        }
        movedAdjacent = true;
        break;
      }
    }
    if (abortExplore) break;
    if (movedAdjacent) {
      delay(60);
      continue;
    }

    // Prioridad 5: navegar hacia la frontera libre mas cercana mediante Dijkstra (h=0)
    uint8_t tx = 0, ty = 0;
    uint8_t dirs[128];
    uint8_t pathLen = 0;
    bool hasFrontier = PathPlanner::findNearestFrontier(
      occMap, occMap.cellMm, curX, curY, curDir, tx, ty, dirs, sizeof(dirs), pathLen, arenaMaxCm);

    if (!hasFrontier || pathLen == 0) {
      break;
    }

    for (uint8_t s = 0; s < pathLen; ++s) {
      if (checkAbortRequested()) {
        abortExplore = true;
        break;
      }
      uint8_t nextDir = dirs[s];
      if (curDir != nextDir) {
        if (MotionPrimitives::turnToDir(curDir, nextDir, cfg) == MOVE_STALLED) {
          if (movesExecuted == 0 || ++consecStalls >= 2) {
            stalledAbort = true;
            abortExplore = true;
          }
          break;
        }
        movesExecuted++;
        delay(70);
      }
      int16_t sx = static_cast<int16_t>(curX) + PathPlanner::DX[curDir];
      int16_t sy = static_cast<int16_t>(curY) + PathPlanner::DY[curDir];
      MoveResult mr = MotionPrimitives::moveForwardCell(cfg, true);
      if (mr == MOVE_STALLED) {
        if (movesExecuted == 0 || recoverForwardStall(sx, sy, consecStalls)) {
          stalledAbort = true;
          abortExplore = true;
        }
        break;
      }
      if (mr == MOVE_BLOCKED) {
        occMap.setCell(static_cast<uint8_t>(sx), static_cast<uint8_t>(sy), CELL_OCCUPIED);
        dualOut.print(F("BLOCKED,")); dualOut.print(sx); dualOut.print(','); dualOut.println(sy);
        break;
      }
      consecStalls = 0;
      movesExecuted++;
      curX = static_cast<uint8_t>(sx);
      curY = static_cast<uint8_t>(sy);
      occMap.setCell(curX, curY, CELL_VISITED);
      dualOut.print(F("STEP,")); dualOut.print(curX); dualOut.print(',');
      dualOut.print(curY); dualOut.print(','); dualOut.println(curDir);
      delay(60);
    }
  }

  if (stalledAbort) {
    dualOut.println(F("EXPLORE_ABORT_STALL"));
  }
  if (movesExecuted > 0) {
    occMap.saveToEeprom();
    dualOut.println(F("EXPLORE_DONE,SAVED"));
  } else {
    dualOut.println(F("EXPLORE_ABORT_NO_MOVES"));
  }
  broadcastPose();
}

// ============================================================================
// Planificacion de rutas con A* y ejecucion de navegacion por coordenadas
// ============================================================================

// Serializa la ruta planeada (PATH_OK,len,x0:y0,...) o el motivo de fallo
void printPlanToStream(Print &out, PlanResult res, uint8_t sx, uint8_t sy, const uint8_t *dirs, uint8_t len) {
  if (res == PLAN_OK) {
    out.print(F("PATH_OK,"));
    out.print(len);
    uint8_t px = sx;
    uint8_t py = sy;
    out.print(',');
    out.print(px); out.print(':'); out.print(py);
    for (uint8_t i = 0; i < len; ++i) {
      px = static_cast<uint8_t>(static_cast<int16_t>(px) + PathPlanner::DX[dirs[i]]);
      py = static_cast<uint8_t>(static_cast<int16_t>(py) + PathPlanner::DY[dirs[i]]);
      out.print(',');
      out.print(px); out.print(':'); out.print(py);
    }
    out.println();
  } else {
    out.print(F("PATH_UNREACHABLE,"));
    if (res == PLAN_UNREACHABLE_OCCUPIED)     out.println(F("OCCUPIED"));
    else if (res == PLAN_UNREACHABLE_UNKNOWN) out.println(F("UNKNOWN"));
    else if (res == PLAN_OUT_OF_BOUNDS)       out.println(F("OUT_OF_BOUNDS"));
    else if (res == PLAN_PATH_TOO_LONG)       out.println(F("PATH_TOO_LONG"));
    else                                      out.println(F("NO_PATH"));
  }
}

// Valida mapa/meta en EEPROM y ejecuta A* desde la pose actual
__attribute__((noinline)) bool planFromCurrentPose(Stream &out, bool broadcastAlso, uint8_t *dirs, uint8_t maxLen, uint8_t &outLen) {
  Print &target = broadcastAlso ? static_cast<Print &>(dualOut) : static_cast<Print &>(out);
  if (!occMap.valid) {
    target.println(F("PATH_UNREACHABLE,NO_VALID_MAP"));
    return false;
  }
  if (!goalStore.valid) {
    target.println(F("PATH_UNREACHABLE,NO_GOAL"));
    return false;
  }
  PlanResult res = PathPlanner::planPath(
    occMap, curX, curY, curDir,
    goalStore.goalX, goalStore.goalY, dirs, maxLen, outLen);

  printPlanToStream(target, res, curX, curY, dirs, outLen);
  return res == PLAN_OK;
}

// Planifica con A* y ejecuta paso a paso la trayectoria hasta la meta o paro de seguridad
__attribute__((noinline)) void runNavigation(Stream &out) {
  if (!occMap.valid) {
    dualOut.println(F("NAV_ABORT,NO_VALID_MAP"));
    return;
  }
  if (!goalStore.valid) {
    dualOut.println(F("NAV_ABORT,NO_GOAL_SET"));
    return;
  }

  uint8_t dirs[128];
  uint8_t len = 0;
  if (!planFromCurrentPose(out, true, dirs, sizeof(dirs), len)) {
    return;
  }

  dualOut.println(F("NAV_START"));

  for (uint8_t i = 0; i < len; ++i) {
    if (RobotHardware::isForcePcModePin()) {
      RobotHardware::stopMotors();
      dualOut.println(F("NAV_PAUSED_D8"));
      broadcastPose();
      return;
    }
    if (checkAbortRequested()) {
      RobotHardware::stopMotors();
      dualOut.println(F("NAV_ABORT,STOPPED"));
      broadcastPose();
      return;
    }

    uint8_t nextDir = dirs[i];
    if (curDir != nextDir) {
      MoveResult tr = MotionPrimitives::turnToDir(curDir, nextDir, cfg);
      if (tr == MOVE_STALLED) {
        dualOut.println(F("NAV_ABORT,STALLED"));
        broadcastPose();
        return;
      }
      delay(80);
    }

    int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[curDir];
    int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[curDir];
    MoveResult mr = MotionPrimitives::moveForwardCell(cfg, true);
    if (mr == MOVE_STALLED) {
      dualOut.println(F("NAV_ABORT,STALLED"));
      broadcastPose();
      return;
    }
    if (mr == MOVE_BLOCKED) {
      dualOut.print(F("NAV_ABORT,OBSTACLE_UNEXPECTED,"));
      dualOut.print(nx); dualOut.print(','); dualOut.println(ny);
      broadcastPose();
      return;
    }

    curX = static_cast<uint8_t>(nx);
    curY = static_cast<uint8_t>(ny);
    dualOut.print(F("NAV_STEP,")); dualOut.print(curX); dualOut.print(',');
    dualOut.print(curY); dualOut.print(','); dualOut.println(curDir);
    delay(70);
  }

  dualOut.print(F("NAV_ARRIVED,")); dualOut.print(curX); dualOut.print(','); dualOut.println(curY);
  broadcastPose();
}

// Guarda la meta (gx, gy) en EEPROM e inicia la navegacion A*
__attribute__((noinline)) void handleGotoGrid(Stream &out, int16_t gx, int16_t gy) {
  if (!occMap.inBounds(gx, gy)) {
    dualOut.println(F("PATH_UNREACHABLE,OUT_OF_BOUNDS"));
    return;
  }
  goalStore.goalX = static_cast<uint8_t>(gx);
  goalStore.goalY = static_cast<uint8_t>(gy);
  goalStore.valid = 1;
  saveGoalToEeprom(goalStore);
  runNavigation(out);
}

// ============================================================================
// Interprete de comandos (USB / Bluetooth), setup() y loop()
// ============================================================================

// Lista resumida de comandos soportados por el protocolo ASCII
__attribute__((noinline)) void printHelp(Stream &out) {
  out.println(F("CMDS: PING,STATUS,STOP,SENS,STREAM_SENS,MOT,PID_TEST,PRIM,ALIGN_WALL,AUTOCAL_TURN,GET_CFG,SET_CFG,SAVE_CFG,RESET_CFG,TEST_EEPROM,RESET_TICKS"));
  out.println(F("MAP/NAV: START_EXPLORE,DUMP_MAP,CLEAR_MAP,GET_POSE,SET_POSE,RESET_POSE,SET_GOAL,PLAN,RUN_NAV,GOTO,GOTO_REL,GOTO_CM,HOME,SET_ARENA"));
}

// Procesa una linea completa recibida por Serial o btSerial
void handleCommand(Stream &out, char *line) {
  while (*line == ' ' || *line == '\t') line++;
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
    line[--len] = '\0';
  }
  if (*line == '\0') return;

  // Atajo rapido por RFCOMM/BT: "12,10" o "12 10" equivale a "GOTO,12,10"
  if (isdigit(static_cast<unsigned char>(line[0]))) {
    char *sx = strtok(line, ", \t");
    char *sy = strtok(nullptr, ", \t");
    if (sx && sy) {
      handleGotoGrid(out, atoi(sx), atoi(sy));
    } else {
      out.println(F("ERR,ARGS"));
    }
    return;
  }

  char *tok0 = strtok(line, ", \t");
  if (!tok0) return;
  uppercaseToken(tok0);

  if (strcmp_P(tok0, PSTR("PING")) == 0) {
    out.println(F("PONG,ROBOT_KIT_A"));
  } else if (strcmp_P(tok0, PSTR("STATUS")) == 0) {
    printStatus(out);
  } else if (strcmp_P(tok0, PSTR("HELP")) == 0 || strcmp_P(tok0, PSTR("?")) == 0) {
    printHelp(out);
  } else if (strcmp_P(tok0, PSTR("STOP")) == 0 || strcmp_P(tok0, PSTR("!")) == 0) {
    streamUsb = false;
    streamBt = false;
    RobotHardware::stopMotors();
    out.println(F("STOP_OK"));
  } else if (strcmp_P(tok0, PSTR("SENS")) == 0) {
    sendSensLine(out, true);
  } else if (strcmp_P(tok0, PSTR("STREAM_SENS")) == 0) {
    char *t1 = strtok(nullptr, ", \t");
    bool en = (t1 && atoi(t1) != 0);
    if (&out == &Serial) streamUsb = en;
    else streamBt = en;
    out.print(F("STREAM_SENS,"));
    out.println(en ? 1 : 0);
  } else if (strcmp_P(tok0, PSTR("MOT")) == 0) {
    char *t1 = strtok(nullptr, ", \t");
    char *t2 = strtok(nullptr, ", \t");
    char *t3 = strtok(nullptr, ", \t");
    if (t1 && t2 && t3) {
      runMotorPulse(out,
                    static_cast<int16_t>(atoi(t1)),
                    static_cast<int16_t>(atoi(t2)),
                    static_cast<uint16_t>(atoi(t3)));
    } else {
      out.println(F("ERR,ARGS"));
    }
  } else if (strcmp_P(tok0, PSTR("PID_TEST")) == 0) {
    char *t1 = strtok(nullptr, ", \t");
    char *t2 = strtok(nullptr, ", \t");
    char *t3 = strtok(nullptr, ", \t");
    if (t1 && t2 && t3) {
      runPidStepTest(out,
                     static_cast<float>(atof(t1)),
                     static_cast<float>(atof(t2)),
                     static_cast<uint16_t>(atoi(t3)));
    } else {
      out.println(F("ERR,ARGS"));
    }
  } else if (strcmp_P(tok0, PSTR("PRIM")) == 0) {
    char *t1 = strtok(nullptr, ", \t");
    char *t2 = strtok(nullptr, ", \t");
    bool useSafety = (t2 && atoi(t2) != 0);
    MoveResult res = MOVE_STALLED;
    if (t1) {
      char m = static_cast<char>(toupper(static_cast<unsigned char>(t1[0])));
      if      (m == 'F') res = MotionPrimitives::moveForwardCell(cfg, useSafety);
      else if (m == 'B') res = MotionPrimitives::moveBackwardCell(cfg);
      else if (m == 'L') res = MotionPrimitives::turnLeft90(cfg);
      else if (m == 'R') res = MotionPrimitives::turnRight90(cfg);
    }
    out.print(F("PRIM_DONE,"));
    out.print(static_cast<uint8_t>(res)); out.print(',');
    out.print(RobotHardware::getAbsTicksL()); out.print(',');
    out.println(RobotHardware::getAbsTicksR());
  } else if (strcmp_P(tok0, PSTR("GET_CFG")) == 0) {
    printConfig(out);
  } else if (strcmp_P(tok0, PSTR("SET_CFG")) == 0) {
    char *k = strtok(nullptr, ", \t");
    char *v = strtok(nullptr, ", \t");
    if (k && v && setConfigKey(k, v)) {
      out.print(F("SET_OK,"));
      out.println(k);
    } else {
      out.println(F("ERR,CFG_KEY"));
    }
  } else if (strcmp_P(tok0, PSTR("SAVE_CFG")) == 0) {
    saveCalibConfig(cfg);
    out.println(F("SAVE_CFG_OK"));
  } else if (strcmp_P(tok0, PSTR("RESET_CFG")) == 0) {
    resetCalibDefaults(cfg);
    saveCalibConfig(cfg);
    RobotHardware::configureEncoderInterrupts();
    out.println(F("RESET_CFG_OK"));
  } else if (strcmp_P(tok0, PSTR("TEST_EEPROM")) == 0) {
    handleTestEeprom(out);
  } else if (strcmp_P(tok0, PSTR("RESET_TICKS")) == 0) {
    RobotHardware::resetAllPositions();
    out.println(F("RESET_TICKS_OK"));
  } else if (strcmp_P(tok0, PSTR("START_EXPLORE")) == 0 || strcmp_P(tok0, PSTR("EXPLORE")) == 0) {
    runAutonomousExploration();
  } else if (strcmp_P(tok0, PSTR("DUMP_MAP")) == 0) {
    occMap.loadFromEeprom();
    loadGoalFromEeprom(goalStore);
    dumpMapStream(out, occMap, goalStore);
  } else if (strcmp_P(tok0, PSTR("CLEAR_MAP")) == 0) {
    occMap.clear(static_cast<uint16_t>(cfg.cellSizeCm * 10.0f + 0.5f));
    invalidateEepromMap();
    resetGoalDefaults(goalStore);
    saveGoalToEeprom(goalStore);
    curX = occMap.startX;
    curY = occMap.startY;
    curDir = occMap.startDir;
    out.println(F("CLEAR_MAP_OK"));
    out.print(F("POSE,")); out.print(curX); out.print(',');
    out.print(curY); out.print(','); out.println(curDir);
  } else if (strcmp_P(tok0, PSTR("GET_POSE")) == 0) {
    out.print(F("POSE,")); out.print(curX); out.print(',');
    out.print(curY); out.print(','); out.println(curDir);
  } else if (strcmp_P(tok0, PSTR("SET_POSE")) == 0) {
    char *tx = strtok(nullptr, ", \t");
    char *ty = strtok(nullptr, ", \t");
    char *td = strtok(nullptr, ", \t");
    if (!tx || !ty || !td) {
      out.println(F("ERR,ARGS"));
      return;
    }
    int16_t px = atoi(tx);
    int16_t py = atoi(ty);
    int16_t pd = atoi(td);
    if (!occMap.inBounds(px, py) || pd < 0 || pd > 3) {
      out.println(F("ERR,POSE_BOUNDS"));
      return;
    }
    curX = static_cast<uint8_t>(px);
    curY = static_cast<uint8_t>(py);
    curDir = static_cast<uint8_t>(pd);
    out.print(F("POSE,")); out.print(curX); out.print(',');
    out.print(curY); out.print(','); out.println(curDir);
  } else if (strcmp_P(tok0, PSTR("RESET_POSE")) == 0) {
    curX = occMap.startX;
    curY = occMap.startY;
    curDir = occMap.startDir;
    out.print(F("POSE,")); out.print(curX); out.print(',');
    out.print(curY); out.print(','); out.println(curDir);
  } else if (strcmp_P(tok0, PSTR("SET_GOAL")) == 0) {
    char *tx = strtok(nullptr, ", \t");
    char *ty = strtok(nullptr, ", \t");
    if (!tx || !ty) {
      out.println(F("ERR,ARGS"));
      return;
    }
    int16_t gx = atoi(tx);
    int16_t gy = atoi(ty);
    if (!occMap.inBounds(gx, gy)) {
      out.println(F("PATH_UNREACHABLE,OUT_OF_BOUNDS"));
      return;
    }
    goalStore.goalX = static_cast<uint8_t>(gx);
    goalStore.goalY = static_cast<uint8_t>(gy);
    goalStore.valid = 1;
    saveGoalToEeprom(goalStore);

    uint8_t dirs[128];
    uint8_t len = 0;
    planFromCurrentPose(out, false, dirs, sizeof(dirs), len);
  } else if (strcmp_P(tok0, PSTR("PLAN")) == 0) {
    uint8_t dirs[128];
    uint8_t len = 0;
    planFromCurrentPose(out, false, dirs, sizeof(dirs), len);
  } else if (strcmp_P(tok0, PSTR("RUN_NAV")) == 0) {
    runNavigation(out);
  } else if (strcmp_P(tok0, PSTR("GOTO")) == 0) {
    char *tx = strtok(nullptr, ", \t");
    char *ty = strtok(nullptr, ", \t");
    if (!tx || !ty) {
      out.println(F("ERR,ARGS"));
      return;
    }
    handleGotoGrid(out, atoi(tx), atoi(ty));
  } else if (strcmp_P(tok0, PSTR("GOTO_REL")) == 0) {
    char *tdx = strtok(nullptr, ", \t");
    char *tdy = strtok(nullptr, ", \t");
    if (!tdx || !tdy) {
      out.println(F("ERR,ARGS"));
      return;
    }
    int16_t gx = static_cast<int16_t>(occMap.startX) + atoi(tdx);
    int16_t gy = static_cast<int16_t>(occMap.startY) + atoi(tdy);
    handleGotoGrid(out, gx, gy);
  } else if (strcmp_P(tok0, PSTR("GOTO_CM")) == 0) {
    char *txc = strtok(nullptr, ", \t");
    char *tyc = strtok(nullptr, ", \t");
    if (!txc || !tyc || cfg.cellSizeCm <= 1.0f) {
      out.println(F("ERR,ARGS"));
      return;
    }
    float fx = static_cast<float>(atof(txc)) / cfg.cellSizeCm;
    float fy = static_cast<float>(atof(tyc)) / cfg.cellSizeCm;
    int16_t dx = static_cast<int16_t>(fx >= 0.0f ? (fx + 0.5f) : (fx - 0.5f));
    int16_t dy = static_cast<int16_t>(fy >= 0.0f ? (fy + 0.5f) : (fy - 0.5f));
    int16_t gx = static_cast<int16_t>(occMap.startX) + dx;
    int16_t gy = static_cast<int16_t>(occMap.startY) + dy;
    handleGotoGrid(out, gx, gy);
  } else if (strcmp_P(tok0, PSTR("HOME")) == 0) {
    handleGotoGrid(out, occMap.startX, occMap.startY);
  } else if (strcmp_P(tok0, PSTR("ALIGN_WALL")) == 0) {
    alignToWall(true);
  } else if (strcmp_P(tok0, PSTR("AUTOCAL_TURN")) == 0) {
    runAutoCalTurns();
  } else if (strcmp_P(tok0, PSTR("SET_ARENA")) == 0) {
    // Sin argumento solo consulta el valor actual
    char *tcm = strtok(nullptr, ", \t");
    if (tcm) {
      int16_t cm = atoi(tcm);
      if (cm < 90) cm = 90;
      if (cm > 300) cm = 300;
      arenaMaxCm = static_cast<uint16_t>(cm);
    }
    out.print(F("ARENA_OK,"));
    out.println(arenaMaxCm);
  } else {
    out.print(F("ERR,UNKNOWN,"));
    out.println(tok0);
  }
}

// Acumula caracteres de un Stream hasta '\n' y despacha handleCommand sin bloquear
void pollStreamInput(Stream &in, char *buf, uint8_t &len, uint8_t maxSize) {
  while (in.available()) {
    char c = static_cast<char>(in.read());
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      handleCommand(in, buf);
      len = 0;
    } else if (len < maxSize - 1) {
      buf[len++] = c;
    }
  }
}

// Inicializa puertos serie, carga EEPROM (calibracion, mapa, meta) y anuncia READY
void setup() {
  Serial.begin(RobotPins::USB_BAUD);
  btSerial.begin(RobotPins::BT_BAUD);
  btSerial.listen(); // SoftwareSerial necesita listen() explicito para recibir del HC-05

  loadCalibConfig(cfg);
  RobotHardware::begin(cfg);
  occMap.loadFromEeprom();
  loadGoalFromEeprom(goalStore);

  curX = occMap.startX;
  curY = occMap.startY;
  curDir = occMap.startDir;

  dualOut.print(F("READY,ROBOT_KIT_A,ARENA="));
  dualOut.println(arenaMaxCm);
}

// Bucle principal: atiende simultaneamente USB (115200) y HC-05 (9600) + streaming opcional
void loop() {
  pollStreamInput(Serial, usbBuf, usbLen, sizeof(usbBuf));
  pollStreamInput(btSerial, btBuf, btLen, sizeof(btBuf));

  uint32_t now = millis();
  if (streamUsb && (now - lastUsbStreamMs >= 100UL)) {
    lastUsbStreamMs = now;
    sendSensLine(Serial, false);
  }
  if (streamBt && (now - lastBtStreamMs >= 250UL)) {
    lastBtStreamMs = now;
    sendSensLine(btSerial, false);
  }
}
