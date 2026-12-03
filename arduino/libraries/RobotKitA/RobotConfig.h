#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include <Arduino.h>
#include <EEPROM.h>

// ============================================================================
// Pinout exacto verificado contra docs/HARDWARE_Y_CONEXIONES.md (Kit A LaVIRIA)
// ============================================================================
namespace RobotPins {
  // Motor izquierdo [0] (Cableado fisico compensa L298N invertido -> Canal B)
  constexpr uint8_t MOT_L_EN  = 9;
  constexpr uint8_t MOT_L_INA = 4;
  constexpr uint8_t MOT_L_INB = 5;

  // Motor derecho [1] (Cableado fisico compensa L298N invertido -> Canal A)
  constexpr uint8_t MOT_R_EN  = 10;
  constexpr uint8_t MOT_R_INA = 6;
  constexpr uint8_t MOT_R_INB = 7;

  // Encoders opticos de 20 ranuras (INT0 / INT1)
  constexpr uint8_t ENC_L = 2;
  constexpr uint8_t ENC_R = 3;

  // Sensores ultrasonicos HC-SR04 (manteniendo montaje angular frontal)
  // NOTA CRITICA: D13 comparte linea con LED integrado; NUNCA usar LED_BUILTIN.
  constexpr uint8_t US_L_TRIG = 13;
  constexpr uint8_t US_L_ECHO = 12;
  constexpr uint8_t US_R_TRIG = A1;
  constexpr uint8_t US_R_ECHO = A0;

  // Jumper/selector de modo: LOW (puente S-G puesto) fuerza modo consola PC
  constexpr uint8_t MODE_PIN  = 8;

  // Modulo Bluetooth HC-05 (SoftwareSerial, modo datos 9600 bps)
  // HC-05 TXD -> S de A2 (directo, Arduino RX)
  // Arduino TX (S de A3) -> divisor resistivo 1k/2k (~3.33 V) -> HC-05 RXD
  constexpr uint8_t  BT_RX_PIN = A2;
  constexpr uint8_t  BT_TX_PIN = A3;
  constexpr uint32_t BT_BAUD   = 9600UL;
  constexpr uint32_t USB_BAUD  = 115200UL;
}

// ============================================================================
// Direcciones fijas en EEPROM (ATmega328P = 1024 bytes)
// ============================================================================
namespace EepromAddr {
  constexpr int CALIB = 0x000;
  constexpr int MAP   = 0x080;
  constexpr int GOAL  = 0x140;
}

constexpr uint16_t CALIB_MAGIC   = 0xCA1B;
constexpr uint8_t  CALIB_VERSION = 1;

// Utilidad CRC-8 Dallas/Maxim compartida
inline uint8_t computeCrc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    uint8_t extract = data[i];
    for (uint8_t tempI = 8; tempI; --tempI) {
      uint8_t sum = (crc ^ extract) & 0x01;
      crc >>= 1;
      if (sum) crc ^= 0x8C;
      extract >>= 1;
    }
  }
  return crc;
}

// Configuracion de calibracion y PID persistida en EEPROM.
// NOTA: Los valores iniciales geometricos son estimaciones base pendientes de
// medir fisicamente en el robot real (ver docs/HARDWARE_Y_CONEXIONES.md §8).
struct CalibConfig {
  uint16_t magic;
  uint8_t  version;

  // Estimaciones iniciales pendientes de medicion fisica y calibracion en banco
  float    wheelDiameterCm;
  float    trackWidthCm;
  float    cellSizeCm;
  uint8_t  useChangeEdges;   // 1 = CHANGE (40 flancos/rev), 0 = RISING (20 flancos/rev)
  uint16_t ticksPerCellFwd;
  uint16_t ticksPerCellRev;
  uint16_t ticksTurnLeft90;
  uint16_t ticksTurnRight90;

  // Banderas de polaridad (0 = normal, 1 = invertido)
  uint8_t  invertLeft;
  uint8_t  invertRight;

  // Lazos PID independientes por rueda
  float    kpL;
  float    kiL;
  float    kdL;
  float    ffMinL;
  float    ffSlopeL;

  float    kpR;
  float    kiR;
  float    kdR;
  float    ffMinR;
  float    ffSlopeR;

  // Parametros de primitivas de movimiento
  float    kSync;
  float    cruiseSpeedCmS;
  float    revSpeedCmS;
  float    turnSpeedCmS;

  // Umbrales para HC-SR04 en soporte frontal angulado
  float    obsBothCm;
  float    obsSingleCm;
  float    safetyStopCm;

  uint8_t  crc;
};

inline void resetCalibDefaults(CalibConfig &cfg) {
  cfg.magic            = CALIB_MAGIC;
  cfg.version          = CALIB_VERSION;

  // Estimaciones iniciales (pendientes de medicion fisica real en §8)
  cfg.wheelDiameterCm  = 6.5f;
  cfg.trackWidthCm     = 14.5f;
  cfg.cellSizeCm       = 30.0f;
  cfg.useChangeEdges   = 1;
  cfg.ticksPerCellFwd  = 58;
  cfg.ticksPerCellRev  = 58;
  cfg.ticksTurnLeft90  = 22;
  cfg.ticksTurnRight90 = 22;

  cfg.invertLeft       = 0;
  cfg.invertRight      = 0;

  cfg.kpL              = 1.3f;
  cfg.kiL              = 5.5f;
  cfg.kdL              = 0.04f;
  cfg.ffMinL           = 18.0f;
  cfg.ffSlopeL         = 1.75f;

  cfg.kpR              = 1.3f;
  cfg.kiR              = 5.5f;
  cfg.kdR              = 0.04f;
  cfg.ffMinR           = 20.0f;
  cfg.ffSlopeR         = 1.95f;

  cfg.kSync            = 0.65f;
  cfg.cruiseSpeedCmS   = 15.0f;
  cfg.revSpeedCmS      = 12.0f;
  cfg.turnSpeedCmS     = 12.0f;

  cfg.obsBothCm        = 28.0f;
  cfg.obsSingleCm      = 18.0f;
  cfg.safetyStopCm     = 12.0f;

  cfg.crc = computeCrc8(reinterpret_cast<const uint8_t *>(&cfg), sizeof(CalibConfig) - 1);
}

inline void saveCalibConfig(CalibConfig &cfg) {
  cfg.magic   = CALIB_MAGIC;
  cfg.version = CALIB_VERSION;
  cfg.crc     = computeCrc8(reinterpret_cast<const uint8_t *>(&cfg), sizeof(CalibConfig) - 1);
  EEPROM.put(EepromAddr::CALIB, cfg);
}

inline bool loadCalibConfig(CalibConfig &cfg) {
  EEPROM.get(EepromAddr::CALIB, cfg);
  if (cfg.magic != CALIB_MAGIC || cfg.version != CALIB_VERSION) {
    resetCalibDefaults(cfg);
    return false;
  }
  uint8_t expected = computeCrc8(reinterpret_cast<const uint8_t *>(&cfg), sizeof(CalibConfig) - 1);
  if (cfg.crc != expected) {
    resetCalibDefaults(cfg);
    return false;
  }
  return true;
}

#endif // ROBOT_CONFIG_H
