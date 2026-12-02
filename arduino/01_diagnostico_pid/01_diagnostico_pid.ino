/*
 * 01_diagnostico_pid.ino
 * Banco de pruebas, diagnostico de hardware, sintonizacion PID independiente
 * y calibracion de primitivas para Kit A (LaVIRIA - UGTO).
 * Baudrate: 115200 8N1
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <RobotConfig.h>
#include <RobotHardware.h>
#include <WheelPID.h>
#include <MotionPrimitives.h>
#include <OccupancyMap.h>

CalibConfig cfg;
bool streamSens = false;
uint32_t lastStreamMs = 0;

char cmdBuf[72];
uint8_t cmdLen = 0;

void printConfig() {
  Serial.println(F("CFG_BEGIN"));
  Serial.print(F("CFG,wheelDiameterCm,")); Serial.println(cfg.wheelDiameterCm, 3);
  Serial.print(F("CFG,trackWidthCm,"));    Serial.println(cfg.trackWidthCm, 3);
  Serial.print(F("CFG,cellSizeCm,"));      Serial.println(cfg.cellSizeCm, 2);
  Serial.print(F("CFG,useChangeEdges,"));  Serial.println(cfg.useChangeEdges);
  Serial.print(F("CFG,ticksPerCellFwd,")); Serial.println(cfg.ticksPerCellFwd);
  Serial.print(F("CFG,ticksPerCellRev,")); Serial.println(cfg.ticksPerCellRev);
  Serial.print(F("CFG,ticksTurnLeft90,")); Serial.println(cfg.ticksTurnLeft90);
  Serial.print(F("CFG,ticksTurnRight90,"));Serial.println(cfg.ticksTurnRight90);
  Serial.print(F("CFG,invertLeft,"));      Serial.println(cfg.invertLeft);
  Serial.print(F("CFG,invertRight,"));     Serial.println(cfg.invertRight);
  Serial.print(F("CFG,kpL,"));             Serial.println(cfg.kpL, 4);
  Serial.print(F("CFG,kiL,"));             Serial.println(cfg.kiL, 4);
  Serial.print(F("CFG,kdL,"));             Serial.println(cfg.kdL, 4);
  Serial.print(F("CFG,ffMinL,"));          Serial.println(cfg.ffMinL, 2);
  Serial.print(F("CFG,ffSlopeL,"));        Serial.println(cfg.ffSlopeL, 3);
  Serial.print(F("CFG,kpR,"));             Serial.println(cfg.kpR, 4);
  Serial.print(F("CFG,kiR,"));             Serial.println(cfg.kiR, 4);
  Serial.print(F("CFG,kdR,"));             Serial.println(cfg.kdR, 4);
  Serial.print(F("CFG,ffMinR,"));          Serial.println(cfg.ffMinR, 2);
  Serial.print(F("CFG,ffSlopeR,"));        Serial.println(cfg.ffSlopeR, 3);
  Serial.print(F("CFG,kSync,"));           Serial.println(cfg.kSync, 3);
  Serial.print(F("CFG,cruiseSpeedCmS,"));  Serial.println(cfg.cruiseSpeedCmS, 2);
  Serial.print(F("CFG,revSpeedCmS,"));     Serial.println(cfg.revSpeedCmS, 2);
  Serial.print(F("CFG,turnSpeedCmS,"));    Serial.println(cfg.turnSpeedCmS, 2);
  Serial.print(F("CFG,obsBothCm,"));       Serial.println(cfg.obsBothCm, 2);
  Serial.print(F("CFG,obsSingleCm,"));     Serial.println(cfg.obsSingleCm, 2);
  Serial.print(F("CFG,safetyStopCm,"));    Serial.println(cfg.safetyStopCm, 2);
  Serial.println(F("CFG_END"));
}

bool setConfigKey(const char *key, const char *valStr) {
  float vf = atof(valStr);
  long vi  = atol(valStr);

  if      (strcmp(key, "wheelDiameterCm") == 0)  cfg.wheelDiameterCm  = vf;
  else if (strcmp(key, "trackWidthCm") == 0)     cfg.trackWidthCm     = vf;
  else if (strcmp(key, "cellSizeCm") == 0)       cfg.cellSizeCm       = vf;
  else if (strcmp(key, "useChangeEdges") == 0)   { cfg.useChangeEdges = (vi != 0) ? 1 : 0; RobotHardware::configureEncoderInterrupts(); }
  else if (strcmp(key, "ticksPerCellFwd") == 0)  cfg.ticksPerCellFwd  = static_cast<uint16_t>(vi);
  else if (strcmp(key, "ticksPerCellRev") == 0)  cfg.ticksPerCellRev  = static_cast<uint16_t>(vi);
  else if (strcmp(key, "ticksTurnLeft90") == 0)  cfg.ticksTurnLeft90  = static_cast<uint16_t>(vi);
  else if (strcmp(key, "ticksTurnRight90") == 0) cfg.ticksTurnRight90 = static_cast<uint16_t>(vi);
  else if (strcmp(key, "invertLeft") == 0)       cfg.invertLeft       = (vi != 0) ? 1 : 0;
  else if (strcmp(key, "invertRight") == 0)      cfg.invertRight      = (vi != 0) ? 1 : 0;
  else if (strcmp(key, "kpL") == 0)              cfg.kpL              = vf;
  else if (strcmp(key, "kiL") == 0)              cfg.kiL              = vf;
  else if (strcmp(key, "kdL") == 0)              cfg.kdL              = vf;
  else if (strcmp(key, "ffMinL") == 0)           cfg.ffMinL           = vf;
  else if (strcmp(key, "ffSlopeL") == 0)         cfg.ffSlopeL         = vf;
  else if (strcmp(key, "kpR") == 0)              cfg.kpR              = vf;
  else if (strcmp(key, "kiR") == 0)              cfg.kiR              = vf;
  else if (strcmp(key, "kdR") == 0)              cfg.kdR              = vf;
  else if (strcmp(key, "ffMinR") == 0)           cfg.ffMinR           = vf;
  else if (strcmp(key, "ffSlopeR") == 0)         cfg.ffSlopeR         = vf;
  else if (strcmp(key, "kSync") == 0)            cfg.kSync            = vf;
  else if (strcmp(key, "cruiseSpeedCmS") == 0)   cfg.cruiseSpeedCmS   = vf;
  else if (strcmp(key, "revSpeedCmS") == 0)      cfg.revSpeedCmS      = vf;
  else if (strcmp(key, "turnSpeedCmS") == 0)     cfg.turnSpeedCmS     = vf;
  else if (strcmp(key, "obsBothCm") == 0)        cfg.obsBothCm        = vf;
  else if (strcmp(key, "obsSingleCm") == 0)      cfg.obsSingleCm      = vf;
  else if (strcmp(key, "safetyStopCm") == 0)     cfg.safetyStopCm     = vf;
  else return false;

  return true;
}

void sendSensLine(bool medianMode) {
  float dL = 0.0f, dR = 0.0f;
  if (medianMode) {
    RobotHardware::readBothUltrasonics(dL, dR, 3);
  } else {
    dL = RobotHardware::readUltrasonicOnceCm(0, 10000);
    delay(15);
    dR = RobotHardware::readUltrasonicOnceCm(1, 10000);
  }
  Serial.print(F("SENS,"));
  Serial.print(dL, 2); Serial.print(',');
  Serial.print(dR, 2); Serial.print(',');
  Serial.print(RobotHardware::getPosTicksL()); Serial.print(',');
  Serial.print(RobotHardware::getPosTicksR()); Serial.print(',');
  Serial.println(digitalRead(RobotPins::MODE_PIN));
}

__attribute__((noinline)) void runMotorPulse(int16_t pwmL, int16_t pwmR, uint16_t durMs) {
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
    if (Serial.available()) {
      char c = static_cast<char>(Serial.peek());
      if (c == 'S' || c == 's') break;
    }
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

  Serial.print(F("MOT_DONE,"));
  Serial.print(RobotHardware::getAbsTicksL()); Serial.print(',');
  Serial.print(RobotHardware::getAbsTicksR()); Serial.print(',');
  Serial.print(avgL); Serial.print(',');
  Serial.println(avgR);
}

__attribute__((noinline)) void runPidStepTest(float spL, float spR, uint16_t durMs) {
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
    if (Serial.available()) {
      char c = static_cast<char>(Serial.peek());
      if (c == 'S' || c == 's') break;
    }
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

    Serial.print(F("PID,"));
    Serial.print(now - t0); Serial.print(',');
    Serial.print(spL, 2);   Serial.print(',');
    Serial.print(vL, 2);    Serial.print(',');
    Serial.print(pwmL);     Serial.print(',');
    Serial.print(RobotHardware::getAbsTicksL()); Serial.print(',');
    Serial.print(spR, 2);   Serial.print(',');
    Serial.print(vR, 2);    Serial.print(',');
    Serial.print(pwmR);     Serial.print(',');
    Serial.println(RobotHardware::getAbsTicksR());
  }

  RobotHardware::brakeMotors(45);
  Serial.println(F("PID_DONE"));
}

__attribute__((noinline)) void handleDumpMap() {
  OccupancyMap map;
  GoalStorage goal;
  map.loadFromEeprom();
  loadGoalFromEeprom(goal);
  dumpMapSerial(map, goal);
}

__attribute__((noinline)) void handleTestEeprom() {
  CalibConfig tmpCfg;
  OccupancyMap tmpMap;
  GoalStorage tmpGoal;
  bool okCfg  = loadCalibConfig(tmpCfg);
  bool okMap  = tmpMap.loadFromEeprom();
  bool okGoal = loadGoalFromEeprom(tmpGoal);
  Serial.print(F("EEPROM_STATUS,calib=")); Serial.print(okCfg ? 1 : 0);
  Serial.print(F(",map="));                Serial.print(okMap ? 1 : 0);
  Serial.print(F(",goal="));               Serial.println(okGoal ? 1 : 0);
}

void handleCommand(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  char *tok0 = strtok(line, ",");
  if (!tok0) return;

  if (strcmp(tok0, "PING") == 0) {
    Serial.println(F("PONG,01_DIAGNOSTICO"));
  } else if (strcmp(tok0, "STOP") == 0) {
    streamSens = false;
    RobotHardware::stopMotors();
    Serial.println(F("STOP_OK"));
  } else if (strcmp(tok0, "SENS") == 0) {
    sendSensLine(true);
  } else if (strcmp(tok0, "STREAM_SENS") == 0) {
    char *t1 = strtok(nullptr, ",");
    streamSens = (t1 && atoi(t1) != 0);
    Serial.print(F("STREAM_SENS,"));
    Serial.println(streamSens ? 1 : 0);
  } else if (strcmp(tok0, "MOT") == 0) {
    char *t1 = strtok(nullptr, ",");
    char *t2 = strtok(nullptr, ",");
    char *t3 = strtok(nullptr, ",");
    if (t1 && t2 && t3) {
      runMotorPulse(static_cast<int16_t>(atoi(t1)),
                    static_cast<int16_t>(atoi(t2)),
                    static_cast<uint16_t>(atoi(t3)));
    } else {
      Serial.println(F("ERR,ARGS"));
    }
  } else if (strcmp(tok0, "PID_TEST") == 0) {
    char *t1 = strtok(nullptr, ",");
    char *t2 = strtok(nullptr, ",");
    char *t3 = strtok(nullptr, ",");
    if (t1 && t2 && t3) {
      runPidStepTest(atof(t1), atof(t2), static_cast<uint16_t>(atoi(t3)));
    } else {
      Serial.println(F("ERR,ARGS"));
    }
  } else if (strcmp(tok0, "PRIM") == 0) {
    char *t1 = strtok(nullptr, ",");
    char *t2 = strtok(nullptr, ",");
    bool useSafety = (t2 && atoi(t2) != 0);
    MoveResult res = MOVE_STALLED;
    if (t1) {
      if (t1[0] == 'F' || t1[0] == 'f')      res = MotionPrimitives::moveForwardCell(cfg, useSafety);
      else if (t1[0] == 'B' || t1[0] == 'b') res = MotionPrimitives::moveBackwardCell(cfg);
      else if (t1[0] == 'L' || t1[0] == 'l') res = MotionPrimitives::turnLeft90(cfg);
      else if (t1[0] == 'R' || t1[0] == 'r') res = MotionPrimitives::turnRight90(cfg);
    }
    Serial.print(F("PRIM_DONE,"));
    Serial.print(static_cast<uint8_t>(res)); Serial.print(',');
    Serial.print(RobotHardware::getAbsTicksL()); Serial.print(',');
    Serial.println(RobotHardware::getAbsTicksR());
  } else if (strcmp(tok0, "GET_CFG") == 0) {
    printConfig();
  } else if (strcmp(tok0, "SET_CFG") == 0) {
    char *k = strtok(nullptr, ",");
    char *v = strtok(nullptr, ",");
    if (k && v && setConfigKey(k, v)) {
      Serial.print(F("SET_OK,"));
      Serial.println(k);
    } else {
      Serial.println(F("ERR,CFG_KEY"));
    }
  } else if (strcmp(tok0, "SAVE_CFG") == 0) {
    saveCalibConfig(cfg);
    Serial.println(F("SAVE_CFG_OK"));
  } else if (strcmp(tok0, "RESET_CFG") == 0) {
    resetCalibDefaults(cfg);
    saveCalibConfig(cfg);
    RobotHardware::configureEncoderInterrupts();
    Serial.println(F("RESET_CFG_OK"));
  } else if (strcmp(tok0, "DUMP_MAP") == 0) {
    handleDumpMap();
  } else if (strcmp(tok0, "TEST_EEPROM") == 0) {
    handleTestEeprom();
  } else if (strcmp(tok0, "RESET_TICKS") == 0) {
    RobotHardware::resetAllPositions();
    Serial.println(F("RESET_TICKS_OK"));
  } else {
    Serial.print(F("ERR,UNKNOWN,"));
    Serial.println(tok0);
  }
}

void setup() {
  Serial.begin(115200);
  loadCalibConfig(cfg);
  RobotHardware::begin(cfg);
  Serial.println(F("READY,01_DIAGNOSTICO"));
}

void loop() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      handleCommand(cmdBuf);
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }

  if (streamSens && (millis() - lastStreamMs >= 100)) {
    lastStreamMs = millis();
    sendSensLine(false);
  }
}
