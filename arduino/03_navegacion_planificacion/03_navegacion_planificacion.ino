/*
 * 03_navegacion_planificacion.ino
 * Carga mapa de rejilla y destino desde EEPROM, planifica ruta de costo minimo
 * sin colisiones (BFS 4-vecinos) y ejecuta la navegacion autonoma.
 * Baudrate: 115200 8N1
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <RobotConfig.h>
#include <RobotHardware.h>
#include <WheelPID.h>
#include <MotionPrimitives.h>
#include <OccupancyMap.h>
#include <PathPlanner.h>

CalibConfig cfg;
OccupancyMap occMap;
GoalStorage goalStore;
bool pcSerialMode = false;

char cmdBuf[48];
uint8_t cmdLen = 0;

void printPlanResult(PlanResult res, const uint8_t *dirs, uint8_t len) {
  if (res == PLAN_OK) {
    Serial.print(F("PATH_OK,"));
    Serial.print(len);
    uint8_t px = occMap.startX;
    uint8_t py = occMap.startY;
    Serial.print(',');
    Serial.print(px); Serial.print(':'); Serial.print(py);
    for (uint8_t i = 0; i < len; ++i) {
      px = static_cast<uint8_t>(static_cast<int16_t>(px) + PathPlanner::DX[dirs[i]]);
      py = static_cast<uint8_t>(static_cast<int16_t>(py) + PathPlanner::DY[dirs[i]]);
      Serial.print(',');
      Serial.print(px); Serial.print(':'); Serial.print(py);
    }
    Serial.println();
  } else {
    Serial.print(F("PATH_UNREACHABLE,"));
    if (res == PLAN_UNREACHABLE_OCCUPIED)     Serial.println(F("OCCUPIED"));
    else if (res == PLAN_UNREACHABLE_UNKNOWN) Serial.println(F("UNKNOWN"));
    else if (res == PLAN_OUT_OF_BOUNDS)       Serial.println(F("OUT_OF_BOUNDS"));
    else if (res == PLAN_PATH_TOO_LONG)       Serial.println(F("PATH_TOO_LONG"));
    else                                      Serial.println(F("NO_PATH"));
  }
}

void runNavigation() {
  if (!occMap.valid) {
    Serial.println(F("NAV_ABORT,NO_VALID_MAP"));
    return;
  }
  if (!goalStore.valid) {
    Serial.println(F("NAV_ABORT,NO_GOAL_SET"));
    return;
  }

  uint8_t dirs[128];
  uint8_t len = 0;
  PlanResult res = PathPlanner::planPath(
    occMap, occMap.startX, occMap.startY, occMap.startDir,
    goalStore.goalX, goalStore.goalY, dirs, sizeof(dirs), len);

  printPlanResult(res, dirs, len);
  if (res != PLAN_OK) return;

  Serial.println(F("NAV_START"));
  uint8_t curX   = occMap.startX;
  uint8_t curY   = occMap.startY;
  uint8_t curDir = occMap.startDir;

  for (uint8_t i = 0; i < len; ++i) {
    if (RobotHardware::isForcePcModePin()) {
      RobotHardware::stopMotors();
      Serial.println(F("NAV_PAUSED_D8"));
      return;
    }

    uint8_t nextDir = dirs[i];
    if (curDir != nextDir) {
      MoveResult tr = MotionPrimitives::turnToDir(curDir, nextDir, cfg);
      if (tr == MOVE_STALLED) {
        Serial.println(F("NAV_ABORT,STALLED"));
        return;
      }
      delay(80);
    }

    MoveResult mr = MotionPrimitives::moveForwardCell(cfg, true);
    if (mr == MOVE_STALLED) {
      Serial.println(F("NAV_ABORT,STALLED"));
      return;
    }
    if (mr == MOVE_BLOCKED) {
      Serial.println(F("NAV_ABORT,OBSTACLE_UNEXPECTED"));
      return;
    }

    curX = static_cast<uint8_t>(static_cast<int16_t>(curX) + PathPlanner::DX[curDir]);
    curY = static_cast<uint8_t>(static_cast<int16_t>(curY) + PathPlanner::DY[curDir]);
    Serial.print(F("NAV_STEP,"));
    Serial.print(curX); Serial.print(',');
    Serial.print(curY); Serial.print(',');
    Serial.println(curDir);
    delay(70);
  }

  Serial.print(F("NAV_ARRIVED,"));
  Serial.print(curX); Serial.print(',');
  Serial.println(curY);
}

void handleCommand(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  char *tok0 = strtok(line, ",");
  if (!tok0) return;

  if (strcmp(tok0, "PING") == 0) {
    Serial.println(F("PONG,03_NAVEGACION"));
  } else if (strcmp(tok0, "DUMP_MAP") == 0) {
    occMap.loadFromEeprom();
    loadGoalFromEeprom(goalStore);
    dumpMapSerial(occMap, goalStore);
  } else if (strcmp(tok0, "SET_GOAL") == 0) {
    char *tx = strtok(nullptr, ",");
    char *ty = strtok(nullptr, ",");
    if (!tx || !ty) {
      Serial.println(F("ERR,ARGS"));
      return;
    }
    int16_t gx = atoi(tx);
    int16_t gy = atoi(ty);
    if (!occMap.inBounds(gx, gy)) {
      Serial.println(F("PATH_UNREACHABLE,OUT_OF_BOUNDS"));
      return;
    }
    goalStore.goalX = static_cast<uint8_t>(gx);
    goalStore.goalY = static_cast<uint8_t>(gy);
    goalStore.valid = 1;
    saveGoalToEeprom(goalStore);

    uint8_t dirs[128];
    uint8_t len = 0;
    PlanResult res = PathPlanner::planPath(
      occMap, occMap.startX, occMap.startY, occMap.startDir,
      goalStore.goalX, goalStore.goalY, dirs, sizeof(dirs), len);
    printPlanResult(res, dirs, len);
  } else if (strcmp(tok0, "PLAN") == 0) {
    if (!occMap.valid) {
      Serial.println(F("PATH_UNREACHABLE,NO_VALID_MAP"));
      return;
    }
    if (!goalStore.valid) {
      Serial.println(F("PATH_UNREACHABLE,NO_GOAL"));
      return;
    }
    uint8_t dirs[128];
    uint8_t len = 0;
    PlanResult res = PathPlanner::planPath(
      occMap, occMap.startX, occMap.startY, occMap.startDir,
      goalStore.goalX, goalStore.goalY, dirs, sizeof(dirs), len);
    printPlanResult(res, dirs, len);
  } else if (strcmp(tok0, "RUN_NAV") == 0) {
    runNavigation();
  } else {
    Serial.print(F("ERR,UNKNOWN,"));
    Serial.println(tok0);
  }
}

void setup() {
  Serial.begin(115200);
  loadCalibConfig(cfg);
  RobotHardware::begin(cfg);
  occMap.loadFromEeprom();
  loadGoalFromEeprom(goalStore);
  Serial.println(F("READY,03_NAVEGACION"));

  // Guardia segura de arranque (4 segundos)
  uint32_t t0 = millis();
  while (millis() - t0 < 4000UL) {
    if (RobotHardware::isForcePcModePin() || Serial.available() > 0) {
      pcSerialMode = true;
      break;
    }
    delay(20);
  }

  if (!pcSerialMode) {
    runNavigation();
    pcSerialMode = true;
  } else {
    Serial.println(F("MODE,PC_SERIAL"));
  }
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
}
