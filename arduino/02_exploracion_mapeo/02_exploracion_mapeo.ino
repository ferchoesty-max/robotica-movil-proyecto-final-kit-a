/*
 * 02_exploracion_mapeo.ino
 * Exploracion autonoma completa de entorno desconocido (<= 3x3 m^2),
 * mapeo deterministico en rejilla de ocupacion 4-vecinos y guardado en EEPROM.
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

uint8_t curX = START_X;
uint8_t curY = START_Y;
uint8_t curDir = START_DIR;
bool pcSerialMode = false;

char cmdBuf[48];
uint8_t cmdLen = 0;

bool senseNeighborDir(uint8_t targetDir, uint16_t &movesExecuted) {
  int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[targetDir];
  int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[targetDir];
  if (!occMap.withinArenaSpan(nx, ny, cfg.cellSizeCm)) {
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

  // No sobrescribir una celda ya visitada como ocupada por ruido puntual
  if (occMap.getCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny)) != CELL_VISITED) {
    occMap.setCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny), st);
  }

  Serial.print(F("SENSE,"));
  Serial.print(nx); Serial.print(',');
  Serial.print(ny); Serial.print(',');
  Serial.print(dL, 1); Serial.print(',');
  Serial.print(dR, 1); Serial.print(',');
  Serial.println(blocked ? F("OCC") : F("FREE"));
  return true;
}

bool tryAdvanceForward(uint16_t &movesExecuted) {
  int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[curDir];
  int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[curDir];
  if (!occMap.withinArenaSpan(nx, ny, cfg.cellSizeCm)) return false;

  MoveResult mr = MotionPrimitives::moveForwardCell(cfg, true);
  if (mr == MOVE_OK) {
    movesExecuted++;
    curX = static_cast<uint8_t>(nx);
    curY = static_cast<uint8_t>(ny);
    occMap.setCell(curX, curY, CELL_VISITED);
    Serial.print(F("STEP,"));
    Serial.print(curX); Serial.print(',');
    Serial.print(curY); Serial.print(',');
    Serial.println(curDir);
    return true;
  }
  if (mr == MOVE_BLOCKED) {
    occMap.setCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny), CELL_OCCUPIED);
    Serial.print(F("BLOCKED,"));
    Serial.print(nx); Serial.print(',');
    Serial.println(ny);
    return false;
  }
  // MOVE_STALLED
  return false;
}

void runAutonomousExploration() {
  Serial.println(F("EXPLORE_START"));
  occMap.clear(static_cast<uint16_t>(cfg.cellSizeCm * 10.0f + 0.5f));
  curX = START_X;
  curY = START_Y;
  curDir = START_DIR;
  uint16_t movesExecuted = 0;

  while (true) {
    if (RobotHardware::isForcePcModePin()) {
      RobotHardware::stopMotors();
      Serial.println(F("EXPLORE_PAUSED_D8"));
      break;
    }
    if (Serial.available()) {
      char c = static_cast<char>(Serial.peek());
      if (c == 'S' || c == 's') {
        RobotHardware::stopMotors();
        Serial.println(F("EXPLORE_STOPPED_SERIAL"));
        break;
      }
    }

    // 1) Sensar frente si aun es UNKNOWN dentro del limite 3x3m
    int16_t fx = static_cast<int16_t>(curX) + PathPlanner::DX[curDir];
    int16_t fy = static_cast<int16_t>(curY) + PathPlanner::DY[curDir];
    if (occMap.withinArenaSpan(fx, fy, cfg.cellSizeCm) &&
        occMap.getCell(static_cast<uint8_t>(fx), static_cast<uint8_t>(fy)) == CELL_UNKNOWN) {
      if (!senseNeighborDir(curDir, movesExecuted)) {
        Serial.println(F("EXPLORE_ABORT_STALL"));
        return; // No sobrescribir EEPROM si se atasco/bateria apagada
      }
    }

    // 2) Preferencia snake: si el frente esta FREE (no visitado), avanzar directo (0 giros)
    if (occMap.withinArenaSpan(fx, fy, cfg.cellSizeCm) &&
        occMap.getCell(static_cast<uint8_t>(fx), static_cast<uint8_t>(fy)) == CELL_FREE) {
      MoveResult mr = MotionPrimitives::moveForwardCell(cfg, true);
      if (mr == MOVE_STALLED) {
        if (movesExecuted == 0) {
          Serial.println(F("EXPLORE_ABORT_STALL"));
          return;
        }
        break;
      } else if (mr == MOVE_BLOCKED) {
        occMap.setCell(static_cast<uint8_t>(fx), static_cast<uint8_t>(fy), CELL_OCCUPIED);
        continue;
      } else {
        movesExecuted++;
        curX = static_cast<uint8_t>(fx);
        curY = static_cast<uint8_t>(fy);
        occMap.setCell(curX, curY, CELL_VISITED);
        Serial.print(F("STEP,")); Serial.print(curX); Serial.print(',');
        Serial.print(curY); Serial.print(','); Serial.println(curDir);
        delay(80);
        continue;
      }
    }

    // 3) Verificar vecinos laterales/trasero locales que sigan en CELL_UNKNOWN
    bool sensedLocal = false;
    const uint8_t order[3] = {
      static_cast<uint8_t>((curDir + 1) & 0x03), // Derecha
      static_cast<uint8_t>((curDir + 3) & 0x03), // Izquierda
      static_cast<uint8_t>((curDir + 2) & 0x03)  // Atras
    };
    for (uint8_t i = 0; i < 3; ++i) {
      uint8_t d = order[i];
      int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[d];
      int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[d];
      if (occMap.withinArenaSpan(nx, ny, cfg.cellSizeCm) &&
          occMap.getCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny)) == CELL_UNKNOWN) {
        if (!senseNeighborDir(d, movesExecuted)) {
          if (movesExecuted == 0) {
            Serial.println(F("EXPLORE_ABORT_STALL"));
            return;
          }
          sensedLocal = false;
          break;
        }
        sensedLocal = true;
        break;
      }
    }
    if (sensedLocal) {
      delay(60);
      continue;
    }

    // 4) Buscar vecino inmediato FREE para entrar sin BFS
    bool movedAdjacent = false;
    for (uint8_t i = 0; i < 3; ++i) {
      uint8_t d = order[i];
      int16_t nx = static_cast<int16_t>(curX) + PathPlanner::DX[d];
      int16_t ny = static_cast<int16_t>(curY) + PathPlanner::DY[d];
      if (occMap.withinArenaSpan(nx, ny, cfg.cellSizeCm) &&
          occMap.getCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny)) == CELL_FREE) {
        if (MotionPrimitives::turnToDir(curDir, d, cfg) == MOVE_STALLED) {
          if (movesExecuted == 0) { Serial.println(F("EXPLORE_ABORT_STALL")); return; }
          break;
        }
        movesExecuted++;
        delay(80);
        tryAdvanceForward(movesExecuted);
        movedAdjacent = true;
        break;
      }
    }
    if (movedAdjacent) {
      delay(60);
      continue;
    }

    // 5) BFS hacia la frontera mas cercana (CELL_FREE o CELL_VISITED con vecino UNKNOWN)
    uint8_t tx = 0, ty = 0;
    uint8_t dirs[128];
    uint8_t pathLen = 0;
    bool hasFrontier = PathPlanner::findNearestFrontier(
      occMap, occMap.cellMm, curX, curY, curDir, tx, ty, dirs, sizeof(dirs), pathLen);

    if (!hasFrontier || pathLen == 0) {
      break; // Todas las celdas alcanzables fueron visitadas y sensadas
    }

    bool stalled = false;
    for (uint8_t s = 0; s < pathLen; ++s) {
      uint8_t nextDir = dirs[s];
      if (curDir != nextDir) {
        if (MotionPrimitives::turnToDir(curDir, nextDir, cfg) == MOVE_STALLED) {
          stalled = true;
          break;
        }
        movesExecuted++;
        delay(70);
      }
      int16_t sx = static_cast<int16_t>(curX) + PathPlanner::DX[curDir];
      int16_t sy = static_cast<int16_t>(curY) + PathPlanner::DY[curDir];
      MoveResult mr = MotionPrimitives::moveForwardCell(cfg, true);
      if (mr == MOVE_STALLED) {
        stalled = true;
        break;
      }
      if (mr == MOVE_BLOCKED) {
        occMap.setCell(static_cast<uint8_t>(sx), static_cast<uint8_t>(sy), CELL_OCCUPIED);
        break; // Replanificar frontera
      }
      movesExecuted++;
      curX = static_cast<uint8_t>(sx);
      curY = static_cast<uint8_t>(sy);
      occMap.setCell(curX, curY, CELL_VISITED);
      Serial.print(F("STEP,")); Serial.print(curX); Serial.print(',');
      Serial.print(curY); Serial.print(','); Serial.println(curDir);
      delay(60);
    }
    if (stalled) {
      if (movesExecuted == 0) {
        Serial.println(F("EXPLORE_ABORT_STALL"));
        return;
      }
      break;
    }
  }

  if (movesExecuted > 0) {
    occMap.saveToEeprom();
    Serial.println(F("EXPLORE_DONE,SAVED"));
  } else {
    Serial.println(F("EXPLORE_ABORT_NO_MOVES"));
  }
}

void handleCommand(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  if (strcmp(line, "PING") == 0) {
    Serial.println(F("PONG,02_EXPLORACION"));
  } else if (strcmp(line, "DUMP_MAP") == 0) {
    occMap.loadFromEeprom();
    loadGoalFromEeprom(goalStore);
    dumpMapSerial(occMap, goalStore);
  } else if (strcmp(line, "START_EXPLORE") == 0) {
    runAutonomousExploration();
  } else if (strcmp(line, "CLEAR_MAP") == 0) {
    occMap.clear(static_cast<uint16_t>(cfg.cellSizeCm * 10.0f + 0.5f));
    occMap.saveToEeprom();
    Serial.println(F("CLEAR_MAP_OK"));
  } else if (strcmp(line, "SENS") == 0) {
    float dL = 0.0f, dR = 0.0f;
    RobotHardware::readBothUltrasonics(dL, dR, 3);
    Serial.print(F("SENS,")); Serial.print(dL, 2); Serial.print(','); Serial.println(dR, 2);
  } else {
    Serial.print(F("ERR,UNKNOWN,"));
    Serial.println(line);
  }
}

void setup() {
  Serial.begin(115200);
  loadCalibConfig(cfg);
  RobotHardware::begin(cfg);
  occMap.loadFromEeprom();
  loadGoalFromEeprom(goalStore);
  Serial.println(F("READY,02_EXPLORACION"));

  // Guardia segura de arranque (4 segundos) para permitir conexion USB sin mover ruedas
  uint32_t t0 = millis();
  while (millis() - t0 < 4000UL) {
    if (RobotHardware::isForcePcModePin() || Serial.available() > 0) {
      pcSerialMode = true;
      break;
    }
    delay(20);
  }

  if (!pcSerialMode) {
    runAutonomousExploration();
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
