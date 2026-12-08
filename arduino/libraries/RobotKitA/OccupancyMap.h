#ifndef OCCUPANCY_MAP_H
#define OCCUPANCY_MAP_H

#include <Arduino.h>
#include <EEPROM.h>
#include "RobotConfig.h"

// ============================================================================
// Mapa deterministico de ocupacion en rejilla 21x21 y persistencia en EEPROM
// ============================================================================
constexpr uint8_t  GRID_W      = 21;
constexpr uint8_t  GRID_H      = 21;
constexpr uint16_t GRID_CELLS  = GRID_W * GRID_H;      // 441 celdas totales
constexpr uint16_t MAP_BYTES   = (GRID_CELLS + 3) / 4; // 111 bytes (empaquetado 2 bits/celda)

// Pose inicial centrada en la rejilla para permitir exploracion en cualquier cuadrante
constexpr uint8_t  START_X     = 10;
constexpr uint8_t  START_Y     = 10;
constexpr uint8_t  START_DIR   = 0; // 0=N(+Y), 1=E(+X), 2=S(-Y), 3=O(-X)

constexpr uint16_t MAP_MAGIC   = 0x4D41; // 'MA'
constexpr uint16_t GOAL_MAGIC  = 0x474F; // 'GO'

// Estados posibles por celda (codificados en 2 bits)
enum CellState : uint8_t {
  CELL_UNKNOWN  = 0,
  CELL_FREE     = 1,
  CELL_OCCUPIED = 2,
  CELL_VISITED  = 3
};

// Bloque persistente de coordenada destino (EEPROM @ 0x140)
struct GoalStorage {
  uint16_t magic;
  uint8_t  goalX;
  uint8_t  goalY;
  uint8_t  valid;
  uint8_t  crc;
};

// Rejilla compacta en RAM/EEPROM con caja envolvente (bounding box) y CRC-8
struct OccupancyMap {
  uint16_t magic;
  uint8_t  width;
  uint8_t  height;
  uint16_t cellMm;
  uint8_t  startX;
  uint8_t  startY;
  uint8_t  startDir;
  uint8_t  minX;
  uint8_t  maxX;
  uint8_t  minY;
  uint8_t  maxY;
  uint8_t  valid;
  uint8_t  cells[MAP_BYTES];
  uint8_t  crc;

  // Reinicia el mapa marcando unicamente la celda inicial (10,10) como visitada
  void clear(uint16_t cellSizeMm = 300) {
    magic    = MAP_MAGIC;
    width    = GRID_W;
    height   = GRID_H;
    cellMm   = cellSizeMm;
    startX   = START_X;
    startY   = START_Y;
    startDir = START_DIR;
    minX     = START_X;
    maxX     = START_X;
    minY     = START_Y;
    maxY     = START_Y;
    valid    = 0;
    memset(cells, 0, sizeof(cells));
    setCell(START_X, START_Y, CELL_VISITED);
    crc = 0;
  }

  bool inBounds(int16_t x, int16_t y) const {
    return (x >= 0 && x < static_cast<int16_t>(width) &&
            y >= 0 && y < static_cast<int16_t>(height));
  }

  // Lee los 2 bits correspondientes a la celda (x, y); fuera de rango se trata como ocupada
  CellState getCell(uint8_t x, uint8_t y) const {
    if (!inBounds(x, y)) return CELL_OCCUPIED;
    uint16_t idx = static_cast<uint16_t>(y) * width + x;
    uint8_t b = cells[idx >> 2];
    uint8_t shift = (idx & 0x03) * 2;
    return static_cast<CellState>((b >> shift) & 0x03);
  }

  // Escribe los 2 bits de estado y expande el bounding box conocido de la arena
  void setCell(uint8_t x, uint8_t y, CellState st) {
    if (!inBounds(x, y)) return;
    uint16_t idx = static_cast<uint16_t>(y) * width + x;
    uint8_t &b = cells[idx >> 2];
    uint8_t shift = (idx & 0x03) * 2;
    b = (b & ~(0x03 << shift)) | ((static_cast<uint8_t>(st) & 0x03) << shift);
    if (st != CELL_UNKNOWN) {
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
  }

  bool isTraversable(uint8_t x, uint8_t y) const {
    CellState s = getCell(x, y);
    return (s == CELL_FREE || s == CELL_VISITED);
  }

  // Enforza limite maximo del entorno (por defecto 2x2 m^2 = 200 cm / cellSizeCm)
  bool withinArenaSpan(int16_t nx, int16_t ny, float cellSizeCm, uint16_t arenaMaxCm = 200) const {
    if (!inBounds(nx, ny)) return false;
    uint8_t maxSpan = static_cast<uint8_t>(static_cast<float>(arenaMaxCm) / cellSizeCm);
    if (maxSpan < 3) maxSpan = 3;
    if (maxSpan > GRID_W) maxSpan = GRID_W;
    uint8_t nMinX = (nx < minX) ? static_cast<uint8_t>(nx) : minX;
    uint8_t nMaxX = (nx > maxX) ? static_cast<uint8_t>(nx) : maxX;
    uint8_t nMinY = (ny < minY) ? static_cast<uint8_t>(ny) : minY;
    uint8_t nMaxY = (ny > maxY) ? static_cast<uint8_t>(ny) : maxY;
    if ((nMaxX - nMinX + 1) > maxSpan) return false;
    if ((nMaxY - nMinY + 1) > maxSpan) return false;
    return true;
  }

  // Escribe la estructura completa del mapa en EEPROM (0x080) con su CRC-8
  void saveToEeprom() {
    magic = MAP_MAGIC;
    valid = 1;
    crc = computeCrc8(reinterpret_cast<const uint8_t *>(this), sizeof(OccupancyMap) - 1);
    const uint8_t *raw = reinterpret_cast<const uint8_t *>(this);
    for (size_t i = 0; i < sizeof(OccupancyMap); ++i) {
      EEPROM.update(EepromAddr::MAP + static_cast<int>(i), raw[i]);
    }
  }

  // Carga el mapa desde EEPROM validando firma, dimensiones, bandera valid y CRC-8
  bool loadFromEeprom() {
    EEPROM.get(EepromAddr::MAP, *this);
    if (magic != MAP_MAGIC || width != GRID_W || height != GRID_H || valid != 1) {
      clear(300);
      return false;
    }
    uint8_t expected = computeCrc8(reinterpret_cast<const uint8_t *>(this), sizeof(OccupancyMap) - 1);
    if (crc != expected) {
      clear(300);
      return false;
    }
    return true;
  }
};

inline void resetGoalDefaults(GoalStorage &g) {
  g.magic = GOAL_MAGIC;
  g.goalX = START_X;
  g.goalY = START_Y;
  g.valid = 0;
  g.crc   = computeCrc8(reinterpret_cast<const uint8_t *>(&g), sizeof(GoalStorage) - 1);
}

inline void saveGoalToEeprom(GoalStorage &g) {
  g.magic = GOAL_MAGIC;
  g.crc   = computeCrc8(reinterpret_cast<const uint8_t *>(&g), sizeof(GoalStorage) - 1);
  EEPROM.put(EepromAddr::GOAL, g);
}

inline bool loadGoalFromEeprom(GoalStorage &g) {
  EEPROM.get(EepromAddr::GOAL, g);
  if (g.magic != GOAL_MAGIC) {
    resetGoalDefaults(g);
    return false;
  }
  uint8_t expected = computeCrc8(reinterpret_cast<const uint8_t *>(&g), sizeof(GoalStorage) - 1);
  if (g.crc != expected) {
    resetGoalDefaults(g);
    return false;
  }
  return true;
}

// Envia el mapa completo por Stream (USB o Bluetooth) con protocolo MAP_BEGIN..MAP_END
inline void dumpMapStream(Stream &out, const OccupancyMap &map, const GoalStorage &goal) {
  out.println(F("MAP_BEGIN"));
  out.print(F("MAP_META,"));
  out.print(map.width);    out.print(',');
  out.print(map.height);   out.print(',');
  out.print(map.cellMm);   out.print(',');
  out.print(map.startX);   out.print(',');
  out.print(map.startY);   out.print(',');
  out.print(map.startDir); out.print(',');
  out.print(map.minX);     out.print(',');
  out.print(map.maxX);     out.print(',');
  out.print(map.minY);     out.print(',');
  out.print(map.maxY);     out.print(',');
  out.println(map.valid);

  out.print(F("MAP_GOAL,"));
  out.print(goal.valid); out.print(',');
  out.print(goal.goalX); out.print(',');
  out.println(goal.goalY);

  for (uint8_t y = 0; y < map.height; ++y) {
    out.print(F("MAP_ROW,"));
    out.print(y);
    out.print(',');
    for (uint8_t x = 0; x < map.width; ++x) {
      CellState s = map.getCell(x, y);
      char c = '?';
      if (s == CELL_FREE)     c = '.';
      else if (s == CELL_OCCUPIED) c = '#';
      else if (s == CELL_VISITED)  c = 'V';
      out.print(c);
    }
    out.println();
  }
  out.println(F("MAP_END"));
}

inline void dumpMapSerial(const OccupancyMap &map, const GoalStorage &goal) {
  dumpMapStream(Serial, map, goal);
}

#endif // OCCUPANCY_MAP_H
