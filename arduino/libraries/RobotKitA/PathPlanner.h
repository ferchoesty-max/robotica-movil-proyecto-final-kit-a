#ifndef PATH_PLANNER_H
#define PATH_PLANNER_H

#include <Arduino.h>
#include "OccupancyMap.h"

// Codigos de estado retornados por el planificador de rutas
enum PlanResult : uint8_t {
  PLAN_OK                   = 0,
  PLAN_UNREACHABLE_OCCUPIED = 1,
  PLAN_UNREACHABLE_UNKNOWN  = 2,
  PLAN_UNREACHABLE_NO_PATH  = 3,
  PLAN_OUT_OF_BOUNDS        = 4,
  PLAN_PATH_TOO_LONG        = 5
};

// ============================================================================
// Planificador A* y buscador de fronteras con arreglos compactos para AVR
// ============================================================================
namespace PathPlanner {

// Desplazamientos para dirs 0=N(+Y), 1=E(+X), 2=S(-Y), 3=O(-X)
constexpr int8_t DX[4] = {  0,  1,  0, -1 };
constexpr int8_t DY[4] = {  1,  0, -1,  0 };

inline uint16_t packXY(uint8_t x, uint8_t y) {
  return static_cast<uint16_t>(y) * GRID_W + x;
}

inline void unpackXY(uint16_t idx, uint8_t &x, uint8_t &y) {
  y = static_cast<uint8_t>(idx / GRID_W);
  x = static_cast<uint8_t>(idx % GRID_W);
}

// Nucleo A* compartido (4-vecinos, costo por paso=2, penalizacion por giro=1).
// frontierMode=false: A* con heuristica Manhattan hacia (gx, gy).
// frontierMode=true: Dijkstra (h=0) hacia la celda frontera mas cercana.
__attribute__((noinline)) inline PlanResult astarCore(
    const OccupancyMap &map, uint16_t cellSizeMm,
    uint8_t sx, uint8_t sy, uint8_t startDir,
    bool frontierMode, uint8_t gx, uint8_t gy,
    uint8_t &foundX, uint8_t &foundY,
    uint8_t *outDirs, uint8_t maxSteps, uint8_t &outLen,
    uint16_t arenaMaxCm = 200) {
  outLen = 0;
  if (!map.inBounds(sx, sy)) return PLAN_OUT_OF_BOUNDS;

  if (!frontierMode) {
    if (!map.inBounds(gx, gy)) return PLAN_OUT_OF_BOUNDS;
    CellState gs = map.getCell(gx, gy);
    if (gs == CELL_OCCUPIED) return PLAN_UNREACHABLE_OCCUPIED;
    if (gs == CELL_UNKNOWN)  return PLAN_UNREACHABLE_UNKNOWN;
    if (!map.isTraversable(sx, sy)) return PLAN_UNREACHABLE_NO_PATH;
    if (sx == gx && sy == gy) {
      foundX = gx;
      foundY = gy;
      return PLAN_OK;
    }
  } else {
    if (!map.isTraversable(sx, sy)) return PLAN_UNREACHABLE_NO_PATH;
  }

  float cellSizeCm = static_cast<float>(cellSizeMm) * 0.1f;

  // Arreglos locales en pila (~664 bytes): evita fragmentacion de heap en ATmega328P
  uint8_t gScore[GRID_CELLS]; // 441 bytes (0xFF = infinito)
  uint8_t open[56];           // Bitset de frontera abierta: 441 bits -> 56 bytes
  uint8_t closed[56];         // Bitset de nodos cerrados:   441 bits -> 56 bytes
  uint8_t parentDir[111];     // Direccion de llegada empaquetada a 2 bits/celda -> 111 bytes

  memset(gScore, 0xFF, sizeof(gScore));
  memset(open, 0, sizeof(open));
  memset(closed, 0, sizeof(closed));
  memset(parentDir, 0, sizeof(parentDir));

  uint16_t startIdx  = packXY(sx, sy);
  uint16_t targetIdx = packXY(gx, gy);
  gScore[startIdx] = 0;
  open[startIdx >> 3] |= (1 << (startIdx & 7));

  bool found = false;
  uint16_t goalIdx = startIdx;

  while (true) {
    uint16_t bestIdx = 0xFFFF;
    uint16_t bestF   = 0xFFFF;
    uint16_t bestH   = 0xFFFF;

    // Selecciona el nodo en open con menor f = g + h (desempate por menor h)
    for (uint8_t b = 0; b < sizeof(open); ++b) {
      uint8_t mask = open[b];
      if (mask == 0) continue;
      for (uint8_t bit = 0; bit < 8; ++bit) {
        if ((mask & (1 << bit)) == 0) continue;
        uint16_t idx = (static_cast<uint16_t>(b) << 3) | bit;
        if (idx >= GRID_CELLS) break;

        uint16_t h = 0;
        if (!frontierMode) {
          uint8_t cx, cy;
          unpackXY(idx, cx, cy);
          int16_t mdx = static_cast<int16_t>(cx) - static_cast<int16_t>(gx);
          int16_t mdy = static_cast<int16_t>(cy) - static_cast<int16_t>(gy);
          if (mdx < 0) mdx = -mdx;
          if (mdy < 0) mdy = -mdy;
          // Heuristica Manhattan escalada por costo minimo de paso (2): nunca sobreestima
          h = static_cast<uint16_t>(2 * (mdx + mdy));
        }

        uint16_t f = static_cast<uint16_t>(gScore[idx]) + h;
        if (f < bestF || (f == bestF && h < bestH)) {
          bestF   = f;
          bestH   = h;
          bestIdx = idx;
        }
      }
    }

    if (bestIdx == 0xFFFF) break;

    open[bestIdx >> 3] &= ~(1 << (bestIdx & 7));
    closed[bestIdx >> 3] |= (1 << (bestIdx & 7));

    if (!frontierMode) {
      if (bestIdx == targetIdx) {
        goalIdx = bestIdx;
        found = true;
        break;
      }
    } else if (bestIdx != startIdx) {
      // En modo frontera, acepta celdas FREE o VISITED con algun vecino UNKNOWN en arena
      uint8_t cx, cy;
      unpackXY(bestIdx, cx, cy);
      CellState st = map.getCell(cx, cy);
      bool isFrontier = (st == CELL_FREE);
      if (!isFrontier && st == CELL_VISITED) {
        for (uint8_t d = 0; d < 4; ++d) {
          int16_t nx = static_cast<int16_t>(cx) + DX[d];
          int16_t ny = static_cast<int16_t>(cy) + DY[d];
          if (map.withinArenaSpan(nx, ny, cellSizeCm, arenaMaxCm) &&
              map.getCell(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny)) == CELL_UNKNOWN) {
            isFrontier = true;
            break;
          }
        }
      }
      if (isFrontier) {
        goalIdx = bestIdx;
        found = true;
        break;
      }
    }

    uint8_t cx, cy;
    unpackXY(bestIdx, cx, cy);

    // Recupera orientacion de entrada al nodo para penalizar cambios de direccion
    uint8_t inDir = startDir;
    if (bestIdx != startIdx) {
      inDir = (parentDir[bestIdx >> 2] >> ((bestIdx & 3) * 2)) & 0x03;
    }

    for (uint8_t d = 0; d < 4; ++d) {
      int16_t nx = static_cast<int16_t>(cx) + DX[d];
      int16_t ny = static_cast<int16_t>(cy) + DY[d];
      if (!map.inBounds(nx, ny)) continue;
      if (!map.isTraversable(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny))) continue;

      uint16_t nIdx = packXY(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny));
      if (closed[nIdx >> 3] & (1 << (nIdx & 7))) continue;

      // Costo de transicion: 2 por avanzar una celda + 1 si requiere girar
      uint16_t candG = static_cast<uint16_t>(gScore[bestIdx]) + 2U + ((d != inDir) ? 1U : 0U);
      if (candG >= 255U) continue;

      if (static_cast<uint8_t>(candG) < gScore[nIdx]) {
        gScore[nIdx] = static_cast<uint8_t>(candG);
        uint8_t &pb = parentDir[nIdx >> 2];
        uint8_t sh = (nIdx & 3) * 2;
        pb = (pb & ~(0x03 << sh)) | ((d & 0x03) << sh);
        open[nIdx >> 3] |= (1 << (nIdx & 7));
      }
    }
  }

  if (!found) return PLAN_UNREACHABLE_NO_PATH;
  unpackXY(goalIdx, foundX, foundY);

  // Reconstruye la secuencia de direcciones desde meta hacia inicio y luego la invierte
  uint16_t curIdx = goalIdx;
  uint8_t len = 0;
  while (curIdx != startIdx) {
    if (len >= maxSteps) return PLAN_PATH_TOO_LONG;
    uint8_t d = (parentDir[curIdx >> 2] >> ((curIdx & 3) * 2)) & 0x03;
    outDirs[len++] = d;
    uint8_t cx, cy;
    unpackXY(curIdx, cx, cy);
    uint8_t px = static_cast<uint8_t>(static_cast<int16_t>(cx) - DX[d]);
    uint8_t py = static_cast<uint8_t>(static_cast<int16_t>(cy) - DY[d]);
    curIdx = packXY(px, py);
  }

  for (uint8_t i = 0; i < len / 2; ++i) {
    uint8_t tmp = outDirs[i];
    outDirs[i] = outDirs[len - 1 - i];
    outDirs[len - 1 - i] = tmp;
  }
  outLen = len;
  return PLAN_OK;
}

// Planifica ruta optima con A* desde (sx, sy) hasta (gx, gy)
inline PlanResult planPath(const OccupancyMap &map,
                           uint8_t sx, uint8_t sy, uint8_t startDir,
                           uint8_t gx, uint8_t gy,
                           uint8_t *outDirs, uint8_t maxSteps, uint8_t &outLen) {
  uint8_t fx = 0, fy = 0;
  return astarCore(map, map.cellMm, sx, sy, startDir, false, gx, gy, fx, fy, outDirs, maxSteps, outLen);
}

// Busca la celda frontera mas cercana con Dijkstra (h=0) dentro de la arena activa
inline bool findNearestFrontier(const OccupancyMap &map, uint16_t cellSizeMm,
                                uint8_t sx, uint8_t sy, uint8_t startDir,
                                uint8_t &targetX, uint8_t &targetY,
                                uint8_t *outDirs, uint8_t maxSteps, uint8_t &outLen,
                                uint16_t arenaMaxCm = 200) {
  return astarCore(map, cellSizeMm, sx, sy, startDir, true, 0, 0, targetX, targetY, outDirs, maxSteps, outLen, arenaMaxCm) == PLAN_OK;
}

} // namespace PathPlanner

#endif // PATH_PLANNER_H
