#ifndef PATH_PLANNER_H
#define PATH_PLANNER_H

#include <Arduino.h>
#include "OccupancyMap.h"

enum PlanResult : uint8_t {
  PLAN_OK                   = 0,
  PLAN_UNREACHABLE_OCCUPIED = 1,
  PLAN_UNREACHABLE_UNKNOWN  = 2,
  PLAN_UNREACHABLE_NO_PATH  = 3,
  PLAN_OUT_OF_BOUNDS        = 4,
  PLAN_PATH_TOO_LONG        = 5
};

namespace PathPlanner {

// Desplazamientos para dirs 0=N(+Y), 1=E(+X), 2=S(-Y), 3=O(-X)
constexpr int8_t DX[4] = {  0,  1,  0, -1 };
constexpr int8_t DY[4] = {  1,  0, -1,  0 };

constexpr uint16_t BFS_QUEUE_CAP = 160;

inline uint16_t packXY(uint8_t x, uint8_t y) {
  return static_cast<uint16_t>(y) * GRID_W + x;
}

inline void unpackXY(uint16_t idx, uint8_t &x, uint8_t &y) {
  y = static_cast<uint8_t>(idx / GRID_W);
  x = static_cast<uint8_t>(idx % GRID_W);
}

// Nucleo BFS compartido (4-vecinos con preferencia por seguir recto).
// frontierMode=false busca (gx, gy); frontierMode=true busca frontera cercana.
__attribute__((noinline)) inline PlanResult bfsCore(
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

  uint8_t visited[56];    // 441 bits -> 56 bytes
  uint8_t parentDir[111]; // 2 bits por celda -> 111 bytes
  uint16_t queue[BFS_QUEUE_CAP];

  memset(visited, 0, sizeof(visited));
  memset(parentDir, 0, sizeof(parentDir));

  uint16_t head = 0, tail = 0;
  uint16_t startIdx = packXY(sx, sy);
  visited[startIdx >> 3] |= (1 << (startIdx & 7));
  queue[tail++] = startIdx;

  bool found = false;
  uint16_t goalIdx = startIdx;
  uint16_t targetIdx = packXY(gx, gy);

  while (head != tail) {
    uint16_t curIdx = queue[head];
    head = (head + 1) % BFS_QUEUE_CAP;

    if (!frontierMode) {
      if (curIdx == targetIdx) {
        goalIdx = curIdx;
        found = true;
        break;
      }
    } else if (curIdx != startIdx) {
      uint8_t cx, cy;
      unpackXY(curIdx, cx, cy);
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
        goalIdx = curIdx;
        found = true;
        break;
      }
    }

    uint8_t cx, cy;
    unpackXY(curIdx, cx, cy);

    uint8_t inDir = startDir;
    if (curIdx != startIdx) {
      inDir = (parentDir[curIdx >> 2] >> ((curIdx & 3) * 2)) & 0x03;
    }

    for (uint8_t k = 0; k < 4; ++k) {
      uint8_t d = (inDir + k) & 0x03;
      int16_t nx = static_cast<int16_t>(cx) + DX[d];
      int16_t ny = static_cast<int16_t>(cy) + DY[d];
      if (!map.inBounds(nx, ny)) continue;
      if (!map.isTraversable(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny))) continue;

      uint16_t nIdx = packXY(static_cast<uint8_t>(nx), static_cast<uint8_t>(ny));
      if (visited[nIdx >> 3] & (1 << (nIdx & 7))) continue;

      uint16_t nextTail = (tail + 1) % BFS_QUEUE_CAP;
      if (nextTail == head) continue;

      visited[nIdx >> 3] |= (1 << (nIdx & 7));
      uint8_t &pb = parentDir[nIdx >> 2];
      uint8_t sh = (nIdx & 3) * 2;
      pb = (pb & ~(0x03 << sh)) | ((d & 0x03) << sh);
      queue[tail] = nIdx;
      tail = nextTail;
    }
  }

  if (!found) return PLAN_UNREACHABLE_NO_PATH;
  unpackXY(goalIdx, foundX, foundY);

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

inline PlanResult planPath(const OccupancyMap &map,
                           uint8_t sx, uint8_t sy, uint8_t startDir,
                           uint8_t gx, uint8_t gy,
                           uint8_t *outDirs, uint8_t maxSteps, uint8_t &outLen) {
  uint8_t fx = 0, fy = 0;
  return bfsCore(map, map.cellMm, sx, sy, startDir, false, gx, gy, fx, fy, outDirs, maxSteps, outLen);
}

inline bool findNearestFrontier(const OccupancyMap &map, uint16_t cellSizeMm,
                                uint8_t sx, uint8_t sy, uint8_t startDir,
                                uint8_t &targetX, uint8_t &targetY,
                                uint8_t *outDirs, uint8_t maxSteps, uint8_t &outLen,
                                uint16_t arenaMaxCm = 200) {
  return bfsCore(map, cellSizeMm, sx, sy, startDir, true, 0, 0, targetX, targetY, outDirs, maxSteps, outLen, arenaMaxCm) == PLAN_OK;
}

} // namespace PathPlanner

#endif // PATH_PLANNER_H
