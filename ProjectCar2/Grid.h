#pragma once

#include <stdint.h>

// Project map, viewed with A at the top and Parking on the right.
// Nodes: TL=0, TM=1, TR=2 (Start), BL=3, BM=4, BR=5 (Parking exit).
// Directions: north=0, east=1, south=2, west=3.
namespace Grid {
  // Adjoining grid junction, or -1 for a direction leaving the grid.
  int8_t neighbor(uint8_t node, uint8_t dir);
  // Project road number (1..7), or 0 for a direction leaving the grid.
  uint8_t road(uint8_t node, uint8_t dir);
  // Object spur A=0 through H=7, or -1 for a direction without an object site.
  int8_t target(uint8_t node, uint8_t dir);
  // First heading of a shortest path using only openRoads (bit 0 = road 1).
  // Returns -1 for unreachable/invalid destinations or when already there.
  int8_t nextDir(uint8_t from, uint8_t to, uint8_t openRoads);
  // Returns one minimum-distance visiting order from TR as four letters and NUL.
  // Requires two blocked roads (bit 0 = road 1) and four targets (bit 0 = A).
  // On invalid or unreachable input, returns false and sets order to an empty string.
  bool solve(uint8_t blocked, uint8_t targets, char order[5]);
}
