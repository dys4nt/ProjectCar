#include "Grid.h"

#include <string.h>

namespace {
// Positive entries are numbered roads. Negative entries are object spurs (-1=A).
// Zero is the entry from Start or the exit to Parking.
const int8_t exits[6][4] = {
  // N    E    S    W
  { -3,   1,   3,  -4 },  // TL: C and D
  { -2,   2,   4,   1 },  // TM: B
  { -1,   0,   5,   2 },  // TR: A and Start
  {  3,   6,  -6,  -5 },  // BL: E and F
  {  4,   7,  -7,   6 },  // BM: G
  {  5,   0,  -8,   7 }   // BR: H and Parking
};
const int8_t delta[4] = { -3, 1, 3, -1 };
const uint8_t nodeCount = 6;
const uint8_t fullMask = 15;
const uint8_t unseen = 255;

bool roadEnabled(uint8_t node, uint8_t dir, uint8_t openRoads) {
  uint8_t number = Grid::road(node, dir);
  return number != 0 && (openRoads & (1U << (number - 1)));
}
}

namespace Grid {
uint8_t bitCount(uint8_t bits) {
  uint8_t result = 0;
  while (bits) {
    bits &= bits - 1;
    ++result;
  }
  return result;
}

uint8_t road(uint8_t node, uint8_t dir) {
  if (node >= nodeCount || dir >= 4 || exits[node][dir] <= 0) return 0;
  return exits[node][dir];
}

int8_t neighbor(uint8_t node, uint8_t dir) {
  if (!road(node, dir)) return -1;
  return static_cast<int8_t>(node + delta[dir]);
}

int8_t target(uint8_t node, uint8_t dir) {
  if (node >= nodeCount || dir >= 4 || exits[node][dir] >= 0) return -1;
  return -exits[node][dir] - 1;
}

int8_t toward(uint8_t from, uint8_t goals, uint8_t roads, uint8_t heading) {
  if (from >= nodeCount || (goals & (1U << from))) return -1;
  const uint8_t offsets[] = {0, 1, 3, 2};  // 직진, 우회전, 좌회전, 유턴
  int8_t firstDir[nodeCount] = { -1, -1, -1, -1, -1, -1 };
  uint8_t queue[nodeCount];
  uint8_t tail = 1;
  queue[0] = from;
  firstDir[from] = 4;  // Already visited.
  for (uint8_t head = 0; head < tail; ++head) {
    uint8_t node = queue[head];
    for (uint8_t offset : offsets) {
      const uint8_t dir = (heading + offset) & 3;
      if (!roadEnabled(node, dir, roads)) continue;
      uint8_t next = neighbor(node, dir);
      if (firstDir[next] >= 0) continue;
      firstDir[next] = (node == from) ? dir : firstDir[node];
      if (goals & (1U << next)) return firstDir[next];
      queue[tail++] = next;
    }
  }
  return -1;
}

bool solve(uint8_t blocked, uint8_t targets, char order[5]) {
  order[0] = '\0';
  if ((blocked & 0x80) || bitCount(blocked) != 2 || bitCount(targets) != 4) return false;

  // Compress the four selected letters into four bits, including pairs of
  // objects that are both visited on reaching the same junction.
  char letters[4];
  uint8_t siteIndex[8];
  uint8_t count = 0;
  for (uint8_t site = 0; site < 8; ++site) {
    if (targets & (1U << site)) {
      siteIndex[site] = count;
      letters[count++] = 'A' + site;
    }
  }
  uint8_t atNode[nodeCount] = {};
  for (uint8_t node = 0; node < nodeCount; ++node) {
    for (uint8_t dir = 0; dir < 4; ++dir) {
      int8_t site = target(node, dir);
      if (site >= 0 && (targets & (1U << site))) {
        atNode[node] |= 1U << siteIndex[site];
      }
    }
  }

  // State = 16 * junction + visited letters. One road crossing costs one.
  // The first complete state removed from the FIFO queue is a shortest walk.
  const uint8_t stateCount = nodeCount * 16;
  uint8_t parent[stateCount];
  uint8_t queue[stateCount];
  memset(parent, unseen, sizeof(parent));
  const uint8_t start = 2 * 16 + atNode[2];
  parent[start] = start;
  queue[0] = start;
  uint8_t tail = 1;
  uint8_t end = unseen;
  for (uint8_t head = 0; head < tail; ++head) {
    uint8_t state = queue[head];
    uint8_t node = state >> 4;
    uint8_t visited = state & fullMask;
    if (visited == fullMask) {
      end = state;
      break;
    }
    for (uint8_t dir = 0; dir < 4; ++dir) {
      if (!roadEnabled(node, dir, static_cast<uint8_t>(~blocked))) continue;
      uint8_t next = neighbor(node, dir);
      uint8_t nextState = next * 16 + (visited | atNode[next]);
      if (parent[nextState] != unseen) continue;
      parent[nextState] = state;
      queue[tail++] = nextState;
    }
  }
  if (end == unseen) return false;

  // Reconstruct only first visits. Alphabetical order breaks ties at a junction.
  uint8_t pos = 4;
  order[pos] = '\0';
  for (uint8_t state = end; ; state = parent[state]) {
    uint8_t previousMask = (state == start) ? 0 : (parent[state] & fullMask);
    uint8_t added = (state & fullMask) & ~previousMask;
    for (int8_t bit = 3; bit >= 0; --bit) {
      if (added & (1U << bit)) order[--pos] = letters[bit];
    }
    if (state == start) break;
  }
  return true;
}
}
