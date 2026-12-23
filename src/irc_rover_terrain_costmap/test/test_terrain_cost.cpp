#include <cassert>
#include <limits>
#include "irc_rover_terrain_costmap/terrain_cost.hpp"
int main() {
  using irc_rover_terrain_costmap::mergeTerrain;
  // A lethal cell must be visible even when the master starts unknown.
  assert(mergeTerrain(255, 3) == 254);
  assert(mergeTerrain(255, 2) == 180);
  assert(mergeTerrain(255, 1) == 0);
  // Ground classification must never erase an obstacle from another source.
  assert(mergeTerrain(254, 1) == 254);
  assert(mergeTerrain(254, 0) == 254);
  assert(mergeTerrain(0, 0) == 255);
  assert(mergeTerrain(0, std::numeric_limits<float>::quiet_NaN()) == 255);
  assert(mergeTerrain(200, 2) == 200);
  return 0;
}
