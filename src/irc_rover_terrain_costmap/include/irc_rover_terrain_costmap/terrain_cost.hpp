#ifndef IRC_ROVER_TERRAIN_COSTMAP__TERRAIN_COST_HPP_
#define IRC_ROVER_TERRAIN_COSTMAP__TERRAIN_COST_HPP_
#include <algorithm>
#include <cmath>
namespace irc_rover_terrain_costmap {
// 255 is unknown, not a larger obstacle severity. Never numerically max it with 254.
inline unsigned char mergeTerrain(unsigned char old, float classification,
  double difficult = 180.0, double lethal = 254.0) {
  if (!std::isfinite(classification) || classification < 0.5f || classification > 3.5f) {
    return old == 254 ? old : 255; // Unsupported ground must not become inferred free space.
  }
  const int value = static_cast<int>(std::round(classification));
  const auto cost = static_cast<unsigned char>(value == 3 ? std::clamp(lethal, 0.0, 254.0) :
    value == 2 ? std::clamp(difficult, 0.0, 253.0) : 0.0);
  return old == 255 ? cost : std::max(old, cost);
}
}
#endif
