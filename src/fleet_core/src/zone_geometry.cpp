#include "fleet_core/zone_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fleet_core {

const char* toString(Occupancy occupancy) {
  switch (occupancy) {
    case Occupancy::kOutside: return "outside";
    case Occupancy::kInside: return "inside";
    case Occupancy::kUncertain: return "uncertain";
  }
  return "unknown";
}

Occupancy classifyOccupancy(const Pose& pose, const std::vector<Point>& footprint,
                            const ZoneRect& zone, double clearance, double position_sigma,
                            double max_sigma) {
  if (footprint.size() < 3 || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
      !std::isfinite(pose.yaw) || !std::isfinite(position_sigma) || position_sigma < 0.0 ||
      position_sigma > max_sigma)
    return Occupancy::kUncertain;
  const double grow = clearance + 3.0 * position_sigma;
  const std::vector<Point> rect{{zone.min_x - grow, zone.min_y - grow},
                                {zone.max_x + grow, zone.min_y - grow},
                                {zone.max_x + grow, zone.max_y + grow},
                                {zone.min_x - grow, zone.max_y + grow}};
  std::vector<Point> body;
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  for (const Point& p : footprint)
    body.push_back({pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y});

  // Separating axis test: convex shapes are disjoint iff some edge normal separates them.
  auto separated = [&](const std::vector<Point>& shape) {
    for (std::size_t i = 0; i < shape.size(); ++i) {
      const Point& a = shape[i];
      const Point& b = shape[(i + 1) % shape.size()];
      const double nx = a.y - b.y, ny = b.x - a.x;
      double lo[2], hi[2];
      int k = 0;
      for (const std::vector<Point>* poly : {&rect, static_cast<const std::vector<Point>*>(&body)}) {
        lo[k] = std::numeric_limits<double>::infinity();
        hi[k] = -lo[k];
        for (const Point& p : *poly) {
          lo[k] = std::min(lo[k], nx * p.x + ny * p.y);
          hi[k] = std::max(hi[k], nx * p.x + ny * p.y);
        }
        ++k;
      }
      if (hi[0] < lo[1] || hi[1] < lo[0]) return true;
    }
    return false;
  };
  return separated(rect) || separated(body) ? Occupancy::kOutside : Occupancy::kInside;
}

}  // namespace fleet_core
