// Conservative footprint-versus-zone classification in the map frame.
#pragma once
#include <vector>

namespace fleet_core {

struct Point { double x = 0.0; double y = 0.0; };
struct Pose { double x = 0.0; double y = 0.0; double yaw = 0.0; };

enum class Occupancy { kOutside, kInside, kUncertain };
const char* toString(Occupancy occupancy);

/// Axis-aligned exclusive zone in map metres.
struct ZoneRect { double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0; };

/// Any overlap between the convex `footprint` (robot frame) placed at `pose` and the zone grown by
/// `clearance` counts as inside. Non-finite input or a position sigma above `max_sigma` is
/// uncertain, never outside. The zone additionally grows by three sigma.
Occupancy classifyOccupancy(const Pose& pose, const std::vector<Point>& footprint,
                            const ZoneRect& zone, double clearance, double position_sigma,
                            double max_sigma);

}  // namespace fleet_core
