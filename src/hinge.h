#pragma once
#include "compile.h"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace bfs {
// Skeleton atlas axes only. The procedural humanoid uses a different bind
// frame.
inline QQuaternion limitHinge(QString name, QQuaternion local, QString mode,
                              QJsonObject &report) {
  const bool elbow = name == "forearm_L" || name == "forearm_R";
  const bool knee = name == "shin_L" || name == "shin_R";
  if (mode == "off" || (!elbow && !knee))
    return local;

  constexpr double deg = 180. / std::numbers::pi;
  constexpr double tolerance = 1e-4; // Degrees, for float quaternion roundoff.
  const double lo = elbow ? -150. : 0., hi = elbow ? 0. : 140.;
  const double x = local.x(), w = local.scalar();
  const double projection = std::hypot(x, w);
  const double swing =
      2 * deg *
      std::atan2(std::hypot(double(local.y()), double(local.z())), projection);
  // Project onto (w,x). A pure 180-degree perpendicular swing has no
  // uniquely defined twist, so clamp it to the neutral pose.
  const bool singular = projection < 1e-7;
  double angle =
      singular ? 0. : std::remainder(2 * deg * std::atan2(x, w), 360.);
  // Both signs represent the same half turn. Choose the permitted direction
  // consistently for q and -q, including Qt's near-zero cos(pi/2).
  if (std::abs(std::abs(angle) - 180.) <= tolerance)
    angle = elbow ? -180. : 180.;
  const double bounded = std::clamp(angle, lo, hi);
  const bool violation =
      singular || swing > tolerance || std::abs(angle - bounded) > tolerance;
  const bool clamped = mode == "clamp" && violation;
  report[name] = QJsonObject{{"angleDeg", angle},
                             {"offAxisDeg", swing},
                             {"minDeg", lo},
                             {"maxDeg", hi},
                             {"appliedDeg", clamped ? bounded : angle},
                             {"violation", violation},
                             {"clamped", clamped},
                             {"singular", singular}};
  if (violation && mode == "strict")
    fail("HINGE", "/rotations/" + name,
         QString("Expected local X hinge rotation within [%1, %2] degrees")
             .arg(lo)
             .arg(hi));
  return clamped ? QQuaternion::fromAxisAndAngle(1, 0, 0, float(bounded))
                 : local;
}
} // namespace bfs
