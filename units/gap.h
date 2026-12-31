#pragma once
#include "units.h"
#include <cmath>

namespace bfs::units::gap {
struct Point {
  double x, y, z;
  Point operator-(Point b) const { return {x - b.x, y - b.y, z - b.z}; }
  double dot(Point b) const { return x * b.x + y * b.y + z * b.z; }
  Point cross(Point b) const {
    return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x};
  }
};
using Hull = std::vector<Point>;

// Maximize directed projection clearance. Facet normals of A-B give
// penetration depth. For disjoint hulls the nearest feature of A-B may
// also be an edge or a vertex, so include their closest directions.
inline double distance(const Hull &a, const Hull &b, Point *normal = nullptr) {
  double best = -INFINITY;
  auto axis = [&](Point n) {
    double len = std::sqrt(n.dot(n));
    if (!(len > 0))
      return;
    double lo = INFINITY, hi = -INFINITY, l = INFINITY, h = -INFINITY;
    for (auto p : a) {
      double t = n.dot(p - a.front());
      lo = std::min(lo, t);
      hi = std::max(hi, t);
    }
    for (auto p : b) {
      double t = n.dot(p - a.front());
      l = std::min(l, t);
      h = std::max(h, t);
    }
    double separation = std::max(l - hi, lo - h) / len;
    if (separation > best) {
      best = separation;
      if (normal) {
        double scale = (l - hi >= lo - h ? 1. : -1.) / len;
        *normal = {n.x * scale, n.y * scale, n.z * scale};
      }
    }
  };
  auto features = [&](const Hull &u, const Hull &v) {
    for (size_t i = 0; i < u.size(); ++i)
      for (size_t j = 0; j < i; ++j) {
        Point edge = u[i] - u[j];
        for (size_t k = 0; k < j; ++k)
          axis(edge.cross(u[k] - u[j]));
        for (auto p : v)
          axis(edge.cross((p - u[j]).cross(edge)));
      }
  };
  features(a, b);
  features(b, a);
  for (size_t i = 0; i < a.size(); ++i)
    for (size_t j = 0; j < b.size(); ++j) {
      axis(a[i] - b[j]);
      for (size_t k = 0; k < i; ++k)
        for (size_t m = 0; m < j; ++m)
          axis((a[i] - a[k]).cross(b[j] - b[m]));
    }
  return best;
}
inline Hull hull(const Cell &cell, const O &world) {
  Hull points;
  for (const auto &id : cell.points) {
    auto p = world.value(id).toArray();
    points.push_back({p[0].toDouble(), p[1].toDouble(), p[2].toDouble()});
  }
  return points;
}
} // namespace bfs::units::gap
