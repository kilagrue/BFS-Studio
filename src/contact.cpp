#include "model.h"
#include <algorithm>
#include <limits>
namespace bfs {
namespace {
float dot(Vec u, Vec v) { return Vec::dotProduct(u, v); }
// Vector between closest points of the two rigid attachment segments.
Vec gap(Vec p, Vec end, Vec q, Vec other) {
  Vec u = end - p, v = other - q, r = p - q;
  double a = dot(u, u), b = dot(u, v), c = dot(v, v), d = dot(u, r),
         e = dot(v, r);
  if (a <= 0 || c <= 0)
    return {};
  double det = a * c - b * b;
  double s =
      det > 1e-6 * a * c ? std::clamp((b * e - c * d) / det, 0., 1.) : 0.;
  double t = std::clamp((b * s + e) / c, 0., 1.);
  s = std::clamp((b * t - d) / a, 0., 1.);
  return q + v * t - p - u * s;
}
float support(const std::vector<Vec> &points, const FleshContact::Side &side,
              Vec n) {
  float value = std::numeric_limits<float>::lowest();
  for (int i : side.nodes)
    value = std::max(value, dot(points[i], n));
  return value;
}
} // namespace
bool Body::addContact(const Project &doc, int a, int b) {
  if (a < 0 || b < 0 || a == b || a >= int(anchors.size()) ||
      b >= int(anchors.size()) || doc.bones.size() != anchors.size() ||
      contacts.size() >= 64)
    return false;
  if (a > b)
    std::swap(a, b);
  for (const auto &c : contacts)
    if (c.a.unit == a && c.b.unit == b)
      return false;
  Vec n = gap(anchors[a], tips[a], anchors[b], tips[b]);
  if (n.length() < 1e-5f)
    return false;
  auto side = [&](int k) {
    FleshContact::Side s{k, 1.f / (1 + doc.bones[k].stiffness), {}};
    // Gather from flesh tetrahedra, including shared seam nodes.
    const size_t stride = cells.size() / anchors.size();
    std::vector<bool> seen(points.size());
    for (size_t i = k * stride; i < (k + 1) * stride; ++i)
      for (int node : cells[i].ids)
        if (!seen[node]) {
          seen[node] = true;
          s.nodes.push_back(node);
        }
    return s;
  };
  contacts.push_back({side(a), side(b), n.normalized()});
  return true;
}
void FleshContact::project(std::vector<Vec> &points,
                           const std::vector<float> &weight) {
  float high = support(points, a, normal), low = -support(points, b, -normal);
  float depth = high - low;
  if (depth <= 0)
    return;
  intrusion = std::max(intrusion, depth);
  // Fixed axis nodes and pinned tissue bound the admissible plane.
  float left = low, right = high;
  for (int i : a.nodes)
    if (!weight[i])
      left = std::max(left, dot(points[i], normal));
  for (int i : b.nodes)
    if (!weight[i])
      right = std::min(right, dot(points[i], normal));
  if (left > right)
    return; // incompatible pins: report the remaining overlap
  float plane = std::clamp(
      high - depth * a.compliance / (a.compliance + b.compliance), left, right);
  correctionA = std::max(correctionA, high - plane);
  correctionB = std::max(correctionB, plane - low);
  for (int i : a.nodes)
    if (weight[i])
      points[i] -= normal * std::max(0.f, dot(points[i], normal) - plane);
  for (int i : b.nodes)
    if (weight[i])
      points[i] += normal * std::max(0.f, plane - dot(points[i], normal));
}
void FleshContact::measure(const std::vector<Vec> &points) {
  residual =
      std::max(0.f, support(points, a, normal) + support(points, b, -normal));
}
} // namespace bfs
