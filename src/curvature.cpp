#include "curvature.h"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <tuple>

namespace bfs {
namespace {
constexpr double sharpThreshold = 60.;

struct HalfEdge {
  int a, b, face;
  bool reversed;
};

struct Stats {
  int faces = 0, degenerate = 0, boundary = 0, nonManifold = 0,
      inconsistent = 0, sharp = 0;
  std::vector<double> angles;
  double sum = 0, maximum = 0;
  J peak;

  void record(const Surface &mesh, const HalfEdge *edge, size_t count,
              double angle) {
    if (count == 1) {
      ++boundary;
      return;
    }
    if (count > 2) {
      ++nonManifold;
      return;
    }
    inconsistent += edge[0].reversed == edge[1].reversed;
    if (angles.empty() || angle > maximum) {
      maximum = angle;
      Vec midpoint = .5f * (mesh.points[edge->a] + mesh.points[edge->b]);
      peak = O{{"midpoint", A{midpoint.x(), midpoint.y(), midpoint.z()}},
               {"vertices", A{edge->a, edge->b}},
               {"faces", A{edge[0].face, edge[1].face}}};
    }
    sharp += angle >= sharpThreshold;
    sum += angle;
    angles.push_back(angle);
  }

  O report() {
    double p95 = 0;
    if (!angles.empty()) {
      // Nearest rank. Keep the first peak in sorted edge order on ties.
      auto rank = angles.begin() + (angles.size() * 95 - 1) / 100;
      std::nth_element(angles.begin(), rank, angles.end());
      p95 = *rank;
    }
    return {{"faces", faces},
            {"degenerateFaces", degenerate},
            {"boundaryEdges", boundary},
            {"nonManifoldEdges", nonManifold},
            {"inconsistentEdges", inconsistent},
            {"measuredEdges", int(angles.size())},
            {"meanDeg", angles.empty() ? 0. : sum / angles.size()},
            {"p95Deg", p95},
            {"maxDeg", maximum},
            {"sharpEdges", sharp},
            {"peak", peak}};
  }
};
} // namespace

O curvature(const Surface &mesh, const QStringList &order) {
  Stats global;
  std::vector<Stats> regions(order.size());
  std::vector<HalfEdge> edges;
  edges.reserve(mesh.faces.size() * 3);
  std::vector<Vec> normals(mesh.faces.size());
  auto valid = [&](int i) { return size_t(i) < mesh.points.size(); };
  for (int i = 0; i < int(mesh.faces.size()); ++i) {
    auto f = mesh.faces[i];
    Stats *local = size_t(f.bone) < regions.size() ? &regions[f.bone] : nullptr;
    ++global.faces;
    if (local)
      ++local->faces;
    Vec n;
    if (valid(f.a) && valid(f.b) && valid(f.c))
      n = Vec::crossProduct(mesh.points[f.b] - mesh.points[f.a],
                            mesh.points[f.c] - mesh.points[f.a]);
    float length = n.length();
    if (!std::isfinite(length) || length <= 0) {
      ++global.degenerate;
      if (local)
        ++local->degenerate;
      continue;
    }
    normals[i] = n / length;
    auto add = [&](int a, int b) {
      edges.push_back({std::min(a, b), std::max(a, b), i, a > b});
    };
    add(f.a, f.b);
    add(f.b, f.c);
    add(f.c, f.a);
  }

  std::sort(edges.begin(), edges.end(),
            [](const HalfEdge &x, const HalfEdge &y) {
              return std::tie(x.a, x.b, x.face) < std::tie(y.a, y.b, y.face);
            });
  std::vector<size_t> seen(order.size(), edges.size());
  for (size_t first = 0; first < edges.size();) {
    const auto *edge = &edges[first];
    size_t end = first + 1;
    while (end < edges.size() && edges[end].a == edge->a &&
           edges[end].b == edge->b)
      ++end;
    double angle = 0;
    if (end - first == 2) {
      Vec a = normals[edge[0].face], b = normals[edge[1].face];
      angle = std::atan2(double(Vec::crossProduct(a, b).length()),
                         double(Vec::dotProduct(a, b))) *
              180. / std::numbers::pi;
    }
    global.record(mesh, edge, end - first, angle);
    for (size_t k = first; k < end; ++k) {
      int bone = mesh.faces[edges[k].face].bone;
      if (size_t(bone) < regions.size() && seen[bone] != first) {
        seen[bone] = first;
        regions[bone].record(mesh, edge, end - first, angle);
      }
    }
    first = end;
  }
  O bones;
  for (int i = 0; i < order.size(); i++)
    bones[order[i]] = regions[i].report();
  O result = global.report();
  result["bones"] = bones;
  result["sharpThresholdDeg"] = sharpThreshold;
  return result;
}
} // namespace bfs
