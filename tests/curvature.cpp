#include "curvature.h"
#include <iostream>
using namespace bfs;
#define CHECK(x)                                                               \
  do {                                                                         \
    if (!(x)) {                                                                \
      std::cerr << __LINE__ << " " << #x << "\n";                              \
      return 1;                                                                \
    }                                                                          \
  } while (0)

int main() {
  const QStringList bones{"left", "right"};
  Surface mesh;
  auto empty = curvature(mesh, bones);
  CHECK(empty["peak"].isNull() && empty["measuredEdges"].toInt() == 0);
  mesh.points = {{0, 0, 0}, {2, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}};
  mesh.faces = {{0, 1, 2, 0, false}, {1, 0, 3, 1, false}};
  auto flat = curvature(mesh, bones);
  CHECK(flat["boundaryEdges"].toInt() == 4 && flat["maxDeg"].toDouble() == 0);
  CHECK(flat["inconsistentEdges"].toInt() == 0 &&
        flat["measuredEdges"].toInt() == 1);
  mesh.faces[1].c = 4;
  auto right = curvature(mesh, bones);
  CHECK(right["meanDeg"].toDouble() == 90 && right["p95Deg"].toDouble() == 90);
  CHECK(right["maxDeg"].toDouble() == 90 && right["sharpEdges"].toInt() == 1);
  auto expected = A{1, 0, 0};
  CHECK(right["peak"].toObject()["midpoint"].toArray() == expected);
  for (auto name : bones) {
    auto local = right["bones"].toObject()[name].toObject();
    CHECK(local["measuredEdges"].toInt() == 1 &&
          local["boundaryEdges"].toInt() == 2);
    CHECK(local["maxDeg"].toDouble() == 90);
  }
  mesh.faces.push_back({1, 0, 3, 1, false});
  mesh.faces.push_back({0, 1, 1, 0, false});
  auto broken = curvature(mesh, bones);
  CHECK(broken["nonManifoldEdges"].toInt() == 1 &&
        broken["boundaryEdges"].toInt() == 6);
  CHECK(broken["degenerateFaces"].toInt() == 1 &&
        broken["measuredEdges"].toInt() == 0);
  CHECK(broken["bones"]
            .toObject()["right"]
            .toObject()["nonManifoldEdges"]
            .toInt() == 1);
  mesh.faces = {{0, 1, 2, 0, false}, {0, 1, 3, 0, false}};
  auto flipped = curvature(mesh, bones);
  CHECK(flipped["inconsistentEdges"].toInt() == 1 &&
        flipped["maxDeg"].toDouble() == 180);
  CHECK(
      flipped["bones"].toObject()["left"].toObject()["measuredEdges"].toInt() ==
      1);
}
