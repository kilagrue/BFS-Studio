#pragma once
#include <QVector3D>
#include <vector>
namespace bfs {
// One convex support pair. No pose mutators, faces or materials from skin.
struct FleshContact {
  struct Side {
    int unit;
    float compliance;
    std::vector<int> nodes;
  };
  Side a, b;
  QVector3D normal;
  float intrusion = 0, correctionA = 0, correctionB = 0, residual = 0;
  void project(std::vector<QVector3D> &, const std::vector<float> &);
  void measure(const std::vector<QVector3D> &);
};
} // namespace bfs
