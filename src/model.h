#include <QQuaternion>
#pragma once
#include <QJsonDocument>
#include <QVector3D>
#include <array>
#include <vector>
namespace bfs {
using Vec = QVector3D;
struct Bone {
  int parent = -1, length = 30, radius = 6, bend = 0, twist = 0, stiffness = 60,
      damping = 30;
  QString color = "#ab9bfa";
};
struct Project {
  std::vector<Bone> bones{{}, {0, 26, 5, 38}};
  QByteArray encode() const;
  bool decode(QByteArray data);
};
struct Face {
  int a, b, c, bone;
  bool dark;
};
struct Body {
  std::vector<QQuaternion> rotations;
  int welded = 0;
  struct Edge {
    int i, j;
    float length, lambda;
  };
  struct Tet {
    std::array<int, 4> ids;
    float volume, lambda;
  };
  std::vector<Vec> points, rest, velocity, anchors, tips;
  std::vector<int> owner;
  std::vector<float> weight;
  std::vector<Edge> edges;
  std::vector<Tet> cells;
  std::vector<Face> skin;
  void build(const Project &);
  void step(const Project &, int grabbed = -1, Vec goal = {});
  QByteArray obj() const;
};
} // namespace bfs
