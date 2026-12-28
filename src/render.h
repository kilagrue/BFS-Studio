#pragma once
#include "model.h"
#include <QImage>
namespace bfs {
struct Camera {
  int width = 960, height = 720;
  float yaw = 0, pitch = 0, fov = 40, light = 100;
  bool perspective = false;
  QColor background = Qt::transparent;
};
struct Surface {
  std::vector<Vec> points;
  std::vector<Face> faces;
  std::vector<QColor> colors;
};
Surface snapshot(const Project &, const Body &);
QImage render(const Surface &, const Camera &);
} // namespace bfs
