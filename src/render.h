#pragma once
#include "model.h"
#include <QImage>
#include <atomic>
namespace bfs {
struct Texture {
  QImage image;
  float opacity = 1;
};
struct Camera {
  int width = 960, height = 720;
  float yaw = 0, pitch = 0, fov = 40, light = 100;
  float zoom = 1, offsetX = 0, offsetY = 0;
  float orthoHeight = 0;
  Vec focus;
  bool perspective = false;
  QColor background = Qt::transparent;
  std::vector<Texture> textures;
  bool toon = false;
  int outline = 0;
  QColor ink = QColor("#211d35");
};
struct Surface {
  std::vector<Vec> points;
  std::vector<Face> faces;
  std::vector<QColor> colors;
  std::vector<Vec> vertexColors;
  std::vector<std::array<Vec, 3>> uv;
};
Surface snapshot(const Project &, const Body &);
QImage render(const Surface &, const Camera &,
              const std::atomic_bool *cancel = nullptr);
} // namespace bfs
