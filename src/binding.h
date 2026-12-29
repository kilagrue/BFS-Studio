#pragma once
#include "render.h"
#include <QJsonObject>
#include <span>
namespace bfs {
class SkinBinding {
  struct Link {
    int node;
    float weight;
    Vec local;
  };
  QJsonObject key;
  Body bind;
  QStringList bindNames;
  Surface mesh;
  std::vector<Link> links;
  size_t support = 32;
  std::span<Link> neighbours(size_t i) {
    return std::span<Link>(links).subspan(i * support, support);
  }
  void build(const Project &);

public:
  const Surface &pose(Project project, const Body &body, int smooth = 0);
  QByteArray obj(const Surface &, bool uv = false) const;
};
} // namespace bfs
