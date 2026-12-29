#pragma once
#include "render.h"
#include <QJsonObject>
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
  std::vector<std::array<Link, 32>> links;
  void build(const Project &);

public:
  const Surface &pose(Project project, const Body &body);
  QByteArray obj(const Surface &, bool uv = false) const;
};
} // namespace bfs
