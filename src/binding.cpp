#include "binding.h"
#include "compile.h"
#include "surface.h"
#include <QIODevice>
#include <QTextStream>
#include <algorithm>
namespace bfs {
void SkinBinding::build(const Project &project) {
  bind.build(project);
  mesh = snapshot(project, fusedSkin(bind));
  // Use only nodes incident on the skin, never internal axial samples.
  std::vector<bool> visible(bind.points.size());
  for (auto f : bind.skin)
    for (int i : {f.a, f.b, f.c})
      visible[i] = true;
  std::vector<int> nodes;
  for (int i = 0; i < int(visible.size()); i++)
    if (visible[i])
      nodes.push_back(i);
  std::vector<std::pair<float, int>> distances(nodes.size());
  links.resize(mesh.points.size());
  mesh.vertexColors.reserve(mesh.points.size());
  for (size_t j = 0; j < mesh.points.size(); j++) {
    Vec p = mesh.points[j];
    for (size_t k = 0; k < nodes.size(); k++)
      distances[k] = {(bind.points[nodes[k]] - p).lengthSquared(), nodes[k]};
    auto &set = links[j];
    auto end = distances.begin() + set.size();
    std::nth_element(distances.begin(), end, distances.end());
    // Compact support fades to zero at the first excluded neighbour.
    float radius2 = std::max(end->first, 1e-8f), total = 0;
    Vec rgb;
    for (size_t k = 0; k < set.size(); k++) {
      auto [d, i] = distances[k];
      int b = bind.owner[i];
      float t = 1 - d / radius2;
      float weight = t * t + 1e-8f;
      set[k] = {i, weight,
                bind.rotations[b].conjugated() * (p - bind.points[i])};
      auto c = mesh.colors[b];
      rgb += weight * Vec(c.red(), c.green(), c.blue());
      total += weight;
    }
    for (auto &link : set)
      link.weight /= total;
    mesh.vertexColors.push_back(rgb / total);
  }
}
const Surface &SkinBinding::pose(Project project, const Body &body) {
  for (const auto &cell : body.cells) {
    auto [a, b, c, d] = cell.ids;
    auto &p = body.points;
    if (Vec::dotProduct(p[b] - p[a],
                        Vec::crossProduct(p[c] - p[a], p[d] - p[a])) *
            cell.volume <=
        0)
      fail("INVALID_CELLS", "/surface",
           "Correct inverted flesh before posing skin");
  }
  for (auto &b : project.bones) {
    b.pose = {};
    b.offset = {};
  }
  auto id = migrate(project);
  if (key != id) {
    SkinBinding next;
    next.build(project);
    next.key = id;
    *this = std::move(next);
  }
  for (size_t j = 0; j < links.size(); j++) {
    Vec p;
    for (auto &link : links[j]) {
      int i = link.node, b = bind.owner[i];
      p += link.weight * (body.points[i] + body.rotations[b] * link.local);
    }
    mesh.points[j] = p;
  }
  // Relax high frequency changes at joints from scratch on every sample.
  std::vector<Vec> sum(mesh.points.size());
  std::vector<int> degree(mesh.points.size());
  for (auto f : mesh.faces)
    for (int i : {f.a, f.b, f.c})
      degree[i] += 2;
  for (int pass = 0; pass < 6; pass++) {
    std::fill(sum.begin(), sum.end(), Vec{});
    auto &p = mesh.points;
    for (auto f : mesh.faces) {
      sum[f.a] += p[f.b] + p[f.c];
      sum[f.b] += p[f.a] + p[f.c];
      sum[f.c] += p[f.a] + p[f.b];
    }
    for (size_t i = 0; i < p.size(); i++)
      p[i] = .5f * (p[i] + sum[i] / degree[i]);
  }
  return mesh;
}
QByteArray SkinBinding::obj() const {
  QByteArray data;
  QTextStream out(&data, QIODevice::WriteOnly);
  out.setRealNumberPrecision(9);
  for (size_t i = 0; i < mesh.points.size(); i++) {
    auto p = mesh.points[i], c = mesh.vertexColors[i] / 255.f;
    out << "v " << p.x() << " " << p.y() << " " << p.z() << " " << c.x() << " "
        << c.y() << " " << c.z() << "\n";
  }
  for (auto f : mesh.faces)
    out << "f " << f.a + 1 << " " << f.b + 1 << " " << f.c + 1 << "\n";
  out.flush();
  return data;
}
} // namespace bfs
