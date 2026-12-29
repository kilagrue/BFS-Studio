// Count transverse intersections between non-neighbouring triangles.
namespace audit {
bool pierce(Vec a, Vec b, Vec p, Vec q, Vec r) {
  auto dot = Vec::dotProduct;
  auto cross = Vec::crossProduct;
  Vec u = q - p, v = r - p, d = b - a, h = cross(d, v);
  float det = dot(u, h);
  if (std::abs(det) < 1e-7f)
    return false;
  Vec s = a - p;
  float x = dot(s, h) / det;
  if (x < 0 || x > 1)
    return false;
  Vec k = cross(s, u);
  float y = dot(d, k) / det;
  if (y < 0 || x + y > 1)
    return false;
  float t = dot(v, k) / det;
  return t > 0 && t < 1;
}
using Hits = std::map<std::pair<int, int>, int>;
int count(const std::vector<Vec> &points, const std::vector<Face> &faces,
          std::set<int> *involved = nullptr,
          const std::vector<int> *owner = nullptr, Hits *hitsByPart = nullptr) {
  struct Tri {
    int idx[3];
    Vec lo, hi;
  };
  std::vector<Tri> list;
  std::map<std::array<int, 3>, std::vector<int>> cells;
  int hits = 0;
  for (auto face : faces) {
    Tri tri{{face.a, face.b, face.c}, points[face.a], points[face.a]};
    for (int i : tri.idx)
      for (int k = 0; k < 3; k++) {
        tri.lo[k] = std::min(tri.lo[k], points[i][k]);
        tri.hi[k] = std::max(tri.hi[k], points[i][k]);
      }
    auto index = [](float x) { return int(std::floor(x / 9)); };
    for (int x = index(tri.lo.x()); x <= index(tri.hi.x()); x++)
      for (int y = index(tri.lo.y()); y <= index(tri.hi.y()); y++)
        for (int z = index(tri.lo.z()); z <= index(tri.hi.z()); z++) {
          std::array<int, 3> key{x, y, z};
          auto &bin = cells[key];
          for (int id : bin) {
            const auto &other = list[id];
            bool skip = false;
            for (int k = 0; k < 3; k++)
              if (tri.hi[k] < other.lo[k] || other.hi[k] < tri.lo[k] ||
                  index(std::max(tri.lo[k], other.lo[k])) != key[k]) {
                skip = true;
                break;
              }
            if (skip)
              continue;
            for (int a : tri.idx)
              for (int b : other.idx)
                if (a == b)
                  skip = true;
            if (skip)
              continue;
            auto hit = [&](const Tri &a, const Tri &b) {
              for (int j = 0; j < 3; j++)
                if (pierce(points[a.idx[j]], points[a.idx[(j + 1) % 3]],
                           points[b.idx[0]], points[b.idx[1]],
                           points[b.idx[2]]))
                  return true;
              return false;
            };
            if (hit(tri, other) || hit(other, tri)) {
              hits++;
              if (owner && hitsByPart) {
                int i = owner->at(tri.idx[0]), j = owner->at(other.idx[0]);
                if (i != j)
                  ++(*hitsByPart)[std::minmax(i, j)];
              }
              if (involved)
                for (int k = 0; k < 3; k++) {
                  involved->insert(tri.idx[k]);
                  involved->insert(other.idx[k]);
                }
            }
          }
          bin.push_back(list.size());
        }
    list.push_back(tri);
  }
  return hits;
}
} // namespace audit
