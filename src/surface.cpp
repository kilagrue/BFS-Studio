#include "surface.h"
#include "compile.h"
#include <algorithm>
#include <cmath>
#include <unordered_map>
namespace bfs {
Body fusedSkin(const Body &src) {
  // Rasterise the union of posed flesh cells on a world-aligned fine lattice.
  constexpr float step = .05f;
  Vec low = src.points.front(), high = low;
  for (auto p : src.points)
    for (int k = 0; k < 3; k++) {
      low[k] = std::min(low[k], p[k]);
      high[k] = std::max(high[k], p[k]);
    }
  int size[3];
  for (int k = 0; k < 3; k++) {
    low[k] = (std::floor(low[k] / (2 * step)) - 5) * 2 * step;
    size[k] = int(std::ceil((high[k] - low[k]) / (2 * step))) + 6;
  }
  auto limit = []() {
    fail("SURFACE_LIMIT", "/surface", "Fused surface exceeds grid budget");
  };
  if (1LL * size[0] * size[1] * size[2] > 4000000)
    limit();
  int w = size[0], h = size[1], d = size[2], plane = w * h, N = plane * d;
  std::vector<unsigned char> filled(8 * N);
  std::vector<Vec> pos;
  for (auto p : src.points)
    pos.push_back((p - low) / step);
  long long budget = 80000000;
  for (auto &cell : src.cells) {
    auto [i, j, k, l] = cell.ids;
    Vec a = pos[i], b = pos[j], c = pos[k], e = pos[l];
    Vec u = Vec::crossProduct(c - a, e - a),
        v = Vec::crossProduct(e - a, b - a),
        t = Vec::crossProduct(b - a, c - a);
    float det = Vec::dotProduct(b - a, u);
    if (det * cell.volume <= 0)
      fail("INVALID_CELLS", "/surface", "Correct inverted flesh before fusion");
    u /= det;
    v /= det;
    t /= det;
    int lo[3], hi[3];
    for (int r = 0; r < 3; r++) {
      lo[r] = int(std::ceil(std::min({a[r], b[r], c[r], e[r]})));
      hi[r] = int(std::floor(std::max({a[r], b[r], c[r], e[r]})));
    }
    budget -=
        1LL * (hi[0] - lo[0] + 1) * (hi[1] - lo[1] + 1) * (hi[2] - lo[2] + 1);
    if (budget < 0)
      limit();
    for (int z = lo[2]; z <= hi[2]; z++)
      for (int y = lo[1]; y <= hi[1]; y++)
        for (int x = lo[0]; x <= hi[0]; x++) {
          Vec q = Vec(x, y, z) - a;
          float s = Vec::dotProduct(q, u), r = Vec::dotProduct(q, v),
                p = Vec::dotProduct(q, t);
          if (std::min({s, r, p, 1 - s - r - p}) >= -1e-5f)
            filled[x + 2 * w * y + 4 * plane * z] = 1;
        }
  }
  // Eight occupancy samples per coarse voxel, then a separable binomial blur.
  std::vector<float> field(N), scratch(N);
  for (int z = 0; z < d; z++)
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++) {
        int base = 2 * x + 4 * w * y + 8 * plane * z;
        for (int off : {0, 2 * w, 4 * plane, 4 * plane + 2 * w})
          field[x + w * y + plane * z] +=
              (filled[base + off] + filled[base + off + 1]) * .125f;
      }
  for (int stride : {1, w, plane}) {
    for (int i = 2 * stride; i < N - 2 * stride; i++)
      scratch[i] =
          (field[i - 2 * stride] + 4 * field[i - stride] + 6 * field[i] +
           4 * field[i + stride] + field[i + 2 * stride]) /
          16;
    field.swap(scratch);
  }
  Body out;
  std::unordered_map<uint64_t, int> cache;
  constexpr float iso = .331f;
  auto point = [&](int a) { return Vec(a % w, (a / w) % h, a / plane); };
  auto vertex = [&](int a, int b) {
    if (a > b)
      std::swap(a, b);
    auto [it, added] = cache.emplace((uint64_t(a) << 32) | unsigned(b),
                                     int(out.points.size()));
    if (added) {
      if (out.points.size() > 300000)
        limit();
      float t = (iso - field[a]) / (field[b] - field[a]);
      Vec q = point(a) + (point(b) - point(a)) * t;
      out.points.push_back(low + step * (2 * q + Vec(.5, .5, .5)));
    }
    return it->second;
  };
  // Split every cube around its main diagonal. Neighbours share edge vertices.
  auto tet = [&](int a, int b, int c, int e) {
    int inside[4]{}, outside[4]{}, m = 0, n = 0;
    for (int i : {a, b, c, e}) {
      if (field[i] > iso)
        inside[m++] = i;
      else
        outside[n++] = i;
    }
    if (!m || !n)
      return;
    Vec dir = point(outside[0]) - point(inside[0]);
    auto face = [&](int x, int y, int z) {
      auto normal = Vec::crossProduct(out.points[y] - out.points[x],
                                      out.points[z] - out.points[x]);
      if (Vec::dotProduct(normal, dir) < 0)
        std::swap(y, z);
      out.skin.push_back({x, y, z, 0, false});
    };
    if (m == 3)
      std::swap(inside, outside);
    auto edge = [&](int x, int y) { return vertex(inside[x], outside[y]); };
    if (m == 2) {
      int p = edge(0, 0), q = edge(0, 1), r = edge(1, 1), s = edge(1, 0);
      face(p, q, r);
      face(p, r, s);
    } else
      face(edge(0, 0), edge(0, 1), edge(0, 2));
  };
  int ring[] = {1, 1 + w, w, w + plane, plane, plane + 1, 1};
  for (int z = 0; z < d - 1; z++)
    for (int y = 0; y < h - 1; y++)
      for (int x = 0; x < w - 1; x++) {
        int a = x + y * w + z * plane, b = a + 1 + w + plane;
        bool mixed = (field[a] > iso) != (field[b] > iso);
        for (int j = 0; j < 6 && !mixed; j++)
          mixed = (field[a] > iso) != (field[a + ring[j]] > iso);
        if (mixed)
          for (int j = 0; j < 6; j++)
            tet(a, a + ring[j], a + ring[j + 1], b);
      }
  if (out.skin.empty())
    fail("SURFACE_EMPTY", "/surface", "Flesh too thin for grid");
  // Relax sampling ripples on the closed mesh, without moving the flesh.
  std::vector<Vec> sum(out.points.size());
  std::vector<int> degree(out.points.size());
  for (auto f : out.skin)
    for (int i : {f.a, f.b, f.c})
      degree[i] += 2;
  for (int pass = 0; pass < 6; pass++) {
    std::fill(sum.begin(), sum.end(), Vec{});
    for (auto f : out.skin) {
      auto &p = out.points;
      sum[f.a] += p[f.b] + p[f.c];
      sum[f.b] += p[f.a] + p[f.c];
      sum[f.c] += p[f.a] + p[f.b];
    }
    for (size_t i = 0; i < sum.size(); i++)
      out.points[i] = .5f * (out.points[i] + sum[i] / degree[i]);
  }
  return out;
}
} // namespace bfs
