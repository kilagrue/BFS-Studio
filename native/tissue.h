#pragma once
// Material points on the boundary of the bind volume. Skin has no role here.
namespace tissue {
struct Unit {
  Vec a, u, r;
  float den, slope, scale, blend, soft;
  bool cut;
  Rigid frame;
  QString name;
  Unit(O o, const std::map<QString, Rigid> &frames) {
    name = o["bone"].toString();
    frame = frames.at(name);
    a = point(o["a"]);
    r = point(o["radius"]);
    u = (point(o["b"]) - a) / r;
    den = std::max(1e-9f, u.lengthSquared());
    slope = o["end"].toDouble(1) - 1;
    scale = std::min({r.x(), r.y(), r.z()});
    blend = o["blend"].toDouble();
    cut = o["cut"].toBool();
    float stiffness = o["stiffness"].toDouble(50);
    if (stiffness < 0 || stiffness > 100)
      throw "invalid flesh stiffness";
    // Relative compression compliance of a layer scales with its thickness.
    soft = scale / (1 + stiffness);
  }
  float distance(Vec p) const {
    Vec v = (p - a) / r;
    float t = Vec::dotProduct(v, u) / den;
    if (slope != 0 && den > 1e-6f) {
      if (den > slope * slope)
        t += slope * (v - t * u).length() /
             std::sqrt(den * (den - slope * slope));
      else
        t = slope > 0 ? 1 : 0;
    }
    t = std::clamp(t, 0.f, 1.f);
    return ((v - t * u).length() - 1 - t * slope) * scale;
  }
};
struct Node {
  Vec bind, goal;
  float soft = 0;
  int unit = -1;
};
Node attach(Vec p, const std::vector<Unit> &units) {
  Node node;
  node.bind = p;
  float d = 1e4f, dominant = 0;
  for (int i = 0; i < int(units.size()); ++i) {
    const auto &u = units[i];
    float f = u.distance(p), prev = u.cut ? -d : d;
    float w = std::max(0.f, u.blend - std::abs(prev - f));
    float val = std::min(prev, f) - (u.blend > 0 ? w * w / (4 * u.blend) : 0);
    d = u.cut ? -val : val;
    float t = u.blend > 0
                  ? std::clamp(.5f + .5f * (prev - f) / u.blend, 0.f, 1.f)
                  : float(f < prev);
    if (!t)
      continue;
    node.goal += t * (u.frame.map(p) - node.goal);
    node.soft += t * (u.soft - node.soft);
    dominant *= 1 - t;
    if (t > dominant) {
      dominant = t;
      node.unit = i;
    }
  }
  if (node.unit < 0)
    throw "unbound material point";
  return node;
}
struct Box {
  Vec lo{1e6, 1e6, 1e6}, hi = -lo;
  std::vector<int> ids;
  void add(int i, Vec v) {
    ids.push_back(i);
    for (int k = 0; k < 3; k++) {
      lo[k] = std::min(lo[k], v[k]);
      hi[k] = std::max(hi[k], v[k]);
    }
  }
  bool near(Vec v, float r) const {
    for (int k = 0; k < 3; k++)
      if (v[k] < lo[k] - r || v[k] > hi[k] + r)
        return false;
    return true;
  }
};
struct Pair {
  int a, b;
  Vec n;
  float gap;
};
float dot(Vec a, Vec b) { return Vec::dotProduct(a, b); }
// For closed, consistently wound boundary meshes. A signed-volume
// diagnostic remains an estimate while the boundary intersects itself.
double volumeML(const std::vector<Vec> &v, const std::vector<Face> &tris) {
  double total = 0;
  for (auto f : tris) {
    auto a = v[f.a], b = v[f.b], c = v[f.c];
    double x = b.x() - a.x(), y = b.y() - a.y(), z = b.z() - a.z();
    double u = c.x() - a.x(), w = c.y() - a.y(), t = c.z() - a.z();
    total += a.x() * (y * t - z * w) + a.y() * (z * u - x * t) +
             a.z() * (x * w - y * u);
  }
  return std::abs(total) / 6000.;
}
// Recover the volume swept out by each connected contact neighbourhood.
// Contact nodes stay fixed. Only the surrounding free material can bulge.
void recover(const std::vector<Vec> &original, std::vector<Vec> &result,
             const std::vector<int> &active, const std::vector<Pair> &pairs,
             const std::vector<std::vector<int>> &neighbors,
             const std::vector<Face> &boundary, const std::vector<Node> &nodes,
             const std::vector<Unit> &units) {
  if (active.empty())
    return;
  std::vector<int> region(result.size(), -1), distance(result.size(), 1000),
      queue;
  for (int i : active)
    region[i] = -2;
  int groups = 0;
  for (int seed : active) {
    if (region[seed] != -2)
      continue;
    queue = {seed};
    region[seed] = groups;
    for (size_t k = 0; k < queue.size(); ++k) {
      for (int j : neighbors[queue[k]])
        if (region[j] == -2) {
          region[j] = groups;
          queue.push_back(j);
        }
    }
    ++groups;
  }
  queue.clear();
  auto mark = [&](int i) {
    if (distance[i]) {
      distance[i] = 0;
      queue.push_back(i);
    }
  };
  for (auto &p : pairs) {
    mark(p.a);
    mark(p.b);
  }
  for (size_t k = 0; k < queue.size(); ++k) {
    int i = queue[k];
    for (int j : neighbors[i])
      if (region[j] >= 0 && distance[j] > distance[i] + 1) {
        distance[j] = distance[i] + 1;
        queue.push_back(j);
      }
  }
  std::vector<Vec> normal(result.size());
  std::vector<double> loss(groups), area(groups);
  for (auto f : boundary) {
    int a = f.a, b = f.b, c = f.c;
    int group = std::max({region[a], region[b], region[c]});
    if (group < 0)
      continue;
    auto cross = [](Vec a, Vec b) { return Vec::crossProduct(a, b); };
    Vec x = original[b] - original[a], y = original[c] - original[a];
    Vec u = result[b] - result[a], v = result[c] - result[a];
    Vec n = cross(u, v);
    // Simpson integration of flux over linear triangle motion.
    Vec flux = (cross(x, y) + cross(x + u, y + v) + n) / 36;
    for (int i : {a, b, c}) {
      normal[i] += n / 6;
      loss[group] += dot(original[i] - result[i], flux);
    }
  }
  std::vector<float> factor(result.size());
  for (int i : active) {
    float t = std::clamp((distance[i] - 1) / 10.f, 0.f, 1.f);
    factor[i] =
        t * t * (3 - 2 * t) * std::clamp((35 - distance[i]) / 10.f, 0.f, 1.f);
    area[region[i]] += normal[i].length() * factor[i];
  }
  auto candidate = result;
  for (int i : active) {
    int g = region[i];
    if (loss[g] <= 0 || area[g] < 1)
      continue;
    double limit = .11 * units[nodes[i].unit].scale;
    candidate[i] += normal[i].normalized() *
                    float(factor[i] * std::min(limit, loss[g] / area[g]));
  }
  const double target = volumeML(original, boundary);
  for (int trial = 0; trial < 4; ++trial) {
    if (std::abs(volumeML(candidate, boundary) - target) <
            std::abs(volumeML(result, boundary) - target) &&
        audit::count(candidate, boundary) == 0) {
      result.swap(candidate);
      return;
    }
    for (int i : active)
      candidate[i] = (candidate[i] + result[i]) * .5f;
  }
}

O deform(const QJsonArray &fields, QQuaternion root,
         const std::map<QString, Rigid> &frames, std::vector<Vec> &points,
         const std::vector<Face> &boundary) {
  std::vector<Unit> units;
  for (auto entry : fields)
    units.emplace_back(entry.toObject(), frames);
  std::vector<Node> nodes;
  std::vector<Box> boxes(units.size());
  std::vector<std::vector<int>> neighbors(points.size());
  for (int i = 0; i < int(points.size()); ++i) {
    nodes.push_back(attach(points[i], units));
    auto &node = nodes.back();
    points[i] = node.goal;
  }
  for (auto tri : boundary) {
    int a = tri.a, b = tri.b, c = tri.c;

    neighbors[a].push_back(b);
    neighbors[b].push_back(c);
    neighbors[c].push_back(a);
  }
  // Diffuse only local transform discontinuities. A uniform rigid motion
  // leaves the boundary unchanged, even on high-curvature surfaces.
  std::vector<Vec> relaxed(points.size());
  for (int pass = 0; pass < 50; ++pass) {
    for (int i = 0; i < int(points.size()); ++i) {
      Vec mean;
      for (int j : neighbors[i]) {
        const auto &q = units[nodes[i].unit].frame.orientation;
        mean += points[j] + q * (nodes[i].bind - nodes[j].bind);
      }
      relaxed[i] = mean * (.61f / neighbors[i].size()) + .38f * points[i] +
                   .01f * nodes[i].goal;
    }
    points.swap(relaxed);
  }
  for (int i = 0; i < int(points.size()); ++i)
    boxes[nodes[i].unit].add(i, points[i]);
  const double beforeML = volumeML(points, boundary);
  int before = audit::count(points, boundary);
  std::vector<Pair> pairs;
  constexpr float reach = 104, clearance = 3.1f;
  // Broad phase on the posed flesh patches, narrow phase along co-rotated bind
  // separation.
  for (size_t a = 0; a < boxes.size(); ++a)
    for (size_t b = a + 1; b < boxes.size(); ++b) {
      auto &A = boxes[a];
      auto &B = boxes[b];
      if (A.ids.empty() || B.ids.empty() || units[a].name == units[b].name)
        continue;
      bool separated = false;
      for (int k = 0; k < 3; k++)
        if (A.lo[k] > B.hi[k] + reach || B.lo[k] > A.hi[k] + reach)
          separated = true;
      if (separated)
        continue;
      std::vector<int> subset;
      for (int j : B.ids)
        if (A.near(points[j], reach))
          subset.push_back(j);
      for (int i : A.ids) {
        if (!B.near(points[i], reach))
          continue;
        for (int j : subset) {
          Vec diff = points[j] - points[i];
          float d2 = diff.lengthSquared();
          if (d2 > reach * reach ||
              (nodes[i].bind - nodes[j].bind).lengthSquared() < 18 * 18)
            continue;

          Vec n = root * (nodes[j].bind - nodes[i].bind).normalized();
          float gap = dot(diff, n);
          if (gap >= clearance || d2 - gap * gap > 36)
            continue;
          pairs.push_back({i, j, n, gap});
        }
      }
    }
  std::vector<Vec> delta(points.size()), next(delta);
  std::vector<float> peak(points.size());
  std::vector<int> active;
  for (auto &p : pairs)
    for (int i : {p.a, p.b})
      if (!peak[i]) {
        active.push_back(i);
        peak[i] = 1;
      }
  for (int pass = 0; pass < 36; ++pass) {
    int end = active.size();
    for (int k = 0; k < end; ++k)
      for (int i : neighbors[active[k]])
        if (!peak[i]) {
          active.push_back(i);
          peak[i] = 1;
        }
  }
  // Smooth displacement over the flesh boundary, then project unilateral
  // constraints.
  for (int pass = 0; pass < 100; ++pass) {
    if (pass < 96) {
      for (int i : active) {
        Vec sum;
        for (int j : neighbors[i])
          sum += delta[j];
        next[i] = .39f * delta[i] + .608f * sum / float(neighbors[i].size());
      }
      delta.swap(next);
    }
    for (auto &p : pairs) {
      float penetration = clearance - p.gap - dot(delta[p.b] - delta[p.a], p.n);
      if (penetration <= 0)
        continue;
      float sa = nodes[p.a].soft, sb = nodes[p.b].soft;
      Vec move = p.n * (penetration / (sa + sb));
      delta[p.a] -= move * sa;
      delta[p.b] += move * sb;
    }
  }
  // Extend high contact displacements into their neighbourhood, bounding
  // the displacement gradient to prevent a compressed patch folding over.
  for (int pass = 0; pass < 38; pass++) {
    for (int i : active) {
      Vec best = delta[i];
      float mag = best.length();
      for (int j : neighbors[i]) {
        const float size = delta[j].length();
        const float allowed = .54f * (points[i] - points[j]).length();
        if (size > mag + allowed && dot(best, delta[j]) >= 0) {
          best = delta[j] * (1 - allowed / size);
          mag = size - allowed;
        }
      }
      next[i] = best;
    }
    delta.swap(next);
  }
  // Filter small folds in the correction without moving remote flesh.
  for (int pass = 0; pass < 4; ++pass) {
    for (int i : active) {
      Vec sum;
      for (int j : neighbors[i])
        sum += delta[j];
      next[i] = .45f * delta[i] + .55f * sum / float(neighbors[i].size());
    }
    delta.swap(next);
  }
  // A projection can fold nearby triangles. Relax just those patches and
  // accept a trial only when it reduces the independent intersection count.
  auto result = points;
  for (int i : active)
    result[i] += delta[i];
  std::set<int> involved;
  int after = audit::count(result, boundary, &involved);
  for (int trial = 0; trial < 4 && after > 0 && after < 500; ++trial) {
    auto candidate = result;
    auto patch = involved;
    for (int i : involved)
      for (int j : neighbors[i])
        patch.insert(j);
    for (int iteration = 0; iteration < 3 + trial * 4; ++iteration) {
      for (int i : patch) {
        Vec mean;
        for (int j : neighbors[i])
          mean += candidate[j];
        next[i] =
            .35f * candidate[i] + .65f * mean / float(neighbors[i].size());
      }
      for (int i : patch)
        candidate[i] = next[i];
    }
    std::set<int> affected;
    int count = audit::count(candidate, boundary, &affected);
    if (count < after) {
      after = count;
      involved.swap(affected);
      result.swap(candidate);
      for (int i : patch) {
        delta[i] = result[i] - points[i];
        if (!peak[i]) {
          active.push_back(i);
          peak[i] = 1;
        }
      }
    }
  }
  double compressedML = volumeML(result, boundary);
  if (after == 0)
    recover(points, result, active, pairs, neighbors, boundary, nodes, units);
  for (int i : active)
    delta[i] = result[i] - points[i];
  float residual = 0, depth = 0;
  std::map<QString, float> changed;
  for (auto &p : pairs) {
    depth = std::max(depth, -p.gap);
    residual = std::max(residual, -p.gap - dot(delta[p.b] - delta[p.a], p.n));
  }
  for (int i : active) {
    points[i] = result[i];
    auto &d = changed[units[nodes[i].unit].name];
    d = std::max(d, delta[i].length());
  }
  O peaks;
  for (auto &[key, d] : changed)
    if (d > .01f)
      peaks[key] = d;
  return {{"volumeBeforeML", beforeML},
          {"compressedML", compressedML},
          {"volumeAfterML", volumeML(points, boundary)},
          {"crossingsBefore", before},
          {"crossingsAfter", after},
          {"constraints", int(pairs.size())},
          {"peakSampleOverlapMM", depth},
          {"remainingSampleOverlapMM", residual},
          {"peakMovementMM", peaks}};
}
} // namespace tissue
