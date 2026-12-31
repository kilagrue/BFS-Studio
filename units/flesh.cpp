#include "gap.h"
#include "units.h"
#include <QQuaternion>
#include <algorithm>
#include <cmath>
namespace bfs::units {
namespace {
struct Node {
  Vec x, goal, gradient;
  double mass = 0, spring = 0, drag = 0;
  bool fixed = false;
};
struct Body {
  S id;
  const Cell *cell;
  std::vector<Node *> nodes;
  std::vector<std::vector<Node *>> faces;
  std::vector<Vec> obstacleAxes;
  std::vector<Node *> mobile;
  float weights[4] = {};
  double strength = -1, target = 1;
  double volumeLimit = 0, floorQuality = 0, strainLimit = 0;
  Vec low, high, envelopeLow, envelopeHigh;
  bool escapes() const {
    for (int i = 0; i < 3; ++i)
      if (low[i] < envelopeLow[i] || high[i] > envelopeHigh[i])
        return true;
    return false;
  }
  void updateBounds() {
    low = high = nodes.front()->x;
    for (const Node *p : nodes) {
      for (int i = 0; i < 3; ++i) {
        low[i] = std::min(low[i], p->x[i]);
        high[i] = std::max(high[i], p->x[i]);
      }
    }
  }
  bool separated(const Body &other) const {
    for (int i = 0; i < 3; ++i)
      if (high[i] <= other.low[i] || other.high[i] <= low[i])
        return true;
    return false;
  }
};
using V = QVector3D;
template <class F> void eachEdge(const Body &b, F sample) {
  if (b.cell->kind == Kind::SoftHex) {
    for (int i = 0; i < 4; ++i) {
      sample(i, (i + 1) % 4);
      sample(i + 4, (i + 1) % 4 + 4);
      sample(i, i + 4);
    }
  } else {
    for (int i = 0; i < 4; ++i)
      for (int j = i + 1; j < 4; ++j)
        sample(i, j);
  }
}

struct EdgeLimit {
  Node *a, *b;
  double rest, limit;
  bool project() const {
    V delta = b->x - a->x;
    double length = delta.length();
    double ratio = length / rest;
    double excess = ratio - std::clamp(ratio, 1 - limit, 1 + limit);
    if (std::abs(excess) <= 1e-5)
      return true;
    double wa = a->fixed ? 0 : 1 / a->mass;
    double wb = b->fixed ? 0 : 1 / b->mass;
    if (wa + wb > 0 && length > 1e-9) {
      V correction = delta * float(excess / ratio);
      a->x += correction * float(wa / (wa + wb));
      b->x -= correction * float(wb / (wa + wb));
    }
    return false;
  }
};


auto dot = V::dotProduct;
auto cross = V::crossProduct;
// Project the signed triple product of unit edges onto a lower bound.
// The derivative of normalization removes the axial gradient.
bool guardCorners(Body &b) {
  bool satisfied = true;
  for (int i = 0; i < 8; ++i) {
    int ring = i & 4;
    Node *p[] = {b.nodes[i], b.nodes[ring + (i + 1) % 4],
                 b.nodes[ring + (i + 3) % 4], b.nodes[i ^ 4]};
    V e[3], g[4];
    float length[3];
    for (int j = 0; j < 3; ++j) {
      e[j] = p[j + 1]->x - p[0]->x;
      length[j] = e[j].length();
      if (!(length[j] > 1e-8f))
        return false;
      e[j] /= length[j];
    }
    float sign = ring ? -1.f : 1.f;
    float q = sign * dot(cross(e[0], e[1]), e[2]);
    if (q >= b.floorQuality - 1e-5)
      continue;
    satisfied = false;
    for (int j = 0; j < 3; ++j) {
      g[j + 1] = (sign * cross(e[(j + 1) % 3], e[(j + 2) % 3]) -
                  q * e[j]) / length[j];
      g[0] -= g[j + 1];
    }
    double denom = 0;
    for (int j = 0; j < 4; ++j)
      if (!p[j]->fixed)
        denom += g[j].lengthSquared() / p[j]->mass;
    if (denom > 1e-12)
      for (int j = 0; j < 4; ++j)
        if (!p[j]->fixed)
          p[j]->x += g[j] * float((b.floorQuality - q) / (denom * p[j]->mass));
  }
  return satisfied;
}
// Sample the signed scaled Jacobian at all eight soft-hex corners.
// A positive integrated volume can hide a locally folded corner.
void reportHexCorners(const Body &b, O &report) {
  double minimum = 2;
  int worst = 0;
  for (int i = 0; i < 8; ++i) {
    int ring = i & 4;
    Vec p = b.nodes[i]->x;
    Vec next = b.nodes[ring + (i + 1) % 4]->x - p;
    Vec prev = b.nodes[ring + (i + 3) % 4]->x - p;
    Vec up = b.nodes[i ^ 4]->x - p;
    if (ring)
      up = -up;
    double scale = double(next.length()) * prev.length() * up.length();
    double quality = scale > 0 ? dot(cross(next, prev), up) / scale : 0;
    quality = std::clamp(quality, -1., 1.);
    if (quality < minimum) {
      minimum = quality;
      worst = i;
    }
  }
  report["minCornerJacobian"] = minimum;
  report["worstCorner"] = b.cell->points[worst];
}
V read(A a) {
  return {float(a[0].toDouble()), float(a[1].toDouble()),
          float(a[2].toDouble())};
}
// A unit material line in rest space maps to the weighted sum of
// deformed edges. Its length is invariant under rigid motion.
double fiber(Body &b, double gain) {
  V line;
  double denom = 0;
  for (int i = 0; i < 4; ++i) {
    auto p = b.nodes[i];
    line += (p->x - b.nodes[0]->x) * b.weights[i];
    if (!p->fixed)
      denom += b.weights[i] * b.weights[i] / p->mass;
  }
  double len = line.length();
  if (gain > 0 && len > 1e-8 && denom > 0) {
    for (int i = 0; i < 4; ++i) {
      auto p = b.nodes[i];
      if (!p->fixed)
        p->x -= line * float(gain * b.strength * (len - b.target) *
                             b.weights[i] / (len * denom * p->mass));
    }
  }
  return len - 1;
}
// Average both diagonals of warped quads. The reference origin is held
// constant during differentiation of the closed surface integral.
double volume(Body &b, bool project, double limit = 0) {
  // Constraints execute serially. Reset even shared nodes before each
  // projection, and never allocate gradient maps inside the solver loop.
  if (project)
    for (auto p : b.mobile)
      p->gradient = {};
  V origin = b.nodes.front()->x;
  double sum = 0;
  for (auto &f : b.faces) {
    int n = f.size();
    for (int i = 0; i < (n == 3 ? 1 : 4); ++i) {
      Node *a = f[i], *p = f[(i + 1) % n], *q = f[(i + 2) % n];
      V x = a->x - origin, y = p->x - origin, z = q->x - origin;
      float w = n == 3 ? 1.f / 6 : 1.f / 12;
      sum += w * dot(x, cross(y, z));
      if (project) {
        if (!a->fixed) a->gradient += w * cross(y, z);
        if (!p->fixed) p->gradient += w * cross(z, x);
        if (!q->fixed) q->gradient += w * cross(x, y);
      }
    }
  }
  if (!project)
    return sum;
  // A pooled cell may redistribute volume inside its material band.
  const double rest = b.cell->volume;
  const double target = std::clamp(sum, rest * (1-limit), rest * (1+limit));
  if (target == sum)
    return sum;
  double d = 0;
  for (auto p : b.mobile)
    d += p->gradient.lengthSquared() / p->mass;
  if (d > 0)
    for (auto p : b.mobile)
      p->x += p->gradient * float((target - sum) / (d * p->mass));
  return sum;
}
struct Contact {
  V n;
  float depth = INFINITY, top = 0;
};
// All triples include all convex hull faces. All point pairs include every
// hull edge, including diagonal edges introduced by deformation.
Contact overlap(const Body &a, const Body &b, double tolerance = 0) {
  Contact hit;
  auto test = [&](V n) {
    if (n.lengthSquared() < 1e-16f)
      return true;
    n /= std::sqrt(n.lengthSquared());
    float lo = INFINITY, hi = -INFINITY, l = INFINITY, h = -INFINITY;
    for (auto p : a.nodes) {
      float t = dot(n, p->x);
      lo = std::min(lo, t);
      hi = std::max(hi, t);
    }
    for (auto p : b.nodes) {
      float t = dot(n, p->x);
      l = std::min(l, t);
      h = std::max(h, t);
    }
    if (hi - l < hit.depth)
      hit = {n, hi - l, hi};
    if (h - lo < hit.depth)
      hit = {-n, h - lo, -lo};
    return hit.depth > tolerance;
  };
  if (!test({1, 0, 0}) || !test({0, 1, 0}) || !test({0, 0, 1}))
    return hit;
  // Face-attached flesh frequently touches a rigid plane exactly. Check
  // obstacle normals before the quadratic edge-pair pass. Only obstacle
  // bodies constructed by deform carry these cached separating axes.
  const Contact beforeFaces = hit;
  for (auto n : b.obstacleAxes)
    if (!test(n))
      return hit;
  // Keep the original minimum-axis tie breaking for penetrating pairs.
  hit = beforeFaces;
  std::vector<V> edges[2];
  int k = 0;
  for (auto body : {&a, &b}) {
    auto &v = body->nodes;
    for (size_t i = 0; i < v.size(); ++i)
      for (size_t j = 0; j < i; ++j) {
        V e = v[j]->x - v[i]->x;
        edges[k].push_back(e);
        for (size_t s = 0; s < j; ++s)
          if (!test(cross(e, v[s]->x - v[i]->x)))
            return hit;
      }
    ++k;
  }
  for (auto e : edges[0])
    for (auto f : edges[1])
      if (!test(cross(e, f)))
        return hit;
  return hit;
}
void separate(Body &a, Body &b, Contact c, Motion::Reaction *reaction, double dt) {
  double ma = 0, mb = 0;
  float low = c.top - c.depth, high = c.top;
  for (auto p : a.nodes) {
    float t = dot(c.n, p->x);
    if (p->fixed)
      low = std::max(low, t);
    else if (t > c.top - c.depth)
      ma += p->mass;
  }
  for (auto p : b.nodes) {
    float t = dot(c.n, p->x);
    if (p->fixed)
      high = std::min(high, t);
    else if (t < c.top)
      mb += p->mass;
  }
  if (low > high || ma + mb == 0)
    return;
  float plane = std::clamp(c.top - float(mb / (ma + mb)) * c.depth, low, high);
  for (auto p : a.nodes)
    if (!p->fixed) {
      Vec before = p->x;
      p->x -= c.n * std::max(0.f, dot(c.n, p->x) - plane);
      if (reaction) {
        // Equal and opposite momentum of the actual node correction.
        Vec impulse = (before - p->x) * float(.001 * p->mass / dt);
        reaction->impulseNs += impulse;
        reaction->momentNms += cross(before * .001f, impulse);
      }
    }
  for (auto p : b.nodes)
    if (!p->fixed)
      p->x += c.n * std::max(0.f, plane - dot(c.n, p->x));
}
// Clip every edge against the other convex body's outward half-spaces.
// The mean of intersection vertices lies inside both solids.
V witness(const Body &a, const Body &b) {
  V total;
  int count = 0;
  auto clip = [&](const Body &from, const Body &to) {
    for (auto &f : from.faces)
      for (size_t i = 0; i < f.size(); i++) {
        V p = f[i]->x, d = f[(i + 1) % f.size()]->x - p;
        double lo = 0, hi = 1;
        for (auto &face : to.faces) {
          V v = face[0]->x;
          V n = cross(face[1]->x - v, face[2]->x - v).normalized();
          double dist = dot(n, p - v), slope = dot(n, d);
          if (slope > 1e-10)
            hi = std::min(hi, -dist / slope);
          else if (slope < -1e-10)
            lo = std::max(lo, -dist / slope);
          else if (dist > 1e-5) {
            lo = 2;
            break;
          }
        }
        if (lo <= hi) {
          total += p + d * float((lo + hi) * .5);
          ++count;
        }
      }
  };
  clip(a, b);
  clip(b, a);
  if (!count)
    throw O{{"message", "unresolved contact geometry"}, {"id", a.id}};
  return total / float(count);
}
} // namespace
A Model::rigidContacts(const O &world) const {
  std::map<S, Node> nodes;
  std::vector<Body> solids;
  for (auto &[id, c] : cells) {
    if (c.kind != Kind::RigidTet && c.kind != Kind::RigidHex)
      continue;
    Body b{id, &c};
    for (auto key : c.points) {
      auto &node = nodes[key];
      node.x = read(world.value(key).toArray());
      b.nodes.push_back(&node);
    }
    for (auto f : boundary(c.points)) {
      b.faces.emplace_back();
      for (auto key : f)
        b.faces.back().push_back(&nodes.at(key));
    }
    solids.push_back(b);
  }
  A contacts;
  auto arr = [](V v) { return A{v.x(), v.y(), v.z()}; };
  for (size_t i = 0; i < solids.size(); i++)
    for (size_t j = i + 1; j < solids.size(); j++) {
      const auto &a = solids[i], &b = solids[j];
      auto hit = overlap(a, b);
      if (hit.depth <= 1e-4f)
        continue;
      contacts.append(O{{"a", a.id},
                        {"b", b.id},
                        {"depthMM", hit.depth},
                        {"normal", arr(hit.n)},
                        {"pointMM", arr(witness(a, b))}});
    }
  return contacts;
}
O Model::deform(const O &controls, Motion *state, double dt, double omega,
                double damping, const O &activation, double contactToleranceMM,
                Motion *initial) const {
  O unused = activation, targets;
  for (auto key : activation.keys()) {
    double a = activation[key].toDouble(-1);
    if (!(a >= 0 && a <= 1))
      throw O{{"id", key},
              {"field", "activation"},
              {"message", "expected level in [0,1]"}};
  }
  O result = pose(controls), frames = result["frames"].toObject(),
    world = result["points"].toObject();
  std::map<S, Node> nodes;
  std::vector<Body> bodies;
  for (auto &[id, c] : cells) {
    if (c.kind != Kind::SoftTet && c.kind != Kind::SoftHex)
      continue;
    if (!frames.contains(c.host))
      throw O{{"id", id},
              {"field", "bone"},
              {"message", "attach to link or rigid solid"}};
    O f = frames[c.host].toObject();
    auto r = f["xyzw"].toArray();
    QQuaternion q(r[3].toDouble(), read(r));
    Body b{id, &c};
    auto mat = c.source.value("material").toObject();
    b.strainLimit = mat.value("strainLimit").toDouble();
    b.floorQuality = mat.value("cornerFloor").toDouble();
    double w = mat.isEmpty()
                   ? omega
                   : mat.value("frequencyHz").toDouble() * 6.283185307179586;
    double ratio = mat.value("dampingRatio").toDouble(damping);
    for (auto key : c.points) {
      auto &p = nodes[key];
      double m = c.mass / c.points.size();
      p.mass += m;
      p.spring += m * w * w;
      p.drag += m * 2 * ratio * w;
      Vec rest = points.at(key);
      Vec goal = q.rotatedVector(rest) + read(f["translation"].toArray());
      if (c.source.contains("secondBone") && !world.contains(key)) {
        S other = c.source.value("secondBone").toString();
        O frame = frames.value(other).toObject();
        A rot = frame["xyzw"].toArray();
        Vec end =
            QQuaternion(rot[3].toDouble(), read(rot)).rotatedVector(rest) +
            read(frame["translation"].toArray());
        auto distance = [&](S bone) {
          float d = INFINITY;
          for (auto anchor : c.points)
            if (cells.at(bone).points.contains(anchor))
              d = std::min(d, (rest - points.at(anchor)).length());
          return d;
        };
        float a = distance(c.host), b = distance(other);
        goal += (end - goal) * (a + b > 0 ? a / (a + b) : .5f);
      }
      p.goal += float(m) * goal;
      p.fixed = world.contains(key);
      b.nodes.push_back(&p);
    }
    for (auto face : boundary(c.points)) {
      b.faces.emplace_back();
      for (auto key : face)
        b.faces.back().push_back(&nodes.at(key));
    }
    if (c.source.contains("fiber")) {
      O spec = c.source.value("fiber").toObject();
      b.strength = spec.value("strength").toDouble();
      if (spec.contains("bundle")) {
        S name = spec.value("bundle").toString();
        unused.remove(name);
        b.target = 1 - activation.value(name).toDouble() *
                           spec.value("maxShortening").toDouble();
        targets[id] = b.target - 1;
      }
      V axis = read(spec.value("axis").toArray());
      axis /= axis.length();
      auto edge = [&](int i) {
        return points.at(c.points[i]) - points.at(c.points[0]);
      };
      V u = edge(1), v = edge(2), z = edge(3);
      double det = dot(u, cross(v, z));
      if (!(det > 0))
        throw O{{"id", id}, {"message", "singular fiber basis"}};
      b.weights[1] = dot(axis, cross(v, z)) / det;
      b.weights[2] = dot(axis, cross(z, u)) / det;
      b.weights[3] = dot(axis, cross(u, v)) / det;
      b.weights[0] = -b.weights[1] - b.weights[2] - b.weights[3];
    }
    bodies.push_back(b);
  }
  if (!unused.isEmpty())
    throw O{{"field", "activation"},
            {"id", unused.keys().first()},
            {"message", "unknown bundle"}};
  if (!targets.isEmpty())
    result["targetStrain"] = targets;
  for (auto &[key, p] : nodes) {
    p.goal = p.fixed ? read(world[key].toArray()) : p.goal / float(p.mass);
    p.x = p.goal;
    if (state) {
      auto [it, added] = state->samples.try_emplace(
          key, Motion::Sample{points.at(key), {}, points.at(key)});
      const auto &old = it->second;
      if (!p.fixed) {
        // Backward Euler spring and dashpot relative to the moving attachment.
        double k = p.spring / p.mass * dt * dt, d = p.drag / p.mass * dt;
        p.x = old.x + (float(dt) * old.v + float(k) * (p.goal - old.x) +
                       float(d) * (p.goal - old.goal)) /
                          float(1 + k + d);
      }
    }
  }
  // Kinematic obstacles share attachment nodes and have zero solver mobility.
  std::map<S, Node> obstacleNodes;
  std::vector<Body> obstacles;
  double boneTravel = 0;
  if (!bodies.empty())
    for (auto &[id, c] : cells) {
      if (c.kind != Kind::RigidHex && c.kind != Kind::RigidTet)
        continue;
      Body bone{id, &c};
      for (auto key : c.points) {
        if (nodes.count(key)) {
          bone.nodes.push_back(&nodes.at(key));
          continue;
        }
        auto &p = obstacleNodes[key];
        p.x = read(world[key].toArray());
        p.fixed = true;
        bone.nodes.push_back(&p);
      }
      for (const auto &face : boundary(c.points)) {
        Vec p = bone.nodes[c.points.indexOf(face[0])]->x;
        Vec q = bone.nodes[c.points.indexOf(face[1])]->x;
        Vec r = bone.nodes[c.points.indexOf(face[2])]->x;
        bone.obstacleAxes.push_back(cross(q - p, r - p));
      }
      obstacles.push_back(bone);
    }
  if (state)
    for (auto &[key, p] : obstacleNodes) {
      auto [it, added] = state->samples.try_emplace(
          key, Motion::Sample{points.at(key), {}, points.at(key)});
      boneTravel = std::max(boneTravel, double((p.x - it->second.x).length()));
      it->second.x = p.x;
    }
  for (auto &b : obstacles)
    b.updateBounds();
  // Conservative per-solve candidate list. Padding affects rebuild
  // frequency only. The exact bounds and SAT still decide every contact.
  struct Pair {
    Body *a, *b;
    size_t order;
  };
  std::vector<Pair> pairs;
  bool ready = false;
  auto refreshBounds = [&]() {
    bool rebuild = !ready;
    for (auto &body : bodies) {
      body.updateBounds();
      rebuild = rebuild || body.escapes();
    }
    if (!rebuild)
      return false;
    ready = true;
    pairs.clear();
    const Vec padding(.25f, .25f, .25f);
    for (auto &body : bodies) {
      body.envelopeLow = body.low - padding;
      body.envelopeHigh = body.high + padding;
    }
    size_t order = 0;
    auto consider = [&](Body &a, Body &b, bool rigid) {
      ++order;
      for (int i = 0; i < 3; ++i)
        if (a.envelopeHigh[i] <= (rigid ? b.low[i] : b.envelopeLow[i]) ||
            (rigid ? b.high[i] : b.envelopeHigh[i]) <= a.envelopeLow[i])
          return;
      if (!rigid)
        for (auto p : a.nodes)
          for (auto q : b.nodes)
            if (p == q)
              return;
      pairs.push_back({&a, &b, order});
    };
    // bodies follow the ordered cell map, preserving correction order.
    for (size_t i = 0; i < bodies.size(); ++i)
      for (size_t j = i + 1; j < bodies.size(); ++j)
        consider(bodies[i], bodies[j], false);
    for (auto &a : bodies)
      for (auto &b : obstacles)
        consider(a, b, true);
    return true;
  };
  A boneHits;
  O stats;
  bool validCorners = true, validStrain = true;
  // A shared edge obeys the intersection of the incident material ranges.
  std::map<std::pair<S,S>, EdgeLimit> limits;
  for (const auto &b : bodies) {
    if (b.strainLimit <= 0)
      continue;
    eachEdge(b, [&](int i, int j) {
      const auto &ids = b.cell->points;
      auto key = std::minmax(ids[i], ids[j]);
      auto [it, added] = limits.emplace(key, EdgeLimit{
          b.nodes[i], b.nodes[j], (points.at(ids[i])-points.at(ids[j])).length(),
          b.strainLimit});
      if (!added)
        it->second.limit = std::min(it->second.limit, b.strainLimit);
    });
  }
  double residual = 0, worst = 0;
  // Sum oriented faces for a shared pressure constraint. Internal
  // triangle gradients cancel. Collision geometry remains per tetrahedron.
  std::map<S, Body> pools;
  std::map<S, Cell> totals;
  std::vector<Body *> constraints;
  std::map<S, S> roots;
  for (auto &b : bodies) {
    S root = b.id;
    while (cells.at(root).source.value("poolWithUnder").toBool()) {
      if (roots.count(root)) {
        root = roots.at(root);
        break;
      }
      root = cells.at(root).source.value("under").toString();
    }
    roots[b.id] = root;
    auto &group = pools[root];
    auto &total = totals[root];
    total.volume += b.cell->volume;
    group.cell = &total;
    group.nodes.push_back(b.nodes.front());
    group.faces.insert(group.faces.end(), b.faces.begin(), b.faces.end());
  }
  for (auto &b : bodies)
    if (b.id == roots.at(b.id))
      constraints.push_back(pools.at(b.id).nodes.size() > 1 ? &pools.at(b.id)
                                                            : &b);
  // Pooled cells have only representative nodes in their nodes vector.
  // Gather from faces, preserving the previous map's summation order.
  for (auto b : constraints) {
    auto &list = b->mobile;
    for (const auto &face : b->faces)
      for (auto p : face)
        if (!p->fixed)
          list.push_back(p);
    std::sort(list.begin(), list.end(), std::less<Node *>{});
    list.erase(std::unique(list.begin(), list.end()), list.end());
  }
  std::vector<Body *> bounded;
  for (auto &b : bodies) {
    b.volumeLimit = b.cell->source.value("material").toObject().value("volumeLimit").toDouble();
    if (b.volumeLimit > 0 && pools.at(roots.at(b.id)).nodes.size() > 1) {
      bounded.push_back(&b);
      for (auto p : b.nodes)
        if (!p->fixed)
          b.mobile.push_back(p);
    }
  }
  A fleshHits;
  // Track solver correction requests separately from first-pass contacts.
  std::map<std::pair<S,S>, O> corrections;
  int contacts = 0;
  const int iterations = pools.size() == bodies.size() ? 120 : 600;
  for (int i = 0; i <= iterations; ++i) {
    if (!state && i < 32)
      for (auto &[key, p] : nodes)
        if (!p.fixed)
          p.x += .08f * (p.goal - p.x);
    bool settled = true;
    for (const auto &entry : limits)
      settled &= entry.second.project();
    for (auto &b : bodies)
      if (b.floorQuality > 0)
        settled &= guardCorners(b);
    for (auto &b : bodies) {
      if (b.strength >= 0 && i < (state ? 1 : 32))
        fiber(b, state ? std::min(1., dt * dt * 14400) : .35);
    }
    for (auto b : bounded) {
      double before = volume(*b, true, b->volumeLimit);
      settled &= std::abs(before / b->cell->volume - 1) <= b->volumeLimit + 1e-6;
    }
    for (auto ptr : constraints) {
      auto &b = *ptr;
      double before = volume(b, true);
      settled &= std::abs(before / b.cell->volume - 1) < 1e-6;
    }
    // A settled pass has no contact corrections. Record the actual gap
    // violation even for pairs within the requested numerical tolerance.
    residual = 0;
    refreshBounds();
    for (size_t next = 0; next < pairs.size();) {
      auto [a, b, order] = pairs[next++];
      if (a->separated(*b))
        continue;
      // An axis below tolerance rules out a correction, even when other
      // axes could lower the reported residual. Only skip the exact SAT
      // minimum on passes that cannot supply the returned residual.
      const bool intermediate = i < iterations && (!state || !settled);
      auto c = overlap(*a, *b, intermediate ? contactToleranceMM : 0);
      if (c.depth <= 0)
        continue;
      if (c.depth <= contactToleranceMM) {
        residual = std::max(residual, double(c.depth));
        continue;
      }
      settled = false;
      if (i == 0 && c.depth > 1e-5f) {
        ++contacts;
        if (b->cell->kind == Kind::RigidHex || b->cell->kind == Kind::RigidTet)
          boneHits.append(
              O{{"bone", b->id}, {"flesh", a->id}, {"depthMM", c.depth}});
        else
          fleshHits.append(O{{"a", a->id}, {"b", b->id}, {"depthMM", c.depth}});
      }
      if (i < iterations) {
        if (state && (b->cell->kind == Kind::SoftHex || b->cell->kind == Kind::SoftTet)) {
          auto &hit = corrections[{a->id, b->id}];
          if (hit.isEmpty())
            hit = O{{"a", a->id}, {"b", b->id}, {"firstPass", i + 1}};
          hit["passes"] = hit.value("passes").toInt() + 1;
          hit["peakDepthMM"] = std::max(double(c.depth), hit.value("peakDepthMM").toDouble());
        }
        separate(*a, *b, c,
                 state && state->collectReactions &&
                         (b->cell->kind == Kind::RigidHex || b->cell->kind == Kind::RigidTet)
                     ? &state->reactions[b->id] : nullptr, dt);
        // Corrections can move neighbors through shared nodes.
        if (refreshBounds()) {
          // Resume after this pair even when neighbors entered the list.
          next = std::upper_bound(pairs.begin(), pairs.end(), order,
              [](size_t key, const Pair &p) { return key < p.order; }) - pairs.begin();
        }
      }
      else
        residual = std::max(residual, double(c.depth));
    }
    if (state && settled)
      break;
  }
  if (state) {
    double travel = boneTravel, speed = 0, springJ = 0;
    for (auto &[key, p] : nodes) {
      auto &old = state->samples.at(key);
      Vec v = (p.x - old.x) / float(dt);
      travel = std::max({travel, double((p.x - old.x).length()),
                         double((p.goal - old.goal).length())});
      if (!std::isfinite(v.length()) || !std::isfinite(p.goal.length()))
        throw O{{"message", "nonfinite motion"}};
      speed = std::max(speed, double(v.length()));
      if (!p.fixed)
        springJ += .5e-6 * p.spring * (p.x - p.goal).lengthSquared();
      old = {p.x, v, p.goal};
    }
    result["fleshSpringJ"] = springJ;
    result["travelMM"] = travel;
    result["maxSpeedMMs"] = speed;
  }
  for (auto &b : bodies) {
    double v = volume(b, false);
    if (!(v > 0) || !std::isfinite(v))
      throw O{{"id", b.id},
              {"field", "volume"},
              {"message", "collapsed or inverted cell"}};
    double error = std::abs(v / b.cell->volume - 1);

    O report{{"volumeMM3", v}, {"relativeError", error}, {"massKg", b.cell->mass}};
    if (b.volumeLimit > 0) {
      double excess = std::max(0., error - b.volumeLimit);
      report["volumeLimitExcess"] = excess;
      worst = std::max(worst, excess);
    }
    // Include internal tissue edges even when no skin references them.
    const auto &ids = b.cell->points;
    double low = INFINITY, high = -INFINITY;
    int loA = 0, loB = 0, hiA = 0, hiB = 0;
    auto sample = [&](int a, int d) {
      double rest = (points.at(ids[a]) - points.at(ids[d])).length();
      double strain = (b.nodes[a]->x - b.nodes[d]->x).length() / rest - 1.;
      if (strain < low) {
        low = strain;
        loA = a;
        loB = d;
      }
      if (strain > high) {
        high = strain;
        hiA = a;
        hiB = d;
      }
    };
    eachEdge(b, sample);
    if (b.strainLimit > 0) {
      double excess = std::max(0., std::max(high, -low) - b.strainLimit);
      report["strainExcess"] = excess;
      validStrain &= excess <= 1e-4;
    }
    report["edgeStrain"] = O{{"min", low}, {"max", high},
                             {"minEdge", A{ids[loA], ids[loB]}},
                             {"maxEdge", A{ids[hiA], ids[hiB]}}};
    if (b.cell->kind == Kind::SoftHex)
      reportHexCorners(b, report);
    if (b.floorQuality > 0)
      validCorners &= report.value("minCornerJacobian").toDouble() >= b.floorQuality - 1e-4;
    stats[b.id] = report;
  }
  O poolErrors;
  for (auto &[key, pool] : pools) {
    double residualVolume =
        std::abs(volume(pool, false) / pool.cell->volume - 1);
    worst = std::max(worst, residualVolume);
    if (pool.nodes.size() > 1)
      poolErrors[key] = residualVolume;
  }
  if (!poolErrors.isEmpty())
    result["poolRelativeError"] = poolErrors;
  O strains;
  for (auto &b : bodies)
    if (b.strength >= 0)
      strains[b.id] = fiber(b, 0);
  if (!strains.isEmpty())
    result["fiberStrain"] = strains;
  for (auto &[key, p] : nodes)
    world[key] = A{p.x.x(), p.x.y(), p.x.z()};
  result["points"] = world;
  result["flesh"] = stats;
  // Read-only skin diagnostics. Average both triangulations of warped quads
  // so the result is invariant under cyclic vertex renumbering.
  O skinAreas;
  for (const auto &[id, cell] : cells) {
    if (cell.kind != Kind::Triangle && cell.kind != Kind::Quad)
      continue;
    auto area = [&](bool rest) {
      auto vertex = [&](int i) {
        const auto &key = cell.points[i % cell.points.size()];
        return rest ? points.at(key) : nodes.at(key).x;
      };
      auto triangle = [&](int i) {
        Vec a = vertex(i);
        return .5 * cross(vertex(i + 1) - a, vertex(i + 2) - a).length();
      };
      if (cell.kind == Kind::Triangle)
        return triangle(0);
      return .5 * (triangle(0) + triangle(1) + triangle(2) + triangle(3));
    };
    double current = area(false), initial = area(true);
    // Signed engineering strain follows the skin's ordered perimeter.
    A strain;
    for (int i = 0; i < cell.points.size(); ++i) {
      const auto &a = cell.points[i];
      const auto &b = cell.points[(i + 1) % cell.points.size()];
      double rest = (points.at(a) - points.at(b)).length();
      strain.append((nodes.at(a).x - nodes.at(b).x).length() / rest - 1);
    }
    skinAreas[id] = O{{"areaMM2", current},
                      {"areaRatio", current / initial},
                      {"edgeStrain", strain}};
  }
  if (!skinAreas.isEmpty())
    result["skinAreas"] = skinAreas;
  result["boneContacts"] = boneHits;
  result["fleshContacts"] = fleshHits;
  if (state) {
    A applied;
    for (const auto &entry : corrections)
      applied.append(entry.second);
    result["fleshCorrections"] = applied;
  }
  result["initialContacts"] = contacts;
  if (initial) {
    // Keep the uncompressed attachment goals distinct from solved positions.
    initial->controls = controls;
    for (const auto &[key, p] : nodes)
      initial->samples[key] = Motion::Sample{p.x, {}, p.goal};
    for (const auto &[key, p] : obstacleNodes)
      initial->samples[key] = Motion::Sample{p.x, {}, p.x};
  }
  result["penetrationMM"] = residual;
  result["converged"] = validCorners && validStrain && residual <= 1e-4 && worst <= 1e-4;
  return result;
}
// Interpolate scalar drives rather than world positions to preserve rigidity.
O Model::step(Motion &state, const O &req) const {
  auto fail = [](S reason) { throw O{{"message", reason}}; };
  auto number = [&](S key, double fallback, double low, double high) {
    double v = req.contains(key) ? req[key].toDouble(-1) : fallback;
    if (!(v >= low && v <= high))
      fail("invalid " + key);
    return v;
  };
  auto pair = req.value("gapPair").toArray();
  if (req.contains("gapPair")) {
    if (pair.size()!=2 || pair[0]==pair[1])
      fail("gapPair expects two distinct flesh IDs");
    for (auto id : pair) {
      auto it = cells.find(id.toString());
      if (!id.isString() || it==cells.end() ||
          (it->second.kind!=Kind::SoftHex && it->second.kind!=Kind::SoftTet))
        fail("gapPair expects flesh IDs");
    }
  }
  double tolerance = number("contactToleranceMM", 0, 0, 1e-4);
  double dt = number("dt", -1, 0.0001, 0.1);
  double hz = number("frequencyHz", 6, 0.1, 60),
         zeta = number("dampingRatio", 0.45, 0, 4);
  if (!req["controls"].isObject())
    fail("expected controls");
  O target = req["controls"].toObject();
  pose(target);
  O levels = req.value("activation").toObject();
  for (auto key : levels.keys()) {
    double x = levels.value(key).toDouble(-1);
    if (!(x >= 0 && x <= 1))
      fail("invalid activation");
  }
  auto names = target.keys();
  for (auto key : state.controls.keys())
    if (!names.contains(key))
      names.append(key);
  int count = std::ceil(dt * std::max(240., hz * 24));
  for (auto key : names) {
    auto a = state.controls.value(key).toObject(),
         b = target.value(key).toObject();
    if (!a.isEmpty() && !b.isEmpty() && a.value("order") != b.value("order"))
      fail("reset motion before changing axis order");
    for (auto k : {"deg", "degA", "degB"})
      count = std::max(count, int(std::ceil(std::abs(a.value(k).toDouble() -
                                                     b.value(k).toDouble()) /
                                            5)));
  }
  // V / largest face area estimates a local thickness even for thin pads.
  double limit = INFINITY;
  for (auto &[id, c] : cells)
    if (c.kind == Kind::SoftHex || c.kind == Kind::SoftTet ||
        c.kind == Kind::RigidHex || c.kind == Kind::RigidTet) {
      double freq =
          c.source.value("material").toObject().value("frequencyHz").toDouble();
      count = std::max(count, int(std::ceil(dt * 24 * freq)));
      for (auto f : boundary(c.points)) {
        double area = 0;
        for (int i = 2; i < f.size(); ++i)
          area += .5 * cross(points.at(f[i - 1]) - points.at(f[0]),
                             points.at(f[i]) - points.at(f[0]))
                           .length();
        limit = std::min(limit, .2 * c.volume / area);
      }
    }
  for (; count <= 256; count *= 2) {
    Motion trial = state;
    trial.reactions.clear();
    O result;
    int contacts = 0, boneSteps = 0;
    A fleshEvents, correctionEvents, gaps;
    double worst = 0;
    bool retry = false;
    for (int i = 1; i <= count; ++i) {
      O drives;
      for (auto key : names) {
        O a = state.controls.value(key).toObject(),
          b = target.value(key).toObject(), c = b.isEmpty() ? a : b;
        for (auto k : c.keys())
          if (k != "order")
            c[k] = a.value(k).toDouble() * (1 - double(i) / count) +
                   b.value(k).toDouble() * double(i) / count;
        drives[key] = c;
      }
      double t = double(i) / count;
      O interpolated = levels;
      for (auto key : state.activation.keys())
        if (!levels.contains(key))
          interpolated[key] = 0;
      for (auto key : interpolated.keys())
        interpolated[key] = (1 - t) * state.activation.value(key).toDouble() +
                            t * levels.value(key).toDouble();
      result = deform(drives, &trial, dt / count, hz * 6.283185307179586, zeta,
                      interpolated, tolerance);
      if (result["travelMM"].toDouble() > limit ||
          !result["converged"].toBool()) {
        retry = true;
        break;
      }
      if (!pair.isEmpty()) {
        auto world = result.value("points").toObject();
        auto a = gap::hull(cells.at(pair[0].toString()),world);
        auto b = gap::hull(cells.at(pair[1].toString()),world);
        gaps.append(O{{"substep",i},{"endOffsetSeconds",dt*i/count},
                      {"stepSeconds",dt/count},{"gapMM",gap::distance(a,b)}});
      }
      boneSteps += !result["boneContacts"].toArray().isEmpty();
      contacts += result["initialContacts"].toInt() > 0;
      auto appendEvents = [&](const QJsonArray &source, QJsonArray &events) {
        for (auto hit : source) {
          O event = hit.toObject();
          event["substep"] = i;
          event["stepSeconds"] = dt / count;
          event["endOffsetSeconds"] = dt * i / count;
          events.append(event);
        }
      };
      appendEvents(result.value("fleshContacts").toArray(), fleshEvents);
      appendEvents(result.value("fleshCorrections").toArray(), correctionEvents);
      worst = std::max(worst, result["penetrationMM"].toDouble());
    }
    if (retry)
      continue;
    trial.time += dt;
    trial.controls = target;
    trial.activation = levels;
    state = std::move(trial);
    result["timeS"] = state.time;
    result["substeps"] = count;
    result["boneContactSteps"] = boneSteps;
    result["contactSteps"] = contacts;
    result["fleshEvents"] = fleshEvents;
    result["correctionEvents"] = correctionEvents;
    if (!pair.isEmpty()) {
      result["gapPair"] = pair;
      result["gapSamples"] = gaps;
    }
    result["peakResidualMM"] = worst;
    result.remove("travelMM");
    return result;
  }
  throw O{{"message",
           "motion exceeds substep budget or constraints did not converge"}};
}
} // namespace bfs::units
