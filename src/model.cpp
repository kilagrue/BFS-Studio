#include "model.h"
#include <QColor>
#include <QIODevice>
#include <QJsonArray>
#include <QJsonObject>
#include <QQuaternion>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <set>
namespace bfs {
QByteArray Project::encode() const {
  QJsonArray rows;
  for (auto &b : bones)
    rows.append(QJsonArray{b.parent, b.length, b.radius, b.bend, b.twist,
                           b.stiffness, b.damping, b.color});
  return QJsonDocument(QJsonObject{{"bfs", 1}, {"bones", rows}}).toJson();
}
bool Project::decode(QByteArray data) {
  auto root = QJsonDocument::fromJson(data).object();
  auto rows = root["bones"].toArray();
  if (root["bfs"].toInt() != 1 || rows.empty() || rows.size() > 64)
    return false;
  std::vector<Bone> next;
  for (auto row : rows) {
    auto a = row.toArray();
    if (a.size() != 8)
      return false;
    Bone b;
    int i = 0;
    for (int *field : {&b.parent, &b.length, &b.radius, &b.bend, &b.twist,
                       &b.stiffness, &b.damping})
      *field = a[i++].toInt(-999);
    b.color = a[7].toString();
    if ((next.empty() ? b.parent != -1
                      : b.parent < 0 || b.parent >= int(next.size())) ||
        b.length < 10 || b.length > 60 || b.radius < 2 || b.radius > 12 ||
        b.bend < -180 || b.bend > 180 || b.twist < -180 || b.twist > 180 ||
        b.stiffness < 0 || b.stiffness > 100 || b.damping < 0 ||
        b.damping > 100 || !QColor(b.color).isValid())
      return false;
    next.push_back(b);
  }
  bones = next;
  sides = 12; // BFS 1 only stores the original bone parameters.
  return true;
}
static Vec cross(Vec a, Vec b) { return Vec::crossProduct(a, b); }
static float dot(Vec a, Vec b) { return Vec::dotProduct(a, b); }
void Body::build(const Project &doc) {
  *this = Body{};
  const int count = doc.bones.size();
  std::vector<int> children(count), ends(count), next(count, -1);
  std::vector<QQuaternion> frames, seams(count);
  std::vector<bool> join(count);
  std::set<std::pair<int, int>> unique;
  constexpr int rings = 8;
  const int sides = doc.sides == 24 || doc.sides == 36 ? doc.sides : 12;
  sculptStats.resize(count);
  auto falloff = [](float distance, float radius) {
    float u = std::min(1.f, std::abs(distance) / radius);
    return (1 - u) * (1 - u) * (1 + 2 * u);
  };
  for (int n = 0; n < int(doc.bones.size()); n++) {
    auto b = doc.bones[n];
    Vec start = n ? tips[b.parent] : Vec{};
    auto rot = (n ? rotations[b.parent] : QQuaternion()) *
               QQuaternion::fromEulerAngles(0, b.twist, b.bend);
    rotations.push_back(rot);
    anchors.push_back(start);
    tips.push_back(start + rot * Vec(b.length * .1f, 0, 0));
    Vec axis = rot * Vec(1, 0, 0);
    auto frame = rot;
    if (n) {
      int parent = b.parent;
      children[parent]++;
      Vec before = rotations[parent] * Vec(1, 0, 0);
      auto swing = QQuaternion::rotationTo(before, axis);
      frame = swing * frames[parent];
      seams[parent] =
          QQuaternion::slerp(QQuaternion(), swing, .5f) * frames[parent];
      float cosine = dot(before, axis);
      // Keep the neighbouring sections on opposite sides of the joint plane.
      auto fits = [&](Bone x) {
        return x.radius * .68f * std::sqrt(std::max(0.f, 1 - cosine)) <
               x.length / float(rings) * std::sqrt(std::max(0.f, 1 + cosine)) *
                   .95f;
      };
      join[n] = cosine > -.5f && fits(b) && fits(doc.bones[parent]);
      next[parent] = n;
    }
    frames.push_back(frame);
  }
  for (int n = 0; n < count; n++) {
    auto b = doc.bones[n];
    auto start = anchors[n];
    bool incoming = n && children[b.parent] == 1 && join[n];
    bool outgoing = children[n] == 1 && join[next[n]];
    welded += incoming;
    int shared = incoming ? ends[b.parent] : -1;
    int offset = rest.size() - (incoming ? sides + 1 : 0);
    ends[n] = offset + rings * (sides + 1);
    auto index = [=](int r, int j) {
      if (!r && incoming)
        return shared + 1 + j % sides;
      return offset + r * (sides + 1) + 1 + j % sides;
    };
    for (int r = incoming; r <= rings; r++) {
      float t = float(r) / rings,
            rad = b.radius * .1f * (.48f + .52f * std::sin(t * 3.14159265f));
      const int band = r >= 2 && r <= 6 ? r - 2 : -1;
      float depth = rad;
      if (b.contour[r][0]) {
        rad = b.radius * .001f * b.contour[r][0];
        depth = b.radius * .001f * b.contour[r][1];
      }
      if (band >= 0) {
        rad *= b.profile[band] * .01f;
        depth *= b.profile[band] * .01f;
      }
      for (int j = -1; j < sides; j++) {
        float a = j * 6.2831853f / sides;
        auto frame = frames[n];
        if (r == rings && outgoing) {
          frame = seams[n];
          if (!b.contour[r][0])
            depth = rad = .048f * std::min(b.radius, doc.bones[next[n]].radius);
        }
        // Sculpt the bind mesh before computing edge lengths and rest volumes.
        // Leave both joint rings and all rigid axis nodes untouched.
        float scale = 1;
        if (j >= 0 && r > 0 && r < rings && !b.sculpt.empty()) {
          float combined = 0;
          for (const auto &stroke : b.sculpt) {
            float angle =
                std::remainder(360.f * j / sides - stroke.angle, 360.f);
            combined += stroke.amount * .01f *
                        falloff(t * 100 - stroke.at, stroke.width) *
                        falloff(angle, stroke.arc);
          }
          auto &stats = sculptStats[n];
          scale = std::clamp(1 + combined, .55f, 1.55f);
          stats.limited += scale != 1 + combined;
          stats.affected += scale != 1;
          stats.minScale = std::min(stats.minScale, scale);
          stats.maxScale = std::max(stats.maxScale, scale);
        }
        rest.push_back(start + (tips[n] - start) * t +
                       frame * Vec(0, j < 0 ? 0 : scale * rad * cos(a),
                                   j < 0 ? 0 : scale * depth * sin(a)));
        owner.push_back(n);
        section.push_back(band);
        weight.push_back(j < 0 || (band >= 0 && (b.pins & (1 << band))) ? 0
                                                                        : 1);
      }
    }
    auto cell = [&](int a, int b, int c, int d) {
      std::array<int, 4> ids{a, b, c, d};
      cells.push_back(
          {ids,
           dot(rest[b] - rest[a], cross(rest[c] - rest[a], rest[d] - rest[a])),
           0});
      for (int i : ids)
        for (int j : ids)
          if (i < j && (weight[i] + weight[j]) && unique.emplace(i, j).second)
            edges.push_back({i, j, (rest[i] - rest[j]).length(), 0});
    };
    // Split each triangular prism consistently across shared radial faces.
    for (int r = 0; r < rings; r++)
      for (int j = 0; j < sides; j++) {
        int o = index(r, -1), a = index(r, j), b = index(r, j + 1),
            O = index(r + 1, -1), A = index(r + 1, j), B = index(r + 1, j + 1);
        cell(o, a, b, B);
        cell(o, a, A, B);
        cell(o, O, A, B);
        bool shade = (r + j) % 2;
        skin.push_back({a, b, B, n, shade});
        skin.push_back({a, B, A, n, shade});
        if (!r && !incoming)
          skin.push_back({o, b, a, n, shade});
        if (r == rings - 1 && !outgoing)
          skin.push_back({O, A, B, n, shade});
      }
  }
  // Topology, rest volumes and edge lengths come from the bind pose only.
  // Move each cross section with its bone and bisect welded joint rotations.
  auto bindOrigins = anchors, bindTips = tips;
  std::vector<QQuaternion> delta(count);
  for (int i = 0; i < count; i++) {
    const auto &b = doc.bones[i];
    auto bind = rotations[i];
    anchors[i] = i ? tips[b.parent] : b.offset;
    rotations[i] =
        ((i ? rotations[b.parent] : QQuaternion()) * b.local()).normalized();
    tips[i] = anchors[i] + rotations[i] * Vec(.1f * b.length, 0, 0);
    delta[i] = (rotations[i] * bind.conjugated()).normalized();
  }
  for (int j = 0; j < int(rest.size()); j++) {
    int i = owner[j];
    if (children[i] == 1 && join[next[i]] && j >= ends[i]) {
      auto half = QQuaternion::slerp(delta[i], delta[next[i]], .5f);
      rest[j] = tips[i] + half * (rest[j] - bindTips[i]);
    } else
      rest[j] = anchors[i] + delta[i] * (rest[j] - bindOrigins[i]);
  }
  // Redistribute the five interior rings. Shared seams and axial nodes stay
  // fixed.
  muscles.resize(count);
  const int stride = sides + 1, perBone = rings * sides * 3;
  // One factor per angular sample on each of the five editable interior rings.
  std::vector<float> factors(5 * sides);
  for (int i = 0; i < count; i++) {
    const auto &bone = doc.bones[i];
    float gain = std::max(0, bone.muscleGain) * .01f;
    float swing = 0;
    if (children[i] == 1) {
      const auto &child = doc.bones[next[i]];
      if (bone.muscleGain < 0) {
        for (const auto &side : {QString("_L"), QString("_R")}) {
          if (bone.boneId == "upperArm" + side &&
              child.boneId == "forearm" + side)
            gain = .16f;
          if (bone.boneId == "thigh" + side && child.boneId == "shin" + side)
            gain = .11f;
        }
      }
      swing = std::clamp(1.f - (child.pose.normalized() * Vec(1, 0, 0)).x(),
                         0.f, 1.f);
    }
    auto &muscle = muscles[i];
    int middle = ends[i] - 4 * stride;
    constexpr float shape[] = {-.7f, .05f, 1.f, .05f, -.7f};
    std::fill(factors.begin(), factors.end(), 0.f);
    float centerChange = 0;
    auto accumulate = [&](float amount, int peak, int bias, Vec axis) {
      float shift = (peak - 50) / 12.f;
      for (int k = 0; k < 5; k++) {
        float profile = std::lerp(
            shape[k], shape[std::clamp(k + (shift > 0 ? -1 : 1), 0, 4)],
            std::abs(shift));
        if (k == 2)
          centerChange += amount * profile;
        int center = middle + (k - 2) * stride;
        for (int j = 0; j < sides; j++) {
          Vec radial = (rest[center + j + 1] - rest[center]).normalized();
          float weight =
              1 + bias * .01f * std::clamp(dot(axis, radial), -1.f, 1.f);
          factors[k * sides + j] += amount * profile * weight;
        }
      }
    };
    auto direction = [](int degrees) {
      return QQuaternion::fromAxisAndAngle(1, 0, 0, degrees) * Vec(0, 1, 0);
    };
    if (bone.bundles.empty()) {
      if (!gain)
        continue;
      muscle.activation = std::lerp(bone.muscleTone * .01f, 1.f, swing);
      accumulate(gain * muscle.activation, bone.musclePeak, bone.muscleBias,
                 rotations[i] * direction(bone.muscleDirection));
    } else {
      for (auto &unit : bone.bundles) {
        BundleProbe probe;
        Vec axis = direction(unit.direction);
        probe.activation = unit.tone * .01f;
        if (!unit.child.isEmpty()) {
          // Evaluate both spans in parent space to remove root motion.
          auto it = std::find_if(
              doc.bones.begin(), doc.bones.end(), [&](const Bone &b) {
                return b.boneId == unit.child && b.parent == i;
              });
          if (it != doc.bones.end()) {
            Vec origin((unit.origin - 100) * bone.length * .001f, 0, 0);
            origin += axis * (bone.radius * .1f);
            Vec insertion(it->length * unit.insertion * .001f, 0, 0);
            insertion += axis * (it->radius * .1f);
            auto bind = QQuaternion::fromEulerAngles(0, it->twist, it->bend);
            float span = (bind * insertion - origin).length();
            Vec end = it->local() * insertion;
            probe.start = tips[i] + rotations[i] * origin;
            probe.end = tips[i] + rotations[i] * end;
            if (span > 1e-5f)
              probe.shortening = 1 - (end - origin).length() / span;
            probe.activation =
                std::lerp(probe.activation, 1.f,
                          std::clamp(probe.shortening * 3.f, 0.f, 1.f));
          }
        }
        muscle.probes.push_back(probe);
        if (unit.gain) {
          muscle.activation = std::max(muscle.activation, probe.activation);
          accumulate(unit.gain * .01f * probe.activation, unit.peak, unit.bias,
                     rotations[i] * axis);
        }
      }
    }
    if (muscle.activation < 1e-6f)
      continue;
    muscle.limited = true;
    // Bound combined displacement uniformly so overlapping bundles preserve
    // their relative strengths.
    float maxChange = 0;
    for (float change : factors)
      maxChange = std::max(maxChange, std::abs(change));
    if (maxChange > .70f)
      muscle.responseScale = .70f / maxChange;
    float peak = 0;
    for (float &change : factors) {
      change = 1 + muscle.responseScale * change;
      peak = std::max(peak, change);
    }
    auto deform = [&](float scale, bool bind) {
      for (int k = 0; k < 5; k++) {
        int center = middle + (k - 2) * stride;

        for (int j = 1; j <= sides; j++) {
          auto v = rest[center + j] - rest[center];
          points[center + j] =
              rest[center] + v * (scale * factors[k * sides + j - 1]);
        }
      }
      double total = 0;
      for (int k = i * perBone; k < (i + 1) * perBone; k++) {
        auto &cell = cells[k];
        if (bind) {
          total += std::abs(cell.volume);
          continue;
        }
        auto [a, b, c, d] = cell.ids;
        float v = dot(points[b] - points[a],
                      cross(points[c] - points[a], points[d] - points[a]));
        if (v * cell.volume <= 0)
          return -1.;
        total += std::abs(v);
      }
      return total;
    };
    points = rest;
    double target = deform(1, true);
    float lo = .85f, hi = 1.15f;
    double low = deform(lo, false);
    if (low < 0 || low > target || deform(hi, false) < target)
      continue;
    for (int step = 0; step < 17; step++) {
      float mid = (lo + hi) * .5f;
      if (deform(mid, false) < target)
        lo = mid;
      else
        hi = mid;
    }
    if (deform(hi, false) > 0) {
      muscle.limited = false;
      muscle.centerScale = hi * (1 + muscle.responseScale * centerChange);
      muscle.peakScale = hi * peak;
      rest = points;
    }
  }
  points = rest;
  velocity.resize(points.size());
}
void Body::step(const Project &doc, int grabbed, Vec goal) {
  constexpr float dt = 1.f / 120;
  auto old = points;
  for (auto &c : contacts)
    c.intrusion = c.correctionA = c.correctionB = 0;
  for (int i = 0; i < int(points.size()); i++)
    if (weight[i]) {
      auto &b = doc.bones[owner[i]];
      velocity[i] += (Vec(0, -3, 0) + (rest[i] - points[i]) * 18) * dt;
      velocity[i] *= std::exp(-dt * (1 + .24f * b.damping));
      points[i] += velocity[i] * dt;
    }
  for (auto &e : edges)
    e.lambda = 0;
  for (auto &t : cells)
    t.lambda = 0;
  for (int pass = 0; pass < 5; pass++) {
    for (auto &e : edges) {
      int i = e.i, j = e.j;
      Vec d = points[i] - points[j];
      float len = d.length();
      if (len < 1e-7f)
        continue;
      float softness = 1 - doc.bones[owner[i]].stiffness * .01f;
      float alpha = .015f + 8 * softness * softness;
      float dl =
          (e.length - len - alpha * e.lambda) / (weight[i] + weight[j] + alpha);
      e.lambda += dl;
      points[i] += d * (weight[i] * dl / len);
      points[j] -= d * (weight[j] * dl / len);
    }
    for (auto &t : cells) {
      auto [a, b, c, d] = t.ids;
      Vec x = points[b] - points[a], y = points[c] - points[a],
          z = points[d] - points[a];
      Vec g[4] = {{}, cross(y, z), cross(z, x), cross(x, y)};
      g[0] = -g[1] - g[2] - g[3];
      constexpr float alpha = .00015f;
      float den = alpha;
      for (int k = 0; k < 4; k++)
        den += weight[t.ids[k]] * g[k].lengthSquared();
      float dl = (t.volume - dot(x, g[1]) - alpha * t.lambda) / den;
      t.lambda += dl;
      for (int k = 0; k < 4; k++)
        points[t.ids[k]] += g[k] * (weight[t.ids[k]] * dl);
    }
    if (grabbed >= 0 && grabbed < int(points.size()) && weight[grabbed])
      points[grabbed] += (goal - points[grabbed]) * .35f;
    for (auto &c : contacts)
      c.project(points, weight);
  }
  for (int i = 0; i < int(points.size()); i++)
    velocity[i] = (points[i] - old[i]) / dt;
  for (auto &c : contacts)
    c.measure(points);
}
QByteArray Body::obj() const {
  QByteArray out;
  QTextStream s(&out, QIODevice::WriteOnly);
  s.setRealNumberPrecision(9);
  for (auto p : points)
    s << "v " << p.x() << " " << p.y() << " " << p.z() << "\n";
  for (auto f : skin)
    s << "f " << f.a + 1 << " " << f.b + 1 << " " << f.c + 1 << "\n";
  s.flush();
  return out;
}
} // namespace bfs
