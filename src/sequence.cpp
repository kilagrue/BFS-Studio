#include "face.h"
#include "limbs.h"
#include "motion.h"
#include <algorithm>
#include <cmath>
namespace bfs {
namespace {
double speed(O seg) { return seg.value("speed").toDouble(1); }
float rootZ(const RigSolution &r) {
  return compileModel(r.model).project.bones[0].offset.z();
}
J mixControls(J a, J b, float w, bool hands) {
  if (w <= 0)
    return a;
  if (w >= 1)
    return b;
  if (a.isUndefined() && b.isUndefined())
    return J::Undefined;
  auto left = a.toObject(), right = b.toObject();
  O result = w < .5f ? left : right;
  for (auto k : hands ? handChannels() : expressionChannels()) {
    if (!left.contains(k) && !right.contains(k))
      continue;
    auto value = [&](const O &o) {
      int fallback = 0;
      if (hands)
        fallback =
            k.startsWith("spread") ? 25 : o.value("grip" + k.right(1)).toInt();
      return o.value(k).toInt(fallback);
    };
    result[k] = qRound(std::lerp(float(value(left)), float(value(right)), w));
  }
  return result;
}
} // namespace
void Motion::arrange() {
  auto opts = clip;
  if (opts.contains("lockFeet") &&
      (!opts.take("lockFeet").isBool() || !clip.contains("floor")))
    fail("TYPE", "/clip/lockFeet", "Expected boolean with floor");
  if (opts.contains("floor")) {
    double y = opts.take("floor").toDouble(2000);
    if (std::abs(y) > 1000)
      fail("RANGE", "/clip/floor", "Expected -1000..1000");
  }
  fields(opts, "/clip", {"fps", "segments"});
  fps = number(clip["fps"], "/clip/fps", 1, 120);
  auto list = clip["segments"].toArray();
  if (list.empty() || list.size() > 32)
    fail("COUNT", "/clip/segments", "Expected 1..32 segments");
  int available = 0;
  for (int i = 0; i < list.size(); i++) {
    auto seg = list[i].toObject();
    S path = "/clip/segments/" + S::number(i);
    fields(seg, path,
           {"clip", "frames", "blend", "speed", "overlay", "bones", "weight"},
           false);
    int duration = number(seg["frames"], path + "/frames", 2, 600);
    int blend = seg.contains("blend")
                    ? number(seg["blend"], path + "/blend", 0,
                             std::min(available, duration - 1))
                    : 0;
    if (seg.contains("speed") &&
        (!seg["speed"].isDouble() || speed(seg) < .05 || speed(seg) > 8))
      fail("RANGE", path + "/speed", "Expected 0.05..8");
    if (seg["clip"].toObject().contains("segments") ||
        seg.value("overlay").toObject().contains("segments"))
      fail("SEQUENCE", path, "Nested sequences are not supported");
    starts.push_back(frames - blend);
    frames += duration - blend;
    if (frames > 600)
      fail("COUNT", path, "Maximum 600 output frames");
    available = duration - blend;
    parts.emplace_back(base, seg["clip"].toObject());
    parts.emplace_back();
    if (seg.contains("overlay")) {
      auto mask = seg["bones"].toArray();
      if (mask.empty() || mask.size() > 64)
        fail("COUNT", path + "/bones", "Expected 1..64 bone IDs");
      auto order = compileModel(base).order;
      for (auto k : mask)
        if (!order.removeOne(k.toString()))
          fail("REFERENCE", path + "/bones", "Unknown or duplicate bone");
      double w = seg.value("weight").toDouble(-1);
      if (seg.contains("weight") && (w < 0 || w > 1))
        fail("RANGE", path + "/weight", "Expected 0..1");
      parts.back() = Motion(base, seg["overlay"].toObject());
    } else if (seg.contains("weight") || seg.contains("bones"))
      fail("REQUIRED", path + "/overlay", "Missing overlay");
    // Align the incoming root with the preceding trajectory at overlap start.
    auto &pathZ = travel.emplace_back();
    float shift = 0;
    if (i) {
      auto prev = list[i - 1].toObject();
      auto outgoing = [&](int k) {
        return rootZ(parts[2 * i - 2].sample((starts[i] - starts[i - 1] + k) *
                                             speed(prev) / fps));
      };
      auto incoming = [&](int k) {
        return rootZ(parts[2 * i].sample(k * speed(seg) / fps));
      };
      float from = outgoing(0), to = incoming(0);
      pathZ.push_back(shifts.back() + from);
      // Integrate blended deltas so fading into idle cannot pull the root back.
      for (int k = 1; k <= blend; k++) {
        float nextFrom = outgoing(k), nextTo = incoming(k);
        float u = (k - .5f) / blend;
        pathZ.push_back(pathZ.back() + std::lerp(nextFrom - from, nextTo - to,
                                                 u * u * (3 - 2 * u)));
        from = nextFrom;
        to = nextTo;
      }
      shift = pathZ.back() - to;
    }
    shifts.push_back(shift);
  }
  if (clip.value("lockFeet").toBool())
    planContacts();
}

// Precompute offsets from uncorrected poses so seeking never depends on
// history.
void Motion::planContacts() {
  auto c = compileModel(base);
  QMap<S, std::vector<Vec>> points;
  QMap<S, std::vector<bool>> near;
  for (S side : QStringList{"L", "R"}) {
    int thigh = c.order.indexOf("thigh_" + side),
        shin = c.order.indexOf("shin_" + side),
        foot = c.order.indexOf("foot_" + side);
    if (thigh < 0 || shin < 0 || foot < 0 ||
        c.project.bones[foot].parent != shin ||
        c.project.bones[shin].parent != thigh)
      fail("CHAIN", "/clip/lockFeet",
           "Expected thigh, shin and foot on both sides");
  }
  for (int i = 0; i < frames; i++) {
    auto state = sequence(i).transition["feet"].toObject();
    for (auto side : state.keys()) {
      auto foot = state[side].toObject();
      points[side].push_back(vector3(foot["ankle"], "/clip/lockFeet"));
      near[side].push_back(foot["near"].toBool());
    }
  }
  for (auto side : points.keys()) {
    auto &p = points[side];
    auto &delta = corrections[side];
    delta.resize(frames);
    for (int a = 0; a < frames;) {
      if (!near[side][a]) {
        ++a;
        continue;
      }
      int b = a + 1;
      while (b < frames && near[side][b])
        ++b;
      // Keep standalone gait cycles and intentional in-place motion outside
      // fades.
      bool overlap = false;
      for (int j = 1; j < int(starts.size()); j++) {
        int n = clip["segments"].toArray()[j].toObject()["blend"].toInt();
        if (n && a < starts[j] + n && b > starts[j])
          overlap = true;
      }
      if (overlap && b - a >= 2) {
        Vec anchor = p[a];
        for (int k = a; k < b; k++) {
          Vec d = anchor - p[k];
          d[1] = 0;
          if (d.length() > .95f)
            d = d.normalized() * .95f;
          if (d.length() > .0001f)
            delta[k] = d;
        }
        int end = b;
        while (end < frames && end < b + 3 && !near[side][end])
          ++end;
        for (int k = b; k < end; k++)
          delta[k] = delta[b - 1] * (float(end - k) / (end - b + 1));
      }
      a = b;
    }
  }
}
void Motion::correctContacts(Compiled &c, double frame, O &report) const {
  if (corrections.empty())
    return;
  Body before;
  before.build(c.project);
  A rules;
  QList<int> feet;
  O shifts;
  int k = int(frame);
  for (auto it = corrections.cbegin(); it != corrections.cend(); ++it) {
    auto &d = it.value();
    Vec shift =
        d[k] + float(frame - k) * (d[std::min(k + 1, frames - 1)] - d[k]);
    if (shift.isNull())
      continue;
    S side = it.key();
    int foot = c.order.indexOf("foot_" + side);
    // Limit the horizontal request before IK so an extended leg stays grounded.
    int thigh = c.order.indexOf("thigh_" + side),
        shin = c.order.indexOf("shin_" + side);
    Vec leg = before.anchors[foot] - before.anchors[thigh];
    float reach =
        .1f * (c.project.bones[thigh].length + c.project.bones[shin].length);
    if ((leg + shift).length() > reach) {
      float lo = 0, hi = 1;
      for (int pass = 0; pass < 18; pass++) {
        float mid = (lo + hi) * .5f;
        if ((leg + shift * mid).length() <= reach)
          lo = mid;
        else
          hi = mid;
      }
      shift *= lo;
      report["limited_" + side] = true;
      if (shift.length() < .0001f)
        continue;
    }
    feet.append(foot);
    shifts[side] = xyz(shift);
    rules.append(O{{"type", "ik"},
                   {"chain", A{"thigh_" + side, "shin_" + side}},
                   {"target", xyz(before.anchors[foot] + shift)}});
  }
  if (rules.empty())
    return;
  auto result = solveRig(migrate(c.project), rules);
  c = compileModel(result.model);
  Body after;
  after.build(c.project);
  for (int foot : feet) {
    auto &q = c.project.bones[foot].pose;
    q = (q * after.rotations[foot].conjugated() * before.rotations[foot])
            .normalized();
  }
  report["ankleOffsets"] = shifts;
  report["legIK"] = result.reports;
}
RigSolution Motion::sequence(double frame) const {
  auto list = clip["segments"].toArray();
  int index = int(std::upper_bound(starts.begin(), starts.end(), frame + 1e-9) -
                  starts.begin()) -
              1;
  auto pose = [&](int i) {
    auto seg = list[i].toObject();
    double t = std::max(0., frame - starts[i]) * speed(seg) / fps;
    auto c = compileModel(parts[2 * i].sample(t).model);
    auto &bones = c.project.bones;
    bones[0].offset[2] += shifts[i];
    if (parts[2 * i + 1].frames) {
      auto other = compileModel(parts[2 * i + 1].sample(t).model);
      for (auto k : seg["bones"].toArray()) {
        int j = c.order.indexOf(k.toString());
        bones[j].pose =
            QQuaternion::slerp(bones[j].pose, other.project.bones[j].pose,
                               seg.value("weight").toDouble(1))
                .normalized();
      }
    }
    return c;
  };
  auto c = pose(index);
  auto &project = c.project;
  int blend = list[index].toObject()["blend"].toInt();
  float w = 1;
  if (blend && frame < starts[index] + blend) {
    float u = std::clamp(float((frame - starts[index]) / blend), 0.f, 1.f);
    w = u * u * (3 - 2 * u);
    auto old = pose(index - 1).project;
    for (size_t j = 0; j < project.bones.size(); j++) {
      auto &b = project.bones[j];
      b.pose = QQuaternion::slerp(old.bones[j].pose, b.pose, w).normalized();
      for (size_t k = 0; k < b.bundles.size(); k++)
        b.bundles[k].tone = qRound(std::lerp(
            float(old.bones[j].bundles[k].tone), float(b.bundles[k].tone), w));
      b.muscleTone = qRound(
          std::lerp(float(old.bones[j].muscleTone), float(b.muscleTone), w));
      b.offset = (1 - w) * old.bones[j].offset + w * b.offset;
    }
    double elapsed = std::max(0., frame - starts[index]);
    int k = std::min(int(elapsed), blend - 1);
    const auto &z = travel[index];
    project.bones.front().offset[2] =
        std::lerp(z[k], z[k + 1], float(elapsed - k));
    project.face = mixControls(old.face, project.face, w, false);
    project.hands = mixControls(old.hands, project.hands, w, true);
  }
  O report{{"segment", index},
           {"weight", w},
           {"localTime", std::max(0., frame - starts[index]) *
                             speed(list[index].toObject()) / fps}};
  if (clip.contains("floor")) {
    correctContacts(c, frame, report);
    Body body;
    body.build(project);
    auto feet = footContacts(c, body, clip["floor"].toDouble());
    if (feet.empty())
      fail("FEET", "/clip/floor", "Expected foot bones");
    double lift = 0;
    for (auto side : feet.keys())
      lift = std::max(lift, feet[side].toObject()["penetration"].toDouble());
    project.bones[0].offset[1] += lift;
    report["floorCorrection"] = lift;
    O probes;
    for (auto side : feet.keys()) {
      int j = c.order.indexOf("foot_" + side);
      double gap = feet[side].toObject()["clearance"].toDouble() + lift;
      probes[side] = O{{"ankle", xyz(body.anchors[j] + Vec(0, lift, 0))},
                       {"clearance", gap},
                       {"near", gap <= .045}};
    }
    report["feet"] = probes;
  }
  auto model = migrate(project);
  compileModel(model);
  return {model, {}, {}, report};
}
} // namespace bfs
