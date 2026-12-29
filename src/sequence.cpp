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
  }
  auto model = migrate(project);
  compileModel(model);
  return {model, {}, {}, report};
}
} // namespace bfs
