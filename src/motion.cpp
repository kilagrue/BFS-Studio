#include "motion.h"
#include "face.h"
#include "gait.h"
#include "limbs.h"
#include <algorithm>
#include <cmath>
#include <numbers>
namespace bfs {
namespace {
double scalar(J x, S path, double low, double high) {
  double d = x.toDouble(low - 1);
  if (!std::isfinite(d) || d < low || d > high)
    fail("RANGE", path, S("Expected %1..%2").arg(low).arg(high));
  return d;
}
double channel(J x, S path, double u) {
  if (x.isDouble())
    return scalar(x, path, -10000, 10000);
  auto o = x.toObject();
  if (o.contains("bezier")) {
    fields(o, path, {"bezier"});
    auto controls = o["bezier"].toArray();
    if (controls.size() != 4)
      fail("CURVE", path, "Expected four cubic controls");
    double a[4];
    for (int i = 0; i < 4; i++)
      a[i] =
          scalar(controls[i], path + "/bezier/" + S::number(i), -10000, 10000);
    for (int n = 3; n > 0; n--)
      for (int i = 0; i < n; i++)
        a[i] = std::lerp(a[i], a[i + 1], u);
    return a[0];
  }
  fields(o, path, {"wave", "base", "amplitude", "cycles", "phase"});
  S wave = o["wave"].toString();
  if (wave != "sin" && wave != "cos")
    fail("WAVE", path + "/wave", "Expected sin or cos");
  double theta = 2 * std::numbers::pi *
                 (u * scalar(o["cycles"], path + "/cycles", 0, 120) +
                  scalar(o["phase"], path + "/phase", -360, 360) / 360);
  return scalar(o["base"], path + "/base", -10000, 10000) +
         scalar(o["amplitude"], path + "/amplitude", -10000, 10000) *
             (wave == "sin" ? std::sin(theta) : std::cos(theta));
}
O controls(O tracks, O face, double u, bool hands) {
  S prefix = hands ? "/clip/hands" : "/clip/expression";
  fields(tracks, prefix, hands ? handChannels() : expressionChannels(), false);
  for (auto key : tracks.keys()) {
    auto path = prefix + "/" + key;
    auto value = tracks[key];
    int low =
        hands || key.startsWith("blink") || key == "open" || key == "pucker"
            ? 0
            : -100;
    double x = 0;
    if (value.isArray()) {
      auto keys = value.toArray();
      if (keys.empty() || keys.size() > 128)
        fail("KEYS", path, "Expected 1..128 expression keys");
      double prev = -1, last = 0;
      for (int i = 0; i < keys.size(); i++) {
        auto pair = keys[i].toArray();
        auto at = path + "/" + S::number(i);
        if (pair.size() != 2)
          fail("KEYS", at, "Expected [phase,value]");
        double phase = scalar(pair[0], at + "/0", 0, 1),
               target = scalar(pair[1], at + "/1", low, 100);
        if (phase <= prev)
          fail("KEYS", at, "Phases must increase");
        if (!i)
          x = target;
        else if (u > prev)
          x = std::lerp(last, target,
                        std::min(1., (u - prev) / (phase - prev)));
        prev = phase;
        last = target;
      }
    } else {
      x = channel(value, path, u);
      if (value.isDouble())
        scalar(value, path, low, 100);
    }
    face[key] = qRound(std::clamp(x, double(low), 100.));
  }
  return face;
}
A triple(J v, S path, double u) {
  A values = v.toArray(), out;
  if (values.size() != 3)
    fail("VECTOR", path, "Expected three channels");
  for (int k = 0; k < 3; k++)
    out.append(channel(values[k], path + "/" + S::number(k), u));
  return out;
}
QQuaternion rotation(O layer, S path, double u) {
  if (layer.contains("euler")) {
    auto e = triple(layer["euler"], path + "/euler", u);
    return QQuaternion::fromEulerAngles(e[0].toDouble(), e[1].toDouble(),
                                        e[2].toDouble())
        .normalized();
  }
  A keys = layer["keys"].toArray();
  if (keys.empty() || keys.size() > 128)
    fail("KEYS", path + "/keys", "Expected 1..128 keys");
  double prev = -1;
  QQuaternion last, out;
  for (int i = 0; i < keys.size(); i++) {
    auto key = keys[i].toArray();
    auto at = path + "/keys/" + S::number(i);
    if (key.size() != 2)
      fail("KEYS", at, "Expected [phase, quaternion]");
    double phase = scalar(key[0], at + "/0", 0, 1);
    if (phase <= prev)
      fail("KEYS", at, "Phases must increase");
    auto q = quaternion(key[1], at + "/1");
    if (i == 0)
      out = q;
    else if (u > prev)
      out =
          QQuaternion::slerp(last, q, std::min(1., (u - prev) / (phase - prev)))
              .normalized();
    last = q;
    prev = phase;
  }
  return out;
}
} // namespace
Motion::Motion(O model, O definition) : base(model), clip(definition) {
  if (clip.contains("segments")) {
    arrange();
    return;
  }
  O required = clip;
  if (clip.contains("muscleTone") &&
      required.take("muscleTone").toObject().empty())
    fail("MUSCLE", "/clip/muscleTone", "Expected nonempty bone channels");
  if (clip.contains("gait") && !required.take("gait").isObject())
    fail("GAIT", "/clip/gait", "Expected object");
  if (clip.contains("hands") && required.take("hands").toObject().empty())
    fail("HANDS", "/clip/hands", "Expected nonempty channels");
  if (clip.contains("expression")) {
    required.remove("expression");
    if (clip["expression"].toObject().empty())
      fail("FACE", "/clip/expression", "Expected nonempty channels");
  }
  fields(required, "/clip", {"frames", "fps", "loop", "layers", "constraints"});
  frames = number(clip["frames"], "/clip/frames", 2, 600);
  fps = number(clip["fps"], "/clip/fps", 1, 120);
  if (!clip["loop"].isBool())
    fail("TYPE", "/clip/loop", "Expected boolean");
  loop = clip["loop"].toBool();
  if (!clip["layers"].isArray() || !clip["constraints"].isArray() ||
      clip["layers"].toArray().size() > 128 ||
      clip["constraints"].toArray().size() > 64)
    fail("COUNT", "/clip", "Expected up to 128 layers and 64 rules");
  sample(0);
}
RigSolution Motion::sample(double seconds) const {
  if (!frames)
    fail("EMPTY", "/clip", "Create a motion first");
  if (!parts.empty())
    return sequence(std::clamp(seconds * fps, 0., double(frames - 1)));
  double u = seconds * fps / (loop ? frames : frames - 1);
  if (!loop)
    u = std::clamp(u, 0., 1.);
  return atPhase(loop ? u - std::floor(u) : u, u);
}
RigSolution Motion::atPhase(double u, double cycles) const {
  // Each query starts at the captured pose, even after random seeks.
  auto compiled = compileModel(base);
  O plan;
  if (clip.contains("gait"))
    plan = gaitPose(compiled, clip["gait"].toObject(), u, cycles);
  auto &bones = compiled.project.bones;
  int i = 0;
  for (auto v : clip["layers"].toArray()) {
    auto o = v.toObject();
    auto path = "/clip/layers/" + S::number(i++);
    S key = o.contains("offset")  ? "offset"
            : o.contains("euler") ? "euler"
                                  : "keys";
    fields(o, path, {"bone", "mode", "weight", key});
    int index = compiled.order.indexOf(o["bone"].toString());
    if (index < 0)
      fail("REFERENCE", path + "/bone", "Unknown bone");
    auto &b = bones[index];
    bool add = o["mode"] == "add";
    if (!add && o["mode"] != "replace")
      fail("MODE", path + "/mode", "Expected replace or add");
    float w = scalar(o["weight"], path + "/weight", 0, 1);
    if (key == "offset") {
      if (index)
        fail("ROOT", path + "/bone", "Root only");
      Vec target =
          vector3(triple(o[key], path + "/offset", u), path + "/offset");
      b.offset += (add ? target : target - b.offset) * w;
    } else {
      auto q = rotation(o, path, u);
      b.pose = QQuaternion::slerp(b.pose, add ? b.pose * q : q, w).normalized();
    }
  }
  auto tones = clip.value("muscleTone").toObject();
  for (auto id : tones.keys()) {
    S path = "/clip/muscleTone/" + id;
    int index = compiled.order.indexOf(id.section('.', 0, 0));
    int *target = nullptr;
    if (index >= 0) {
      auto &bone = bones[index];
      if (bone.muscleGain >= 0 && id == bone.boneId)
        target = &bone.muscleTone;
      for (auto &unit : bone.bundles)
        if (id == bone.boneId + "." + unit.id)
          target = &unit.tone;
    }
    if (!target)
      fail("MUSCLE", path, "Expected configured bone or bone.bundle");
    *target = qRound(std::clamp(channel(tones[id], path, u), 0., 100.));
  }
  auto model = migrate(compiled.project);
  if (clip.contains("expression"))
    model["face"] = controls(clip["expression"].toObject(),
                             base.value("face").toObject(), u, false);
  if (clip.contains("hands"))
    model["hands"] = controls(clip["hands"].toObject(),
                              base.value("hands").toObject(), u, true);
  compileModel(model);
  A rules = clip["constraints"].toArray();
  for (int k = 0; k < rules.size(); k++) {
    O rule = rules[k].toObject();
    for (S name : QStringList{"target", "pole"})
      if (rule.contains(name))
        rule[name] = triple(
            rule[name], "/clip/constraints/" + S::number(k) + "/" + name, u);
    rules[k] = rule;
  }
  RigSolution solution =
      rules.empty() ? RigSolution{model, {}, {}} : solveRig(model, rules);
  if (!plan.empty())
    measureGait(solution, plan);
  return solution;
}
O Motion::bake() const {
  if (!frames)
    fail("EMPTY", "/clip", "Create a motion first");
  A samples;
  O bundleStats;
  double maxError = 0;
  int failed = 0;
  int airFrames = 0;
  double maxGroundError = 0, maxPenetration = 0, maxSlip = 0;
  QMap<S, Vec> planted, contact;
  double distance = 0, peak = 0;
  int intervals = 0, misses = 0, peakFrame = -1;
  S peakSide;
  for (int i = 0; i < frames; i++) {
    auto solution = sample(double(i) / fps);
    auto c = compileModel(solution.model);
    A rotations;
    for (auto &b : c.project.bones)
      rotations.append(J(xyzw(b.pose)));
    for (auto item : solution.reports) {
      auto rule = item.toObject();
      if (rule.contains("converged") && !rule["converged"].toBool())
        failed++;
      maxError = std::max(maxError, rule["residual"].toDouble());
    }
    O frame{{"time", double(i) / fps},
            {"offset", xyz(c.project.bones.front().offset)},
            {"rotations", rotations}};
    O tones;
    for (auto &b : c.project.bones)
      if (b.muscleGain >= 0)
        tones[b.boneId] = b.muscleTone;
    for (auto &b : c.project.bones)
      for (auto &unit : b.bundles)
        tones[b.boneId + "." + unit.id] = unit.tone;
    if (std::any_of(c.project.bones.begin(), c.project.bones.end(),
                    [](const Bone &b) { return !b.bundles.empty(); })) {
      Body body;
      body.build(c.project);
      for (size_t j = 0; j < c.project.bones.size(); ++j) {
        auto &bone = c.project.bones[j];
        auto &muscle = body.muscles[j];
        for (size_t k = 0; k < bone.bundles.size(); ++k) {
          auto &unit = bone.bundles[k];
          auto &probe = muscle.probes[k];
          S key = bone.boneId + "." + unit.id;
          O stats = bundleStats.value(key).toObject();
          if (probe.activation > stats.value("maxActivation").toDouble(-1)) {
            stats["maxActivation"] = probe.activation;
            stats["peakFrame"] = i;
          }
          if (!unit.child.isEmpty()) {
            stats["minShortening"] = std::min(
                double(probe.shortening),
                stats.value("minShortening").toDouble(probe.shortening));
            stats["maxShortening"] = std::max(
                double(probe.shortening),
                stats.value("maxShortening").toDouble(probe.shortening));
          }
          stats["scaledFrames"] = stats.value("scaledFrames").toInt() +
                                  int(muscle.responseScale < 1);
          stats["fallbackFrames"] =
              stats.value("fallbackFrames").toInt() + int(muscle.limited);
          bundleStats[key] = stats;
        }
      }
    }
    if (!tones.empty())
      frame["muscleTone"] = tones;
    if (!c.project.face.isUndefined())
      frame["face"] = c.project.face;
    if (!c.project.hands.isUndefined())
      frame["hands"] = c.project.hands;
    if (!solution.gait.empty()) {
      auto gait = solution.gait;
      frame["gait"] = gait;
      auto feet = gait["feet"].toObject();
      bool air = true;
      for (auto side : feet.keys()) {
        auto foot = feet[side].toObject(), sole = foot["sole"].toObject();
        maxPenetration =
            std::max(maxPenetration, sole["penetration"].toDouble());
        air = air && !sole["contact"].toBool();
        if (!foot["stance"].toBool()) {
          planted.remove(side);
          continue;
        }
        maxGroundError =
            std::max(maxGroundError, std::abs(sole["clearance"].toDouble()));
        auto a = foot["ankle"].toArray();
        // Restore virtual travel for an in-place sprite. Measure horizontal
        // drift relative to the first sample of each support interval.
        Vec point(a[0].toDouble(), 0,
                  a[2].toDouble() + gait["distance"].toDouble() -
                      gait["travelZ"].toDouble());
        if (!planted.contains(side))
          planted[side] = point;
        maxSlip = std::max(maxSlip, double((point - planted[side]).length()));
      }
      if (air)
        airFrames++;
    }
    if (solution.transition.contains("feet")) {
      auto feet = solution.transition["feet"].toObject();
      for (auto side : feet.keys()) {
        auto foot = feet[side].toObject();
        if (!foot["near"].toBool()) {
          contact.remove(side);
          continue;
        }
        auto pos = vector3(foot["ankle"], "/clip/floor");
        pos[1] = 0;
        if (contact.contains(side)) {
          double step = (pos - contact[side]).length();
          foot["horizontalStep"] = step;
          distance += step;
          intervals++;
          if (step > peak) {
            peak = step;
            peakFrame = i;
            peakSide = side;
          }
          feet[side] = foot;
        }
        contact[side] = pos;
      }
      solution.transition["feet"] = feet;
      for (auto r : solution.transition.value("legIK").toArray())
        if (!r.toObject()["converged"].toBool())
          misses++;
    }
    if (!solution.transition.empty())
      frame["transition"] = solution.transition;
    samples.append(frame);
  }
  O diagnostics;
  if (loop) {
    // Evaluate the end before wrapping to avoid hiding discontinuous clips.
    auto startPose = compileModel(sample(0).model).project;
    auto endPose = compileModel(atPhase(1).model).project;
    float angle = 0;
    for (size_t i = 0; i < startPose.bones.size(); i++) {
      auto q = startPose.bones[i].pose.conjugated() * endPose.bones[i].pose;
      angle = std::max(
          angle, 360.f / std::numbers::pi_v<float> *
                     std::atan2(q.vector().length(), std::abs(q.scalar())));
    }
    diagnostics = {{"maxRotationDeg", angle},
                   {"rootDistance", (startPose.bones.front().offset -
                                     endPose.bones.front().offset)
                                        .length()}};
    int toneDelta = -1;
    for (size_t i = 0; i < startPose.bones.size(); i++)
      if (startPose.bones[i].muscleGain >= 0)
        toneDelta = std::max(toneDelta, std::abs(startPose.bones[i].muscleTone -
                                                 endPose.bones[i].muscleTone));
    for (size_t i = 0; i < startPose.bones.size(); i++)
      for (size_t j = 0; j < startPose.bones[i].bundles.size(); j++)
        toneDelta =
            std::max(toneDelta, std::abs(startPose.bones[i].bundles[j].tone -
                                         endPose.bones[i].bundles[j].tone));
    if (toneDelta >= 0)
      diagnostics["maxToneDelta"] = toneDelta;
    if (!startPose.hands.isUndefined()) {
      int delta = 0;
      for (auto k : handChannels())
        delta = std::max(delta,
                         std::abs(startPose.hands.toObject().value(k).toInt() -
                                  endPose.hands.toObject().value(k).toInt()));
      diagnostics["maxHandDelta"] = delta;
    }
    if (!startPose.face.isUndefined()) {
      int delta = 0;
      for (auto k : expressionChannels())
        delta = std::max(delta,
                         std::abs(startPose.face.toObject().value(k).toInt() -
                                  endPose.face.toObject().value(k).toInt()));
      diagnostics["maxExpressionDelta"] = delta;
    }
  }
  O result{{"seam", diagnostics},
           {"fps", fps},
           {"loop", loop},
           {"ids", A::fromStringList(compileModel(base).order)},
           {"frames", samples},
           {"maxIKResidual", maxError},
           {"failedGoals", failed}};
  if (!bundleStats.empty())
    result["bundleStats"] = bundleStats;
  if (!parts.empty()) {
    if (clip.contains("floor"))
      result["contactStats"] =
          O{{"intervals", intervals}, {"horizontalDistance", distance},
            {"maxStep", peak},        {"peakFrame", peakFrame},
            {"peakSide", peakSide},   {"failedLocks", misses}};
    result.remove("maxIKResidual");
    result.remove("failedGoals");
  }
  if (clip.contains("gait"))
    result["gaitStats"] = O{{"airFrames", airFrames},
                            {"maxStanceDrift", maxSlip},
                            {"maxStanceHeightError", maxGroundError},
                            {"maxPenetration", maxPenetration}};
  return result;
}
} // namespace bfs
