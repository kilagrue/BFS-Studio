#include "units.h"
#include <QQuaternion>
#include <algorithm>
#include <cmath>
#include <numbers>

namespace bfs::units {
namespace {
struct Path {
  S id;
  Vec fixed, moving;
  double rest, target, stiffness;
  S bundle;
  double shortening;
};
Vec vectorOf(A v) {
  return {float(v[0].toDouble()), float(v[1].toDouble()),
          float(v[2].toDouble())};
}
} // namespace
O Model::balance(const O &req, Motion *motion) const {
  const S joint = req.value("hinge").toString();
  auto fail = [&](S field, S msg) {
    throw O{{"id", joint}, {"field", field}, {"message", msg}};
  };
  QStringList allowed = {
      "op",     "hinge",  "activation",     "stiffnessNPerMM",
      "minDeg", "maxDeg", "springNmPerRad", "loadNm"};
  if (motion)
    allowed << "revision" << "dt" << "inertiaKgM2" << "dampingNmsPerRad";
  for (auto key : req.keys())
    if (!allowed.contains(key))
      fail(key, "unexpected field");
  auto number = [&](S key, double lo, double hi) {
    double x = req.value(key).toDouble(NAN);
    if (!(x >= lo && x <= hi))
      fail(key, "number outside supported range");
    return x;
  };
  const double low = number("minDeg", -180, 0), high = number("maxDeg", 0, 180);
  const double spring = number("springNmPerRad", 0, 1e6);
  const double load = req.contains("loadNm") ? number("loadNm", -1e6, 1e6) : 0;
  if (low == high)
    fail("maxDeg", "empty range");
  if (!cells.count(joint) || cells.at(joint).kind != Kind::Hinge)
    fail("hinge", "expected hinge");
  const O rig = source.value("rig").toObject();
  S child;
  for (auto id : rig.keys())
    if (rig.value(id).toObject().value("joint") == joint)
      child = id;
  if (child.isEmpty())
    fail("hinge", "unbound hinge");
  auto moving = [&](S id) {
    while (!id.isEmpty()) {
      if (id == child)
        return true;
      id = rig.value(id).toObject().value("parent").toString();
    }
    return false;
  };
  const auto &hinge = cells.at(joint);
  Vec pivot = points.at(hinge.points.first());
  Vec axis = vectorOf(hinge.source.value("rotation").toArray()).normalized();
  const O activation = req.value("activation").toObject();
  O unused = activation;
  const O stiffness = req.value("stiffnessNPerMM").toObject();
  if (stiffness.isEmpty())
    fail("stiffnessNPerMM", "expected muscle cell map");
  std::vector<Path> paths;
  for (auto id : stiffness.keys()) {
    double k = stiffness.value(id).toDouble(-1);
    if (!(k > 0 && k <= 1e6) || !cells.count(id))
      fail(id, "expected muscle and positive stiffness");
    const auto &c = cells.at(id);
    O fiber = c.source.value("fiber").toObject();
    S bundle = fiber.value("bundle").toString(), a = c.host,
      b = c.source.value("secondBone").toString();
    if (bundle.isEmpty() || b.isEmpty() || moving(a) == moving(b))
      fail(id, "dual attachment must span the hinge");
    if (moving(a))
      std::swap(a, b);
    auto anchor = [&](S host) {
      QStringList hits;
      for (auto key : c.points)
        if (cells.at(host).points.contains(key))
          hits << key;
      if (hits.size() != 1)
        fail(id, "expected exactly one anchor per end");
      return points.at(hits.first());
    };
    Vec start = anchor(a), end = anchor(b);
    double length = (end - start).length();
    Vec direction = vectorOf(fiber.value("axis").toArray()).normalized();
    if (length < 1e-5 || std::abs(Vec::dotProduct(
                             direction, (end - start).normalized())) < .99999)
      fail(id, "fiber must align with endpoint segment");
    double level =
        activation.value(bundle).toDouble(activation.contains(bundle) ? -1 : 0);
    if (!(level >= 0 && level <= 1))
      fail(bundle, "expected activation in [0,1]");
    unused.remove(bundle);
    paths.push_back(
        {id, start, end, length,
         length * (1 - level * fiber.value("maxShortening").toDouble()),
         k * fiber.value("strength").toDouble(), bundle,
         fiber.value("maxShortening").toDouble()});
  }
  if (!unused.isEmpty())
    fail("activation", "bundle absent from force paths");
  // All other drives stay at rest. Tension acts only along the attachment line.
  auto torque = [&](double angle, O *report = nullptr) {
    QQuaternion q = QQuaternion::fromAxisAndAngle(axis, float(angle));
    double net = load - spring * angle * std::numbers::pi / 180;
    for (auto &p : paths) {
      Vec arm = q.rotatedVector(p.moving - pivot);
      Vec line = p.fixed - (pivot + arm);
      double len = line.length();
      double tension = p.stiffness * std::max(0., len - p.target);
      double moment =
          Vec::dotProduct(axis, Vec::crossProduct(arm, line.normalized()));
      double tau = moment * tension * .001;
      net += tau;
      if (report)
        (*report)[p.id] = O{{"tensionN", tension},  {"momentArmMM", moment},
                            {"torqueNm", tau},      {"lengthMM", len},
                            {"targetMM", p.target}, {"restMM", p.rest}};
    }
    return net;
  };
  if (motion) {
    if (!motion->rates.empty() || (motion->time > 0 && motion->driven != joint))
      fail("hinge", "resetMotion before changing motion mode or hinge");
    double dt = number("dt", .0001, .1),
           inertia = number("inertiaKgM2", 1e-6, 1e5);
    double drag = number("dampingNmsPerRad", 0, 1e6);
    Motion trial = *motion;
    double angle =
        trial.controls.value(joint).toObject().value("deg").toDouble();
    if (angle < low || angle > high)
      fail("hinge", "current angle outside requested limits");
    double speed = trial.angularSpeed, peak = 0, impulse = 0;
    int count = int(std::ceil(dt * 240)), substeps = 0, contacts = 0,
        boneHits = 0;
    double h = dt / count;
    bool hit = false;
    O result;
    // Stage the full frame. Tissue and joint commit together only on success.
    for (int i = 1; i <= count; ++i) {
      O levels;
      for (auto &path : paths) {
        double start = motion->activation.value(path.bundle).toDouble();
        double end = activation.value(path.bundle).toDouble();
        double value = start + (end - start) * i / count;
        levels[path.bundle] = value;
        path.target = path.rest * (1 - value * path.shortening);
      }
      // Semi-implicit Euler with implicit viscous damping. Angle is stored
      // in degrees only at the kinematic interface.
      speed = (inertia * speed + h * torque(angle)) / (inertia + h * drag);
      double delta = h * speed * 180 / std::numbers::pi;
      if (!std::isfinite(delta) || std::abs(delta) > 5)
        fail("dt", "joint motion too fast; reduce dt");
      angle += delta;
      if ((angle >= high && speed > 0) || (angle <= low && speed < 0)) {
        angle = std::clamp(angle, low, high);
        hit = true;
        impulse -= inertia * speed;
        speed = 0;
      }
      O controls{{joint, O{{"deg", angle}}}};
      result = step(
          trial, O{{"dt", h}, {"controls", controls}, {"activation", levels}});
      substeps += result.value("substeps").toInt();
      contacts += result.value("contactSteps").toInt();
      boneHits += result.value("boneContactSteps").toInt();
      peak = std::max(peak, result.value("peakResidualMM").toDouble());
    }
    O forces;
    double net = torque(angle, &forces) - drag * speed;
    result["drive"] = O{{"controls", trial.controls},
                        {"speedRadS", speed},
                        {"netNm", net},
                        {"muscles", forces},
                        {"hitLimit", hit},
                        {"limitImpulseNms", impulse},
                        {"kineticJ", .5 * inertia * speed * speed},
                        {"jointSteps", count}};
    result["substeps"] = substeps;
    result["contactSteps"] = contacts;
    result["boneContactSteps"] = boneHits;
    result["peakResidualMM"] = peak;
    trial.driven = joint;
    trial.angularSpeed = speed;
    *motion = std::move(trial);
    return result;
  }
  // Follow the initial net torque to the first sampled restoring sign change.
  double initial = torque(0), angle = 0;
  bool limited = false;
  if (std::abs(initial) > 1e-6) {
    double dir = initial > 0 ? 1 : -1, stop = dir > 0 ? high : low;
    limited = true;
    while (angle != stop) {
      double next = dir * std::min(std::abs(stop), std::abs(angle) + .5);
      if (dir * torque(next) <= 0) {
        for (int i = 0; i < 30; ++i) {
          double mid = (angle + next) * .5;
          if (dir * torque(mid) > 0)
            angle = mid;
          else
            next = mid;
        }
        angle = (angle + next) * .5;
        limited = false;
        break;
      }
      angle = next;
    }
  }
  O forces, controls{{joint, O{{"deg", angle}}}};
  double residual = torque(angle, &forces);
  O result = deform(controls, nullptr, 0, 0, 0, activation);
  bool balanced = limited || std::abs(residual) <= 1e-5;
  result["balance"] =
      O{{"controls", controls}, {"muscles", forces},
        {"initialNm", initial}, {"netNm", residual},
        {"atLimit", limited},   {"reactionNm", limited ? -residual : 0},
        {"balanced", balanced}};
  result["converged"] = balanced && result.value("converged").toBool();
  return result;
}
} // namespace bfs::units
