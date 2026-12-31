#include "units.h"
#include <QQuaternion>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>
namespace bfs::units {
namespace {
struct Joint {
  S id, body, pivot;
  double inertia, spring, drag, load, low, high;
  Vec axis, center;
  double mass = 0;
  S joint, component, order;
  bool inner = false;
  Vec tensor[3];
};
struct Cable {
  S id, bundle, a, b;
  double rest, k, shortening;
  std::vector<int> side;
};
Vec xyz(J v) {
  A a = v.toArray();
  return {float(a[0].toDouble()), float(a[1].toDouble()),
          float(a[2].toDouble())};
}
[[noreturn]] void reject(S id, S message) {
  throw O{{"id", id}, {"message", message}};
}
Vec triple(J value, S field) {
  auto a = value.toArray();
  if (a.size() != 3)
    reject(field, "expected three components");
  for (auto x : a)
    if (!(std::abs(x.toDouble(NAN)) <= 1e6))
      reject(field, "invalid component");
  return xyz(value);
}
QQuaternion rotation(O f) {
  A q = f.value("xyzw").toArray();
  return QQuaternion(q.at(3).toDouble(), xyz(q));
}
double number(O o, S field, double low, double high) {
  double x = o.value(field).toDouble(NAN);
  if (!(x >= low && x <= high))
    reject(field, "missing or out of range");
  return x;
}
} // namespace
O Model::driveChain(const O &req, Motion &state) const {
  constexpr double rad = std::numbers::pi / 180;
  const QStringList fields = {"op",
                              "revision",
                              "dt",
                              "joints",
                              "stiffnessNPerMM",
                              "activation",
                              "gravityMps2",
                              "inertiaMode",
                              "rigidCollision",
                              "fleshFeedback",
                              "passiveContact",
                              "localContact",
                              "tendons",
                              "gapPair", "contactToleranceMM"};
  for (auto key : req.keys())
    if (!fields.contains(key))
      reject(key, "unexpected field");
  double dt = number(req, "dt", .0001, .1);
  O specs = req.value("joints").toObject(),
    rig = source.value("rig").toObject();
  bool solid = req.value("inertiaMode").toString() == "solid";
  if (req.contains("inertiaMode") && !solid)
    reject("inertiaMode", "expected solid");
  if (req.contains("rigidCollision") &&
      (!solid || !req.value("rigidCollision").isBool()))
    reject("rigidCollision", "expected boolean in solid mode");
  bool collide = req.value("rigidCollision").toBool();
  A events;
  S mode = solid ? "solidChain" : "driveChain";
  struct Coordinate {
    S joint, component, order;
    O options;
  };
  std::vector<Coordinate> coords;
  for (auto key : specs.keys()) {
    if (!cells.count(key))
      reject(key, "unknown joint");
    O spec = specs.value(key).toObject();
    if (cells.at(key).kind == Kind::Hinge)
      coords.push_back({key, {}, {}, spec});
    else if (solid && cells.at(key).kind == Kind::Ball) {
      S order = spec.value("order").toString();
      if (spec.size() != 3 || (order != "AB" && order != "BA"))
        reject(key, "expected order, A and B");
      for (S part : {S("A"), S("B")})
        coords.push_back({key, part, order, spec.value(part).toObject()});
    } else
      reject(key, "expected hinge or solid-mode ball");
  }
  int n = coords.size();
  if (n < 1 || n > 16)
    reject("joints", "expected 1 to 16 coordinates");
  if (state.time > 0 && (state.driven != mode || int(state.rates.size()) != n))
    reject("joints", "resetMotion before changing drives");
  auto below = [&](S body, S root) {
    while (!body.isEmpty()) {
      if (body == root)
        return true;
      body = rig.value(body).toObject().value("parent").toString();
    }
    return false;
  };
  std::vector<Joint> js;
  Vec gravity;
  if (req.contains("gravityMps2"))
    gravity = triple(req.value("gravityMps2"), "gravityMps2");
  using Row = std::vector<double>;
  Row angle(n), speed(n);
  std::set<S> identifiers;
  for (auto &[key, part, order, o] : coords) {
    S id = part.isEmpty() ? key : key + "." + part;
    if (!identifiers.insert(id).second)
      reject(id, "ambiguous coordinate name");
    S body;
    for (auto child : rig.keys())
      if (rig.value(child).toObject().value("joint") == key)
        body = child;
    if (body.isEmpty())
      reject(id, "unbound hinge");
    auto &joint = cells.at(key);
    Vec dir = xyz(joint.source.value("rotation" + part)).normalized();
    if (solid && (o.contains("inertiaKgM2") || o.contains("payload")))
      reject(id, "solid mode derives inertia from geometry");
    if (o.size() != (solid ? 4 : 5) + int(o.contains("loadNm")) +
                        int(o.contains("payload")))
      reject(id, "unexpected joint fields");
    Joint j{id,
            body,
            joint.points.first(),
            solid ? 0 : number(o, "inertiaKgM2", 1e-6, 1e4),
            number(o, "springNmPerRad", 0, 1e5),
            number(o, "dampingNmsPerRad", 0, 1e5),
            o.contains("loadNm") ? number(o, "loadNm", -1e5, 1e5) : 0,
            rad * number(o, "minDeg", -180, 0),
            rad * number(o, "maxDeg", 0, 180)};
    j.axis = dir;
    j.joint = key;
    j.component = part;
    j.order = order;
    j.inner = !part.isEmpty() && order.startsWith(part);
    if (o.contains("payload")) {
      auto payload = o.value("payload").toObject();
      if (payload.size() != 2)
        reject(id, "expected massKg and centerMM");
      j.mass = number(payload, "massKg", 1e-9, 1e4);
      j.center = triple(payload.value("centerMM"), "centerMM");
    }
    if (j.low == j.high)
      reject(id, "empty range");
    int i = js.size();
    if (state.time > 0) {
      if (!state.rates.count(id))
        reject(id, "resetMotion before changing drives");
      speed[i] = state.rates.at(id);
    }
    // startPose supplies initial angles at t=0, without angular velocity.
    if (state.time > 0 || state.controls.contains(key)) {
      O old = state.controls.value(key).toObject();
      if (old.value("order").toString() != order)
        reject(id, "resetMotion before changing order");
      angle[i] = old.value("deg" + part).toDouble() * rad;
      if (angle[i] < j.low - 1e-10 || angle[i] > j.high + 1e-10)
        reject(id, "outside limits");
    }
    js.push_back(j);
  }
  // A ball contributes two coordinate columns but no additional mass.
  std::vector<Joint> segments;
  if (!solid)
    segments = js;
  else
    for (auto &[id, c] : cells) {
      if (c.kind != Kind::RigidHex && c.kind != Kind::RigidTet)
        continue;
      if (std::none_of(js.begin(), js.end(),
                       [&](const Joint &j) { return below(id, j.body); }))
        continue;
      Joint segment{};
      segment.body = id;
      segment.mass = c.mass;
      O prop = massProperties(c);
      segment.center = xyz(prop.value("centerMM"));
      auto tensor = prop.value("tensorKgM2").toArray();
      for (int i = 0; i < 3; i++)
        segment.tensor[i] = xyz(tensor.at(i));
      segments.push_back(segment);
    }
  auto parents = [&](S body) {
    std::vector<int> indices;
    for (int i = 0; i < n; i++)
      if (below(body, js[i].body))
        indices.push_back(i);
    return indices;
  };
  std::vector<std::vector<int>> ancestors, upstream;
  for (auto &seg : segments)
    ancestors.push_back(parents(seg.body));
  for (auto &j : js)
    upstream.push_back(parents(j.body));
  std::vector<Vec> axes(n), pivots(n);
  std::vector<Row> M;
  Row weight, bias;
  double potential = 0;
  auto update = [&](const O &snapshot) {
    O frames = snapshot.value("frames").toObject(),
      world = snapshot.value("points").toObject();
    M.assign(n, Row(n));
    weight.assign(n, 0);
    bias.assign(n, 0);
    potential = 0;
    std::vector<Vec> axisRate(n), pivotRate(n);
    for (int i = 0; i < n; ++i) {
      S parent = rig.value(js[i].body).toObject().value("parent").toString();
      // AB = R_B R_A. The A axis follows B, the B axis follows the parent.
      if (js[i].inner)
        parent = js[i].body;
      axes[i] = parent.isEmpty() ? js[i].axis
                                 : rotation(frames.value(parent).toObject())
                                       .rotatedVector(js[i].axis)
                                       .normalized();
      pivots[i] = xyz(world.value(js[i].pivot)) * .001f;
    }
    auto cross = Vec::crossProduct;
    auto dot = Vec::dotProduct;
    for (int i = 0; i < n; ++i)
      for (int j : upstream[i])
        if (js[i].body != js[j].body || (js[i].inner && !js[j].inner)) {
          axisRate[i] += cross(axes[j], axes[i]) * speed[j];
          pivotRate[i] += cross(axes[j], pivots[i] - pivots[j]) * speed[j];
        }
    for (size_t s = 0; s < segments.size(); ++s) {
      auto &segment = segments[s];
      O f = frames.value(segment.body).toObject();
      Vec center = (rotation(f).rotatedVector(segment.center) +
                    xyz(f.value("translation"))) *
                   .001f;
      potential -= segment.mass * dot(gravity, center);
      std::vector<Vec> linear(n);
      Vec velocity, alpha, accel, omega;
      auto q = rotation(f);
      auto applyI = [&](Vec v) {
        if (!solid)
          return v * float(segment.inertia);
        Vec local = q.conjugated().rotatedVector(v);
        return q.rotatedVector(Vec{dot(segment.tensor[0], local),
                                   dot(segment.tensor[1], local),
                                   dot(segment.tensor[2], local)});
      };
      for (int i : ancestors[s]) {
        linear[i] = cross(axes[i], center - pivots[i]);
        velocity += linear[i] * speed[i];
        omega += axes[i] * speed[i];
        alpha += axisRate[i] * speed[i];
      }
      // J-dot times joint velocity at zero generalized acceleration.
      for (int i : ancestors[s])
        accel += (cross(axisRate[i], center - pivots[i]) +
                  cross(axes[i], velocity - pivotRate[i])) *
                 speed[i];
      Vec rotational = applyI(alpha) + cross(omega, applyI(omega));
      for (int i : ancestors[s]) {
        weight[i] += segment.mass * dot(linear[i], gravity);
        bias[i] += segment.mass * dot(linear[i], accel) +
                   (solid ? dot(axes[i], rotational)
                          : segment.inertia * dot(axes[i], alpha));
        for (int j : ancestors[s])
          if (j >= i) {
            double angular =
                solid ? dot(axes[i], applyI(axes[j]))
                      : segment.inertia *
                            (1. - .5 * (axes[i] - axes[j]).lengthSquared());
            M[i][j] += angular + segment.mass * dot(linear[i], linear[j]);
            M[j][i] = M[i][j];
          }
      }
    }
    for (int i = 0; i < n; i++)
      if (!(M[i][i] > 0))
        reject(js[i].id, "no moving inertia");
  };
  // Reduced tendon actuator: signed moment arms are the gradient of
  // excursion w.r.t. the joint coordinates. No geometry or extra mass.
  struct Tendon {
    S id;
    double pull, stiffness, slack, startPull;
    Row arms;
  };
  std::vector<Tendon> tendons;
  if (req.contains("tendons") && !req.value("tendons").isObject())
    reject("tendons", "expected actuator map");
  O paths = req.value("tendons").toObject();
  for (auto id : paths.keys()) {
    O path = paths.value(id).toObject();
    O arms = path.value("momentArmsMM").toObject();
    if (id.isEmpty() || path.size() != 3 + int(path.contains("slackMM")) +
                                      int(path.contains("startPullMM")) || arms.isEmpty())
      reject(id, "expected pullMM, stiffnessNPerMM and momentArmsMM");
    Tendon tendon{id, number(path, "pullMM", 0, 1e4),
                  number(path, "stiffnessNPerMM", 1e-9, 1e6),
                  path.contains("slackMM") ? number(path, "slackMM", 0, 1e4) : 0.,
                  path.contains("startPullMM") ? number(path, "startPullMM", 0, 1e4) : -1., Row(n)};
    for (int i = 0; i < n; ++i) {
      const S &key = js[i].id;
      if (!arms.contains(key))
        continue;
      double arm = number(arms, key, -1e4, 1e4);
      if (arm == 0)
        reject(key, "moment arm must be nonzero");
      tendon.arms[i] = arm;
      arms.remove(key);
    }
    if (!arms.isEmpty())
      reject(id, "unknown tendon coordinate");
    tendons.push_back(tendon);
  }
  double tolerance = req.contains("contactToleranceMM")
                         ? number(req, "contactToleranceMM", 0, 1e-4)
                         : 0;
  O tendonForces;
  O stiffness = req.value("stiffnessNPerMM").toObject(),
    levels = req.value("activation").toObject();
  if (!req.value("stiffnessNPerMM").isObject())
    reject("stiffnessNPerMM", "expected muscle map");
  O unused = levels;
  std::vector<Cable> cables;
  for (auto id : stiffness.keys()) {
    if (!cells.count(id))
      reject(id, "unknown muscle");
    auto &c = cells.at(id);
    O f = c.source.value("fiber").toObject();
    S bundle = f.value("bundle").toString(),
      other = c.source.value("secondBone").toString();
    if (bundle.isEmpty() || other.isEmpty())
      reject(id, "expected dual attached active fiber");
    auto anchor = [&](S body) {
      QStringList hits;
      for (auto key : c.points)
        if (cells.at(body).points.contains(key))
          hits << key;
      if (hits.size() != 1)
        reject(id, "expected one anchor per end");
      return hits.first();
    };
    S a = anchor(c.host), b = anchor(other);
    Vec line = points.at(b) - points.at(a);
    if (std::abs(Vec::dotProduct(line.normalized(),
                                 xyz(f.value("axis")).normalized())) < .99999)
      reject(id, "unaligned fiber");
    Cable path{id,
               bundle,
               a,
               b,
               line.length(),
               number(stiffness, id, 1e-9, 1e6) *
                   f.value("strength").toDouble(),
               f.value("maxShortening").toDouble(),
               {}};
    bool spans = false;
    for (auto &j : js) {
      int side = int(below(other, j.body)) - int(below(c.host, j.body));
      path.side.push_back(side);
      spans |= side != 0;
    }
    if (!spans)
      reject(id, "muscle spans no selected joint");
    if (levels.contains(bundle))
      number(levels, bundle, 0, 1);
    unused.remove(bundle);
    cables.push_back(path);
  }
  if (!unused.isEmpty())
    reject("activation", "unknown force path");
  if (req.contains("fleshFeedback") &&
      (!solid || !req.value("fleshFeedback").isBool()))
    reject("fleshFeedback", "expected boolean in solid mode");
  Motion trial = state;
  trial.collectReactions = req.value("fleshFeedback").toBool();
  const bool passive = req.value("passiveContact").toBool();
  if (req.contains("passiveContact") &&
      (!req.value("passiveContact").isBool() ||
       (passive && !trial.collectReactions)))
    reject("passiveContact", "requires fleshFeedback");
  const bool local = req.value("localContact").toBool();
  if (req.contains("localContact") &&
      (!req.value("localContact").isBool() || (local && !passive)))
    reject("localContact", "requires passiveContact");
  int probes = 0;
  Row reducedSteps(n);
  A fleshEvents, correctionEvents, gaps;
  double dissipated = 0;
  Row tissue(n);
  int count = std::ceil(dt * (solid ? 480 : 240)), steps = 0, hits = 0,
      boneHits = 0;
  double h = dt / count, peak = 0;
  O result, controls = state.controls, forces, joints;
  Row impulses(n);
  O pullSamples;
  for (int k = 1; k <= count; k++) {
    const auto priorEvents = events.size();
    Row startAngle = angle;
    O snapshot = pose(controls);
    if (collide && k == 1 &&
        !rigidContacts(snapshot.value("points").toObject()).isEmpty())
      reject("rigidCollision", "initial overlap; inspect rigidContacts");
    update(snapshot);
    O world = snapshot.value("points").toObject(), activation;
    Row rhs(n), tau(n);
    for (auto &p : cables) {
      double start = state.activation.value(p.bundle).toDouble();
      double level =
          start + (levels.value(p.bundle).toDouble() - start) * k / count;
      activation[p.bundle] = level;
      Vec a = xyz(world.value(p.a)), b = xyz(world.value(p.b));
      Vec forceDir = (a - b).normalized();
      double force =
          p.k *
          std::max(0., (a - b).length() - p.rest * (1 - level * p.shortening));
      O torques;
      for (int i = 0; i < n; i++)
        if (p.side[i]) {
          Vec arm = (p.side[i] > 0 ? b : a) - xyz(world.value(js[i].pivot));
          double moment =
              .001 * force * p.side[i] *
              Vec::dotProduct(axes[i], Vec::crossProduct(arm, forceDir));
          tau[i] += moment;
          torques[js[i].id] = moment;
        }
      forces[p.id] = O{{"tensionN", force}, {"torqueNm", torques}};
    }
    Row tendonTau(n), positive(n), negative(n);
    for (const auto &t : tendons) {
      double excursion = 0;
      for (int i = 0; i < n; ++i)
        excursion += t.arms[i] * angle[i];
      // Sample the actuator at each joint tick, independently of tissue retries.
      double pull = t.pull;
      if (t.startPull >= 0) {
        pull = std::lerp(t.startPull, t.pull, double(k) / count);
        auto samples = pullSamples.take(t.id).toArray();
        samples.append(pull);
        pullSamples[t.id] = samples;
      }
      double extension = std::max(0., pull - t.slack - excursion);
      double tension = t.stiffness * extension;
      O torques;
      for (int i = 0; i < n; ++i) {
        if (t.arms[i] == 0)
          continue;
        double moment = .001 * t.arms[i] * tension;
        tendonTau[i] += moment;
        positive[i] += std::max(0., moment);
        negative[i] += std::max(0., -moment);
        torques[js[i].id] = moment;
      }
      tendonForces[t.id] = O{{"excursionMM", excursion},
                             {"extensionMM", extension},
                             {"tensionN", tension},
                             {"elasticJ", .0005 * tension * extension},
                             {"torqueNm", torques}};
    }
    auto A = M;
    for (int i = 0; i < n; i++) {
      auto &j = js[i];
      rhs[i] = h * (tau[i] + tendonTau[i] + weight[i] - bias[i] + j.load -
                    j.spring * angle[i]);
      for (int l = 0; l < n; l++)
        rhs[i] += M[i][l] * speed[l];
      A[i][i] += h * j.drag;
    }
    auto solveRates = [&]() {
      // Projected Gauss-Seidel keeps impact impulses coupled across joints.
      bool solved = false;
      for (int iter = 0; iter < 512; iter++) {
        double diff = 0;
        for (int i = 0; i < n; i++) {
          double r = rhs[i];
          for (int l = 0; l < n; l++)
            if (i != l)
              r -= A[i][l] * speed[l];
          double v = std::clamp(r / A[i][i], (js[i].low - angle[i]) / h,
                                (js[i].high - angle[i]) / h);
          diff = std::max(diff, std::abs(v - speed[i]));
          speed[i] = v;
        }
        if (diff < 1e-10) {
          solved = true;
          break;
        }
      }
      if (!solved)
        reject("joints", "coupled solve did not converge");
    };
    solveRates();
    for (int i = 0; i < n; i++) {
      auto &j = js[i];
      if (std::abs(speed[i] * h) > 5 * rad)
        reject(j.id, "reduce dt");
      double impulse = -rhs[i];
      for (int l = 0; l < n; l++)
        impulse += A[i][l] * speed[l];
      impulses[i] += impulse;
      angle[i] = std::clamp(angle[i] + h * speed[i], j.low, j.high);
      O ctl = controls.value(j.joint).toObject();
      ctl["deg" + j.component] = angle[i] / rad;
      if (!j.order.isEmpty())
        ctl["order"] = j.order;
      controls[j.joint] = ctl;
      trial.rates[j.id] = speed[i];
      O report{{"speedRadS", speed[i]},
               {"muscleNm", tau[i]},
               {"gravityNm", weight[i]},
               {"biasNm", bias[i]},
               {"limitImpulseNms", impulses[i]}};
      if (!tendons.empty()) {
        report["tendonNm"] = tendonTau[i];
        report["opposingNm"] = std::min(positive[i], negative[i]);
      }
      joints[j.id] = report;
    }
    if (collide) {
      Row proposed = angle;
      auto sample = [&](double fraction) {
        // Retain the pose of joints outside the active dynamic chain.
        O ctl = controls;
        for (int i = 0; i < n; i++) {
          auto &j = js[i];
          O item = ctl.value(j.joint).toObject();
          item["deg" + j.component] =
              (startAngle[i] + fraction * (proposed[i] - startAngle[i])) / rad;
          if (!j.order.isEmpty())
            item["order"] = j.order;
          ctl[j.joint] = item;
        }
        return ctl;
      };
      // Limit the summed angular sweep to half a degree per sample.
      double sweep = 0;
      for (int i = 0; i < n; i++)
        sweep += std::abs(proposed[i] - startAngle[i]);
      int samples = std::max(1, int(std::ceil(sweep / (.5 * rad))));
      double safe = 0;
      for (int s = 1; s <= samples; s++) {
        double unsafe = double(s) / samples;
        auto detect = [&](double t) {
          return rigidContacts(pose(sample(t)).value("points").toObject());
        };
        QJsonArray collisions = detect(unsafe);
        if (collisions.isEmpty()) {
          safe = unsafe;
          continue;
        }
        for (int cut = 0; cut < 18; cut++) {
          double mid = (safe + unsafe) * .5;
          QJsonArray test = detect(mid);
          if (test.isEmpty())
            safe = mid;
          else {
            unsafe = mid;
            collisions = test;
          }
        }
        controls = safe == 0 ? trial.controls : sample(safe);
        if (controls.isEmpty())
          controls = sample(0);
        for (int i = 0; i < n; i++)
          angle[i] = startAngle[i] + safe * (proposed[i] - startAngle[i]);
        update(pose(controls));
        // Solve M x = J^T for each approaching normal. No restitution.
        std::vector<Row> L(n, Row(n));
        for (int i = 0; i < n; i++)
          for (int j = 0; j <= i; j++) {
            double v = M[i][j];
            for (int l = 0; l < j; l++)
              v -= L[i][l] * L[j][l];
            if (i == j && !(v > 0))
              reject("rigidCollision", "singular inertia");
            L[i][j] = i == j ? std::sqrt(v) : v / L[j][j];
          }
        for (auto entry : collisions) {
          O contact = entry.toObject();
          Vec point = xyz(contact.value("pointMM")) * .001f,
              normal = xyz(contact.value("normal"));
          Row J(n), x(n);
          double closing = 0;
          for (int i = 0; i < n; i++) {
            int side = int(below(contact.value("b").toString(), js[i].body)) -
                       int(below(contact.value("a").toString(), js[i].body));
            J[i] = side *
                   Vec::dotProduct(
                       normal, Vec::crossProduct(axes[i], point - pivots[i]));
            closing -= speed[i] * J[i];
            x[i] = J[i];
            for (int j = 0; j < i; j++)
              x[i] -= L[i][j] * x[j];
            x[i] /= L[i][i];
          }
          double effective = 0;
          for (int i = n - 1; i >= 0; i--) {
            for (int j = i + 1; j < n; j++)
              x[i] -= L[j][i] * x[j];
            x[i] /= L[i][i];
            effective += J[i] * x[i];
          }
          double impulse =
              effective > 1e-15 ? std::max(0., closing) / effective : 0;
          for (int i = 0; i < n; i++)
            speed[i] += impulse * x[i];
          contact["normalImpulseNs"] = impulse;
          contact["timeS"] = state.time + (k - 1 + safe) * h;
          contact["probeDepthMM"] = contact.take("depthMM");
          events.append(contact);
        }
        // Continue tangential and independent motion when the remaining
        // interval is clear. Keep the impact pose on a second obstruction.
        double remainingSweep = 0;
        for (int i = 0; i < n; i++) {
          startAngle[i] = angle[i];
          proposed[i] = std::clamp(angle[i] + (1 - safe) * h * speed[i],
                                   js[i].low, js[i].high);
          remainingSweep += std::abs(proposed[i] - angle[i]);
        }
        if (remainingSweep > 1e-12 && remainingSweep <= 60 * rad) {
          int pieces = std::ceil(remainingSweep / (.5 * rad));
          bool clear = true;
          for (int l = 1; l <= pieces; l++)
            if (!rigidContacts(pose(sample(double(l) / pieces))
                                   .value("points")
                                   .toObject())
                     .isEmpty()) {
              clear = false;
              break;
            }
          if (clear) {
            angle = proposed;
            controls = sample(1);
          }
        }
        for (int i = 0; i < n; i++) {
          trial.rates[js[i].id] = speed[i];
          auto row = joints.value(js[i].id).toObject();
          row["speedRadS"] = speed[i];
          joints[js[i].id] = row;
        }
        break;
      }
    }
    auto advance = [&](Motion &m, const O &ctl) {
      O input{{"controls", ctl},
                       {"dt", h},
                       {"activation", activation},
                       {"contactToleranceMM", tolerance}};
      if (req.contains("gapPair"))
        input["gapPair"] = req.value("gapPair");
      return step(m, input);
    };
    auto reaction = [&](const Motion &m, int i) {
      double kick = 0;
      for (const auto &[body, r] : m.reactions)
        if (below(body, js[i].body))
          kick += Vec::dotProduct(
              axes[i], r.momentNms - Vec::crossProduct(pivots[i], r.impulseNs));
      return kick;
    };
    if (passive) {
      // Project reactions onto the coordinated motion using the substep's
      // initial mass matrix. Each probe starts from the same tissue state.
      Motion candidate = trial;
      result = advance(candidate, controls);
      // Only slow axes opposing the contact. The other rates remain
      // prescribed during this projection, including during tissue probes.
      Row direction = speed;
      if (local)
        for (int i = 0; i < n; ++i)
          if (speed[i] * reaction(candidate, i) >= 0)
            direction[i] = 0;
      Row momentum(n);
      double twiceK = 0, crossTerm = 0;
      auto project = [&]() {
        twiceK = crossTerm = 0;
        for (int i = 0; i < n; ++i) {
          momentum[i] = 0;
          for (int j = 0; j < n; ++j)
            momentum[i] += M[i][j] * direction[j];
          twiceK += momentum[i] * direction[i];
          crossTerm += momentum[i] * (speed[i] - direction[i]);
        }
      };
      project();
      // A negative coupling can make stopping a subset add kinetic energy.
      // Use coordinated braking in that case.
      if (local && crossTerm < -.5 * twiceK) {
        direction = speed;
        project();
      }
      auto work = [&]() {
        double value = 0;
        for (int i = 0; i < n; ++i)
          value += direction[i] * reaction(candidate, i);
        return value;
      };
      double fraction = 1;
      if (events.size() == priorEvents && twiceK > 0 && work() < 0) {
        double lo = 0, hi = 1;
        // Test static support first to avoid creep at the bisection floor.
        for (int iter = 0; iter <= 12; ++iter) {
          fraction = iter == 0 ? 0 : (lo + hi) * .5;
          for (int i = 0; i < n; ++i) {
            angle[i] = startAngle[i] +
                       h * (speed[i] - direction[i] + direction[i] * fraction);
            O ctl = controls.value(js[i].joint).toObject();
            ctl["deg" + js[i].component] = angle[i] / rad;
            controls[js[i].joint] = ctl;
          }
          candidate = trial;
          result = advance(candidate, controls);
          ++probes;
          double target = 1 + work() / twiceK;
          if (iter == 0 && target <= 0)
            break;
          if (target > fraction)
            lo = fraction;
          else
            hi = fraction;
        }
      }
      if (local && collide && fraction < 1) {
        // The revised path may leave the already checked rigid sweep.
        double sweep = 0;
        for (int i = 0; i < n; ++i)
          sweep += std::abs(angle[i] - startAngle[i]);
        int pieces = std::max(1, int(std::ceil(sweep / (.5 * rad))));
        for (int part = 1; part <= pieces; ++part) {
          O sample = controls;
          for (int i = 0; i < n; ++i) {
            O ctl = sample.value(js[i].joint).toObject();
            ctl["deg" + js[i].component] =
                (startAngle[i] + (angle[i] - startAngle[i]) * part / pieces) /
                rad;
            sample[js[i].joint] = ctl;
          }
          if (!rigidContacts(pose(sample).value("points").toObject()).isEmpty())
            reject("localContact", "rigid conflict on revised path");
        }
      }
      trial = std::move(candidate);
      dissipated += (1 - fraction) * (.5 * twiceK * (1 + fraction) + crossTerm);
      for (int i = 0; i < n; ++i) {
        if (fraction < 1 && direction[i] != 0)
          ++reducedSteps[i];
        speed[i] += direction[i] * (fraction - 1);
        tissue[i] += (fraction - 1) * momentum[i];
        trial.rates[js[i].id] = speed[i];
        O row = joints.value(js[i].id).toObject();
        row["speedRadS"] = speed[i];
        joints[js[i].id] = row;
      }
    } else {
      result = advance(trial, controls);
    }
    if (!passive && trial.collectReactions && !trial.reactions.empty()) {
      update(result);
      A = M;
      for (int i = 0; i < n; ++i) {
        double kick = reaction(trial, i);
        tissue[i] += kick;
        rhs[i] = kick;
        for (int j = 0; j < n; ++j)
          rhs[i] += M[i][j] * speed[j];
      }
      solveRates();
      for (int i = 0; i < n; ++i) {
        double limit = -rhs[i];
        for (int j = 0; j < n; ++j)
          limit += M[i][j] * speed[j];
        impulses[i] += limit;
        trial.rates[js[i].id] = speed[i];
        O row = joints.value(js[i].id).toObject();
        row["speedRadS"] = speed[i];
        row["limitImpulseNms"] = impulses[i];
        joints[js[i].id] = row;
      }
    }
    auto appendEvents = [&](const QJsonArray &source, QJsonArray &events) {
      for (auto hit : source) {
        O event = hit.toObject();
        event["substep"] = steps + event.value("substep").toInt();
        event["endOffsetSeconds"] = (k - 1) * h + event.value("endOffsetSeconds").toDouble();
        events.append(event);
      }
    };
    appendEvents(result.value("fleshEvents").toArray(), fleshEvents);
    appendEvents(result.value("correctionEvents").toArray(), correctionEvents);
    appendEvents(result.value("gapSamples").toArray(), gaps);
    steps += result.value("substeps").toInt();
    hits += result.value("contactSteps").toInt();
    boneHits += result.value("boneContactSteps").toInt();
    peak = std::max(peak, result.value("peakResidualMM").toDouble());
  }
  update(result);
  O matrix;
  for (int i = 0; i < n; i++) {
    O row;
    for (int j = 0; j < n; j++)
      row[js[j].id] = M[i][j];
    matrix[js[i].id] = row;
  }
  if (trial.collectReactions)
    for (int i = 0; i < n; ++i) {
      O row = joints.value(js[i].id).toObject();
      row["fleshImpulseNms"] = tissue[i];
      if (local)
        row["brakedSteps"] = int(reducedSteps[i]);
      joints[js[i].id] = row;
    }
  trial.collectReactions = false;
  trial.reactions.clear();
  double energy = 0;
  for (int i = 0; i < n; i++)
    for (int j = 0; j < n; j++)
      energy += .5 * M[i][j] * speed[i] * speed[j];
  result["chain"] = O{{"controls", controls},
                      {"joints", joints},
                      {"lastStepForces", forces},
                      {"kineticJ", energy},
                      {"gravityPotentialJ", potential},
                      {"massMatrixKgM2", matrix},
                      {"jointSteps", count}};
  if (!tendons.empty()) {
    O chain = result["chain"].toObject();
    chain["lastStepTendons"] = tendonForces;
    if (!pullSamples.isEmpty())
      chain["pullSamplesMM"] = pullSamples;
    result["chain"] = chain;
  }
  if (passive)
    result["passiveContact"] =
        O{{"probeCount", probes}, {"removedKineticJ", dissipated}};
  if (collide) {
    if (!rigidContacts(result.value("points").toObject()).isEmpty())
      reject("rigidCollision", "unresolved overlap");
    result["rigidEvents"] = events;
  }
  result["substeps"] = steps;
  result["contactSteps"] = hits;
  result["fleshEvents"] = fleshEvents;
  result["correctionEvents"] = correctionEvents;
  if (!gaps.isEmpty()) {
    result["gapPair"] = req.value("gapPair");
    result["gapSamples"] = gaps;
  }
  result["boneContactSteps"] = boneHits;
  result["peakResidualMM"] = peak;
  trial.driven = mode;
  state = std::move(trial);
  return result;
}
} // namespace bfs::units
