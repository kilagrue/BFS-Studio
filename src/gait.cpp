#include "gait.h"
#include "limbs.h"
#include <algorithm>
#include <cmath>
#include <numbers>
namespace bfs {
Vec massCenter(const Body &body) {
  // Uniform density at bind time. Deformation moves mass without creating it.
  double total = 0, acc[3] = {};
  for (auto &t : body.cells) {
    double mass = std::abs(t.volume);
    for (int i : t.ids)
      for (int j = 0; j < 3; j++)
        acc[j] += mass * body.points[i][j];
    total += mass;
  }
  if (total == 0)
    return {};
  return Vec(acc[0] / (4 * total), acc[1] / (4 * total), acc[2] / (4 * total));
}
namespace {
const QStringList sides = {"L", "R"};
int bone(const Compiled &c, S id) {
  int i = c.order.indexOf(id);
  if (i < 0)
    fail("GAIT", "/clip/gait", "Missing " + id);
  return i;
}
} // namespace
O gaitPose(Compiled &c, O g, double phase, double cycles) {
  S path = "/clip/gait";
  fields(g, path,
         {"mode", "stride", "lift", "floor", "travel", "sway", "swing"}, false);
  bool run = g["mode"] == "run";
  if (!run && g["mode"] != "walk")
    fail("GAIT", path + "/mode", "Expected walk or run");
  auto read = [&](S key, double fallback, double low, double high) {
    double n = g.contains(key) ? g[key].toDouble(low - 1) : fallback;
    if (!std::isfinite(n) || n < low || n > high)
      fail("RANGE", path + "/" + key, S("Expected %1..%2").arg(low).arg(high));
    return n;
  };
  if (g.contains("travel") && !g["travel"].isBool())
    fail("TYPE", path + "/travel", "Expected boolean");
  double stride = read("stride", run ? 11 : 6, .1, 16),
         floor = read("floor", 0, -1000, 1000),
         lift = read("lift", run ? 1.7 : .68, .05, 3),
         sway = read("sway", run ? .17 : .38, 0, 1),
         swing = read("swing", run ? 32 : 21, 0, 55), advance = stride * cycles;
  bool travel = g.value("travel").toBool(true);
  if (std::abs(advance) > 9000 && travel)
    fail("RANGE", "/time", "Travel exceeds world bounds");
  constexpr double turn = 2 * std::numbers::pi;
  double duty = run ? .37 : .61;
  auto &bones = c.project.bones;
  if (bone(c, "pelvis") != 0)
    fail("GAIT", path, "Expected humanoid pelvis root");
  // Establish a level reference for the legs independently of the captured
  // pose.
  Vec origin = bones[0].offset;
  bones[0].offset = {};
  bones[0].pose = {};
  for (auto side : sides)
    for (S part : QStringList{"hip_", "thigh_", "shin_", "foot_"})
      bones[bone(c, part + side)].pose = {};
  Body rest;
  rest.build(c.project);
  O feet = footContacts(c, rest, 0);
  double x = sway * std::cos(turn * (phase - duty * .5));
  double bob = std::cos(2 * turn * (phase - duty * .5));
  double rootY = 1e9, limit = 1e9;
  A rules;
  O targets;
  for (auto side : sides) {
    int thigh = bone(c, "thigh_" + side), shin = bone(c, "shin_" + side),
        foot = bone(c, "foot_" + side);
    if (bones[foot].parent != shin || bones[shin].parent != thigh ||
        bones[thigh].parent != bone(c, "hip_" + side))
      fail("GAIT", path, "Expected consecutive leg bones");
    double p = phase + (side == "L" ? 0 : .5);
    p -= std::floor(p);
    double u = std::max(0., (p - duty) / (1 - duty));
    // During stance the local foot retreats exactly as fast as the root moves.
    double z = stride * (duty * .5 - p + u * u * (3 - 2 * u));
    double height = lift * std::pow(std::sin(std::numbers::pi * u), 2);
    double sole = feet[side].toObject()["clearance"].toDouble();
    auto ankle = rest.anchors[foot] + Vec(0, floor - sole + height, z);
    auto hip = rest.anchors[thigh] + Vec(x, 0, 0);
    double reach = .1 * (bones[thigh].length + bones[shin].length) - .04;
    Vec diff = ankle - hip;
    double sq = reach * reach - diff.x() * diff.x() - diff.z() * diff.z();
    if (sq <= 0)
      fail("GAIT", path + "/stride", "Stride exceeds leg reach");
    limit = std::min(limit, ankle.y() - hip.y() + std::sqrt(sq));
    rootY = std::min(rootY, floor - sole - (run ? .55 : .32) +
                                (run ? -.49 : .14) * bob);
    rules.append(O{{"type", "ik"},
                   {"chain", A{"thigh_" + side, "shin_" + side}},
                   {"target", xyz(ankle)},
                   {"pole", xyz(hip + Vec(0, floor - sole, 10))}});
    targets[side] =
        O{{"stance", p <= duty}, {"target", xyz(ankle)}, {"lift", height}};
    int arm = c.order.indexOf("upperArm_" + side),
        elbow = c.order.indexOf("forearm_" + side);
    if (arm >= 0 && elbow >= 0 && bones[arm].parent >= 0 &&
        bones[elbow].parent == arm) {
      float sign = side == "L" ? 1 : -1;
      float angle = swing * std::sin(turn * (duty * .5 - p));
      auto rot = QQuaternion::fromAxisAndAngle(1, 0, 0, angle + (run ? 23 : 7));
      auto desired =
          rot * QQuaternion::fromAxisAndAngle(0, 0, 1, -90 + sign * 12);
      auto parent = rest.rotations[bones[arm].parent];
      auto bind =
          QQuaternion::fromEulerAngles(0, bones[arm].twist, bones[arm].bend);
      bones[arm].pose = ((parent * bind).conjugated() * desired).normalized();
      bones[elbow].pose =
          QQuaternion::fromAxisAndAngle(0, 1, 0, run ? -66 : -19);
    }
  }
  bones[0].offset = Vec(x, std::min(rootY, limit), 0);
  auto solved = compileModel(solveRig(migrate(c.project), rules).model);
  Body fk;
  fk.build(solved.project);
  Vec shift(origin.x(), 0, origin.z() + (travel ? advance : 0));
  for (auto side : sides) {
    int i = bone(c, "foot_" + side);
    // Cancel shin pitch and twist so the sole keeps its bind orientation.
    solved.project.bones[i].pose =
        (fk.rotations[i].conjugated() * rest.rotations[i]).normalized();
    auto item = targets[side].toObject();
    item["target"] = xyz(vector3(item["target"], path) + shift);
    targets[side] = item;
  }
  solved.project.bones[0].offset += shift;
  c = std::move(solved);
  return {{"mode", g["mode"]},   {"feet", targets},
          {"floor", floor},      {"travelZ", travel ? advance : 0.},
          {"distance", advance}, {"pelvisDrop", std::max(0., rootY - limit)},
          {"stride", stride}};
}
void measureGait(RigSolution &solution, O plan) {
  auto c = compileModel(solution.model);
  Body body;
  body.build(c.project);
  auto feet = plan["feet"].toObject(),
       actual = footContacts(c, body, plan["floor"].toDouble());
  for (auto side : sides) {
    auto item = feet[side].toObject();
    auto ankle = body.anchors[bone(c, "foot_" + side)];
    float error = (ankle - vector3(item["target"], "/clip/gait")).length();
    item["error"] = error;
    item["ankle"] = xyz(ankle);
    item["sole"] = actual[side];
    feet[side] = item;
    solution.reports.append(O{{"type", "gait"},
                              {"side", side},
                              {"residual", error},
                              {"converged", error < .001f}});
  }
  plan["feet"] = feet;
  plan["centerOfMass"] = xyz(massCenter(body));
  solution.gait = plan;
}
} // namespace bfs
