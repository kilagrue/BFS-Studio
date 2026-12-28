#include "rig.h"
#include <QtMath>
#include <algorithm>
#include <cmath>
namespace bfs {
namespace {
using Q = QQuaternion;
float dot(Vec a, Vec b) { return Vec::dotProduct(a, b); }
Vec unit(Vec a, Vec fallback) {
  return a.length() > 1e-6f ? a.normalized() : fallback;
}
Vec perpendicular(Vec d, Vec preferred) {
  auto axis = std::abs(d.y()) < .8f ? Vec(0, 1, 0) : Vec(0, 0, 1);
  auto project = [d](Vec v) { return v - d * dot(d, v); };
  return unit(project(preferred), project(axis).normalized());
}
Q align(Vec a, Vec b) {
  auto n = Vec::crossProduct(a, b);
  float angle = qRadiansToDegrees(std::atan2(n.length(), dot(a, b)));
  return Q::fromAxisAndAngle(unit(n, perpendicular(a, {0, 1, 0})), angle);
}
float scalar(J v, S path, float lo = -180, float hi = 180) {
  double n = v.toDouble(lo - 1);
  if (!std::isfinite(n) || n < lo || n > hi)
    fail("RANGE", path, S("Expected %1..%2").arg(lo).arg(hi));
  return n;
}
Vec axis(J v, S path) {
  int i = QStringList{"x", "y", "z"}.indexOf(v.toString());
  if (i < 0)
    fail("AXIS", path, "Expected x, y or z");
  Vec d;
  d[i] = 1;
  return d;
}
float twist(Q q, Vec d) {
  return std::remainder(
      qRadiansToDegrees(2.f * std::atan2(dot(q.vector(), d), q.scalar())),
      360.f);
}
struct FK {
  std::vector<Vec> start, end;
  std::vector<Q> rot;
  explicit FK(const Project &p) {
    for (auto &b : p.bones) {
      auto q = ((b.parent < 0 ? Q() : rot[b.parent]) * b.local()).normalized();
      start.push_back(b.parent < 0 ? b.offset : end[b.parent]);
      rot.push_back(q);
      end.push_back(start.back() + q * Vec(b.length * .1f, 0, 0));
    }
  }
};
struct Goal {
  int index, bone;
  Vec target, local;
};
class Solver {
  Compiled c;
  std::vector<Goal> goals;
  A reports;
  int find(J id, S path) {
    int i = c.order.indexOf(id.toString());
    if (i < 0)
      fail("REFERENCE", path, "Unknown bone");
    return i;
  }
  void orient(int i, Vec local, Vec desired) {
    FK fk(c.project);
    auto &b = c.project.bones[i];
    Q world = fk.rot[i];
    auto correction = align(world * local, desired);
    b.pose = (b.pose * world.conjugated() * correction * world).normalized();
  }
  void ik(O o, S path, O &report) {
    QStringList keys = {"type", "chain", "target"};
    if (o.contains("pole"))
      keys << "pole";
    fields(o, path, keys);
    auto chain = o["chain"].toArray();
    int n = chain.size();
    if (n < 2 || n > 64)
      fail("CHAIN", path + "/chain", "Expected 2..64 consecutive bones");
    FK fk(c.project);
    std::vector<int> ids;
    std::vector<float> lengths;
    std::vector<Vec> x;
    float total = 0, longest = 0;
    for (int j = 0; j < n; j++) {
      auto ref = path + "/chain/" + S::number(j);
      int i = find(chain[j], ref);
      auto &bone = c.project.bones[i];
      if (j && bone.parent != ids.back())
        fail("CHAIN", ref, "Expected direct child");
      ids.push_back(i);
      lengths.push_back(.1f * bone.length);
      total += lengths.back();
      longest = std::max(longest, lengths.back());
      x.push_back(fk.start[i]);
    }
    x.push_back(fk.end[ids.back()]);
    Vec root = x[0], target = vector3(o["target"], path + "/target");
    float dist = (target - root).length(),
          minimum = std::max(0.f, 2 * longest - total);
    Vec d = unit(target - root, unit(x.back() - root, {1, 0, 0}));
    Vec pole = o.contains("pole") ? vector3(o["pole"], path + "/pole") : x[1];
    Vec side = perpendicular(d, pole - root);
    int passes = 0;
    if (n == 2) {
      // Intersect the two reach spheres in the pole plane.
      float a = lengths[0], b = lengths[1],
            r = std::clamp(dist, minimum, total);
      float u = r > 1e-6f ? (a * a - b * b + r * r) / (2 * r) : 0;
      if (r >= total)
        u = a;
      if (r <= minimum && minimum > 0)
        u = a > b ? a : -a;
      x[1] = root + d * u + side * std::sqrt(std::max(0.f, a * a - u * u));
      x[2] = root + d * r;
    } else if (dist >= total) {
      for (int j = 0; j < n; j++)
        x[j + 1] = x[j] + d * lengths[j];
    } else if (dist <= minimum && minimum > 0) {
      for (int j = 0; j < n; j++)
        x[j + 1] = x[j] + d * (lengths[j] == longest ? longest : -lengths[j]);
    } else {
      // Escape collinear fixed points before alternating end and root
      // constraints.
      float offAxis = 0;
      for (int j = 1; j < n; j++)
        offAxis = std::max(offAxis, Vec::crossProduct(x[j] - root, d).length());
      if (offAxis < 1e-4f || o.contains("pole"))
        for (int j = 1; j < n; j++)
          x[j] = root + (target - root) * (float(j) / n) +
                 side * (total * .25f * std::sin(3.14159265f * j / n));
      for (; passes < 96;) {
        passes++;
        x[n] = target;
        for (int j = n - 1; j >= 0; j--)
          x[j] = x[j + 1] + unit(x[j] - x[j + 1], -d) * lengths[j];
        x[0] = root;
        for (int j = 0; j < n; j++)
          x[j + 1] = x[j] + unit(x[j + 1] - x[j], d) * lengths[j];
        if ((x[n] - target).length() < .0001f)
          break;
      }
    }
    for (int j = 0; j < n; j++)
      orient(ids[j], {1, 0, 0}, unit(x[j + 1] - x[j], d));
    goals.push_back({int(reports.size()), ids.back(), target, {}});
    report["method"] = n == 2 ? "twoBone" : "FABRIK";
    report["iterations"] = passes;
    report["inReach"] = dist <= total + 1e-5f && dist >= minimum - 1e-5f;
    report["target"] = xyz(target);
    report["bone"] = chain.last();
  }
  void rule(O o, S path) {
    auto type = o["type"].toString();
    O report{{"type", type}};
    if (type == "ik")
      ik(o, path, report);
    else {
      int i = find(o["bone"], path + "/bone");
      auto &b = c.project.bones[i];
      report["bone"] = b.boneId;
      if (type == "aim") {
        QStringList keys = {"type", "bone", "target"};
        if (o.contains("axis"))
          keys << "axis";
        fields(o, path, keys);
        Vec local =
            o.contains("axis") ? axis(o["axis"], path + "/axis") : Vec(1, 0, 0);
        Vec target = vector3(o["target"], path + "/target");
        auto delta = target - FK(c.project).start[i];
        if (delta.length() < 1e-6f)
          fail("TARGET", path, "Target at pivot");
        orient(i, local, delta.normalized());
        goals.push_back({int(reports.size()), i, target, local});
      } else if (type == "mirror") {
        fields(o, path, {"type", "bone", "source", "axis"});
        auto q = c.project.bones[find(o["source"], path + "/source")].pose;
        Vec normal = axis(o["axis"], path + "/axis");
        b.pose =
            Q(q.scalar(), normal * (2 * dot(normal, q.vector())) - q.vector());
      } else if (type == "driver") {
        bool curve = o.contains("curve");
        fields(o, path,
               {"type", "bone", "source", "sourceAxis", "axis",
                curve ? "curve" : "ratio"});
        auto q = c.project.bones[find(o["source"], path + "/source")].pose;
        float input = twist(q, axis(o["sourceAxis"], path + "/sourceAxis")),
              output = 0;
        if (curve) {
          A points = o["curve"].toArray();
          if (points.size() < 2 || points.size() > 64)
            fail("CURVE", path + "/curve", "Expected 2..64 ordered points");
          float prev = -181, prevY = 0;
          for (auto point : points) {
            auto pair = point.toArray();
            if (pair.size() != 2)
              fail("CURVE", path, "Expected [input,output]");
            float x = scalar(pair[0], path), y = scalar(pair[1], path);
            if (x <= prev)
              fail("CURVE", path, "Inputs must increase");
            if (prev < -180)
              output = y;
            else if (input > prev)
              output = std::lerp(prevY, y,
                                 std::min(1.f, (input - prev) / (x - prev)));
            prev = x;
            prevY = y;
          }
        } else
          output = input * scalar(o["ratio"], path + "/ratio", -10, 10);
        b.pose = Q::fromAxisAndAngle(axis(o["axis"], path + "/axis"), output);
        report["inputDeg"] = input;
        report["outputDeg"] = output;
      } else if (type == "limit") {
        fields(o, path, {"type", "bone", "axis", "min", "max"});
        Vec d = axis(o["axis"], path + "/axis");
        float lo = scalar(o["min"], path + "/min"),
              hi = scalar(o["max"], path + "/max");
        if (lo > hi)
          fail("RANGE", path, "min exceeds max");
        float input = twist(b.pose, d), output = std::clamp(input, lo, hi);
        auto limited = Q::fromAxisAndAngle(d, output);
        report["limited"] =
            std::abs(Q::dotProduct(limited, b.pose)) < .999999f ||
            input != output;
        report["inputDeg"] = input;
        report["outputDeg"] = output;
        b.pose = limited;
      } else
        fail("TYPE", path + "/type", "Unknown rig constraint");
    }
    reports.append(report);
  }

public:
  explicit Solver(const O &model) : c(compileModel(model)) {}
  RigSolution run(O model, A constraints) {
    if (constraints.empty() || constraints.size() > 64)
      fail("COUNT", "/constraints", "Expected 1..64 rules");
    for (int i = 0; i < constraints.size(); i++)
      rule(constraints[i].toObject(), "/constraints/" + S::number(i));
    FK final(c.project);
    for (auto &g : goals) {
      auto r = reports[g.index].toObject();
      if (g.local.isNull()) {
        r["actual"] = xyz(final.end[g.bone]);
        float residual = (final.end[g.bone] - g.target).length();
        r["residual"] = residual;
        r["converged"] = residual < .001f;
      } else {
        auto v = g.target - final.start[g.bone];
        if (v.length() < 1e-6f) {
          r["angleErrorDeg"] = J::Null;
          r["converged"] = false;
        } else {
          auto a = final.rot[g.bone] * g.local;
          v.normalize();
          float angle = qRadiansToDegrees(
              std::atan2(Vec::crossProduct(a, v).length(), dot(a, v)));
          r["angleErrorDeg"] = angle;
          r["converged"] = angle < .01f;
        }
      }
      reports[g.index] = r;
    }
    A bones = model["bones"].toArray();
    for (int i = 0; i < bones.size(); i++) {
      O b = bones[i].toObject();
      auto &bone = c.project.bones[c.order.indexOf(b["id"].toString())];
      if (!bone.pose.isIdentity() || b.contains("pose"))
        b["pose"] = xyzw(bone.pose);
      bones[i] = b;
    }
    model["bones"] = bones;
    return {model, reports};
  }
};
} // namespace
RigSolution solveRig(const O &model, const A &constraints) {
  return Solver(model).run(model, constraints);
}
} // namespace bfs
