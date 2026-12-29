#include "units.h"
#include <QMatrix4x4>
#include <QQuaternion>
#include <algorithm>
#include <cmath>
#include <set>
namespace bfs::units {
namespace {
struct Frame {
  QQuaternion q;
  Vec t;
  Vec map(Vec v) const { return q.rotatedVector(v) + t; }
};
[[noreturn]] void reject(S id, S field, S reason) {
  throw O{{"id", id}, {"field", field}, {"message", reason}};
}
bool body(Kind k) {
  return k == Kind::Link || k == Kind::RigidHex || k == Kind::RigidTet;
}
Vec axis(const Cell &c, S key, S joint) {
  auto a = c.source[key].toArray();
  Vec v(float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble()));
  if (v.length() < 1e-6)
    reject(joint, key, "zero rotation or slide axis");
  return v.normalized();
}
A xyz(Vec v) { return {v.x(), v.y(), v.z()}; }
double drive(const O &ctl, S key, S joint) {
  double v = ctl.value(key).toDouble(NAN);
  if (!std::isfinite(v) || std::abs(v) > 1e6)
    reject(joint, key, "expected finite drive within +/-1e6");
  return v;
}
} // namespace
O Model::pose(const O &controls) const {
  const O rig = source.value("rig").toObject();
  std::map<S, QStringList> children;
  std::set<S> joints;
  QStringList queue;
  for (const auto &[id, c] : cells) {
    if (!body(c.kind))
      continue;
    if (!rig.contains(id))
      queue << id;
  }
  for (auto id : rig.keys()) {
    if (!cells.count(id) || !body(cells.at(id).kind))
      reject(id, "rig", "expected rigid cell or link");
    const O edge = rig[id].toObject();
    if (edge.size() != 2 || !edge.contains("parent") || !edge.contains("joint"))
      reject(id, "rig", "expected parent and joint");
    auto parent = edge["parent"].toString(), joint = edge["joint"].toString();
    if (edge["parent"].isNull())
      queue << id;
    else {
      if (!cells.count(parent) || !body(cells.at(parent).kind))
        reject(id, "parent", "unknown parent body");
      children[parent] << id;
    }
    if (edge["joint"].isNull())
      continue;
    if (!cells.count(joint))
      reject(id, "joint", "unknown joint");
    const auto &j = cells.at(joint);
    if (j.kind != Kind::Hinge && j.kind != Kind::Slider && j.kind != Kind::Ball)
      reject(id, "joint", "expected kinematic pair");
    if (!joints.insert(joint).second)
      reject(id, "joint", "joint already drives another body");
    const auto pivot = j.points.first();
    if (!cells.at(id).points.contains(pivot))
      reject(id, "points", "child must include joint point");
    if (j.kind != Kind::Slider && !parent.isEmpty() &&
        !cells.at(parent).points.contains(pivot))
      reject(id, "parent", "fixed pivot must belong to parent");
  }
  for (auto id : controls.keys()) {
    if (!joints.count(id) || !controls[id].isObject())
      reject(id, "controls", "expected bound joint and drive object");
  }
  std::map<S, Frame> frames;
  std::map<S, Vec> world;
  O transforms, positions;
  double worst = 0, total = 0;
  for (qsizetype idx = 0; idx < queue.size(); ++idx) {
    S id = queue.at(idx);
    auto edge = rig[id].toObject();
    S parent = edge["parent"].toString(), key = edge["joint"].toString();
    Frame f = parent.isEmpty() ? Frame{} : frames.at(parent);
    if (!key.isEmpty()) {
      const Cell &j = cells.at(key);
      Vec p = points.at(j.points.first());
      auto ctl = controls[key].toObject();
      bool driven = controls.contains(key);
      if (j.kind == Kind::Slider) {
        if (driven) {
          if (ctl.size() != 1)
            reject(key, "controls", "expected mm");
          f.t += f.q.rotatedVector(axis(j, "axis", key) *
                                   float(drive(ctl, "mm", key)));
        }
      } else {
        QQuaternion local;
        if (j.kind == Kind::Hinge) {
          Vec n = axis(j, "rotation", key);
          if (driven) {
            if (ctl.size() != 1)
              reject(key, "controls", "expected deg");
            local = QQuaternion::fromAxisAndAngle(n, drive(ctl, "deg", key));
          }
        } else {
          Vec a = axis(j, "rotationA", key), b = axis(j, "rotationB", key);
          if (Vec::crossProduct(a, b).length() < 1e-6)
            reject(key, "rotationB", "axes must be independent");
          if (driven) {
            S order = ctl["order"].toString();
            if (ctl.size() != 3 || (order != "AB" && order != "BA"))
              reject(key, "order", "explicit AB or BA required");
            auto qa = QQuaternion::fromAxisAndAngle(a, drive(ctl, "degA", key));
            auto qb = QQuaternion::fromAxisAndAngle(b, drive(ctl, "degB", key));
            local = order == "AB" ? qb * qa : qa * qb;
          }
        }
        Vec center = f.map(p);
        f.q = (f.q * local).normalized();
        f.t = center - f.q.rotatedVector(p);
      }
    }
    frames[id] = f;
    const Cell &cell = cells.at(id);
    for (auto pid : cell.points) {
      Vec v = f.map(points.at(pid));
      auto [it, inserted] = world.emplace(pid, v);
      if (!inserted && (it->second - v).length() > 1e-4f)
        reject(id, pid, "inconsistent shared point constraint");
      positions[pid] = xyz(it->second);
    }
    double error = 0;
    for (auto i : cell.points)
      for (auto j : cell.points) {
        double original = (points.at(i) - points.at(j)).length();
        error = std::max(
            error, std::abs((world.at(i) - world.at(j)).length() - original));
      }
    worst = std::max(worst, error);
    total += cell.mass;
    QMatrix4x4 matrix;
    matrix.translate(f.t);
    matrix.rotate(f.q);
    A rows;
    for (int i = 0; i < 4; ++i)
      rows.append(A{matrix(i, 0), matrix(i, 1), matrix(i, 2), matrix(i, 3)});
    transforms[id] = O{{"matrix", rows},
                       {"translation", xyz(f.t)},
                       {"xyzw", A{f.q.x(), f.q.y(), f.q.z(), f.q.scalar()}},
                       {"maxErrorMM", error}};
    queue.append(children[id]);
  }
  for (auto id : rig.keys())
    if (!frames.count(id))
      reject(id, "parent", "cycle in kinematic hierarchy");
  return {{"points", positions},
          {"frames", transforms},
          {"maxErrorMM", worst},
          {"rigidMassKg", total}};
}
} // namespace bfs::units
