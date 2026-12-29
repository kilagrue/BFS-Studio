#include "units.h"
#include <QQuaternion>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <set>
namespace bfs::units {
namespace {
using D = std::array<double, 3>;
using Tensor = std::array<D, 3>;
struct Mass {
  D center{};
  Tensor I{};
};
double dot(D a, D b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
D cross(D a, D b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
D diff(D a, D b) {
  for (int i = 0; i < 3; i++)
    a[i] -= b[i];
  return a;
}
D vec(Vec v) { return {v.x(), v.y(), v.z()}; }
D product(const Tensor &I, D v) {
  return {dot(I[0], v), dot(I[1], v), dot(I[2], v)};
}
A row(D d) { return {d[0], d[1], d[2]}; }
A matrix(const Tensor &I) { return {row(I[0]), row(I[1]), row(I[2])}; }
// Integrate uniform tetrahedra in a translated frame to avoid cancellation.
// E[xx^T] = (sum(v v^T) + sum(v) sum(v)^T) / 20.
Mass integrate(const Model &m, const Cell &cell) {
  D origin = vec(m.points.at(cell.points.first())), mean{};
  Tensor second{};
  double volume = 0;
  auto local = [&](S id) { return diff(vec(m.points.at(id)), origin); };
  for (auto f : boundary(cell.points))
    for (int k = 2; k < f.size(); ++k) {
      D a = local(f[0]), b = local(f[k - 1]), c = local(f[k]), sum{};
      double v = dot(a, cross(b, c)) / 6;
      volume += v;
      for (int i = 0; i < 3; i++) {
        sum[i] = a[i] + b[i] + c[i];
        mean[i] += v * sum[i] / 4;
      }
      for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
          second[i][j] +=
              v * (a[i] * a[j] + b[i] * b[j] + c[i] * c[j] + sum[i] * sum[j]) /
              20;
    }
  Mass out;
  for (int i = 0; i < 3; i++) {
    mean[i] /= volume;
    out.center[i] = origin[i] + mean[i];
  }
  double trace = 0;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      second[i][j] = second[i][j] / volume - mean[i] * mean[j];
      if (i == j)
        trace += second[i][j];
    }
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      out.I[i][j] = cell.mass * 1e-6 * ((i == j ? trace : 0) - second[i][j]);
  return out;
}
} // namespace
O Model::massProperties(const Cell &cell) const {
  auto m = integrate(*this, cell);
  return {{"centerMM", row(m.center)}, {"tensorKgM2", matrix(m.I)}};
}
O Model::driveBall(const O &req, Motion &state) const {
  S id = req.value("joint").toString(), order = req.value("order").toString();
  auto fail = [&](S why) { throw O{{"id", id}, {"message", why}}; };
  QStringList fields = {"op", "revision",    "joint",    "order",
                        "dt", "gravityMps2", "torqueNm", "dampingNmsPerRad"};
  for (auto key : req.keys())
    if (!fields.contains(key))
      fail("unexpected " + key);
  if (!cells.count(id) || cells.at(id).kind != Kind::Ball ||
      (order != "AB" && order != "BA"))
    fail("expected ball and explicit AB or BA");
  double dt = req.value("dt").toDouble(-1),
         drag = req.value("dampingNmsPerRad").toDouble(-1);
  if (!(dt >= .0001 && dt <= .1 && drag >= 0 && drag <= 1e5))
    fail("invalid dt or damping");
  auto array = [&](J j, int n) {
    auto a = j.toArray();
    if (a.size() != n)
      fail("wrong vector dimension");
    for (auto x : a)
      if (!(std::abs(x.toDouble(NAN)) <= 1e6))
        fail("invalid component");
    return a;
  };
  auto vector = [&](J j) {
    auto a = array(j, 3);
    return Vec(a[0].toDouble(), a[1].toDouble(), a[2].toDouble());
  };
  auto torque = array(req.value("torqueNm"), 2);
  Vec gravity = vector(req.value("gravityMps2"));
  auto &ball = cells.at(id);
  Vec axes[] = {vector(ball.source.value("rotationA")).normalized(),
                vector(ball.source.value("rotationB")).normalized()};
  D pivot = vec(points.at(ball.points.first())), moment{};
  O rig = source.value("rig").toObject();
  std::set<S> moving;
  for (auto name : rig.keys())
    if (rig.value(name).toObject().value("joint") == id)
      moving.insert(name);
  if (moving.empty())
    fail("unbound ball");
  // Descendants are locked at bind pose. Include every rigid solid once.
  std::map<S, QStringList> children;
  for (auto name : rig.keys())
    children[rig.value(name).toObject().value("parent").toString()] << name;
  QStringList queue{*moving.begin()};
  Tensor I{};
  double mass = 0;
  for (int k = 0; k < queue.size(); ++k) {
    S name = queue.at(k);
    queue.append(children[name]);
    auto &c = cells.at(name);
    if (c.kind == Kind::Link)
      continue;
    auto m = integrate(*this, c);
    D r = diff(m.center, pivot);
    mass += c.mass;
    for (int i = 0; i < 3; i++) {
      moment[i] += c.mass * r[i] * .001;
      for (int j = 0; j < 3; j++)
        I[i][j] += m.I[i][j] +
                   c.mass * 1e-6 * ((i == j ? dot(r, r) : 0) - r[i] * r[j]);
    }
  }
  if (!(mass > 0))
    fail("no rigid mass on moving branch");
  O old = state.controls.value(id).toObject();
  if (state.time > 0 &&
      (state.driven != "driveBall" || old.value("order") != order ||
       !state.rates.count("A")))
    fail("resetMotion before changing drive");
  Motion trial = state;
  double angle[] = {old.value("degA").toDouble(), old.value("degB").toDouble()};
  double w[] = {trial.rates["A"], trial.rates["B"]};
  int inner = order == "AB" ? 0 : 1, outer = 1 - inner;
  double M[2][2], bias[2], load[2], potential;
  auto update = [&]() {
    QQuaternion q[] = {QQuaternion::fromAxisAndAngle(axes[0], angle[0]),
                       QQuaternion::fromAxisAndAngle(axes[1], angle[1])};
    auto orientation = q[outer] * q[inner];
    D u[] = {vec(axes[0]), vec(axes[1])};
    u[outer] = vec(q[inner].conjugated().rotatedVector(axes[outer]));
    D omega{}, alpha = cross(u[outer], u[inner]);
    for (int i = 0; i < 3; i++) {
      omega[i] = w[0] * u[0][i] + w[1] * u[1][i];
      alpha[i] *= w[0] * w[1];
    }
    D g = vec(orientation.conjugated().rotatedVector(gravity));
    potential = -dot(moment, g);
    D gyro = cross(omega, product(I, omega));
    for (int i = 0; i < 2; i++) {
      load[i] = dot(u[i], cross(moment, g));
      bias[i] = dot(u[i], gyro) + dot(u[i], product(I, alpha));
      for (int j = 0; j < 2; j++)
        M[i][j] = dot(u[i], product(I, u[j]));
    }
    if (!(M[0][0] * M[1][1] - M[0][1] * M[1][0] > 1e-10 * M[0][0] * M[1][1]))
      fail("ill-conditioned inertia");
  };
  int count = std::ceil(dt * 480), steps = 0, hits = 0, bones = 0;
  double h = dt / count, peak = 0;
  O result;
  for (int k = 0; k < count; k++) {
    update();
    double rhs[2];
    for (int i = 0; i < 2; i++)
      rhs[i] = M[i][0] * w[0] + M[i][1] * w[1] +
               h * (torque[i].toDouble() + load[i] - bias[i]);
    double a = M[0][0] + h * drag, b = M[1][1] + h * drag,
           det = a * b - M[0][1] * M[1][0];
    w[0] = (b * rhs[0] - M[0][1] * rhs[1]) / det;
    w[1] = (a * rhs[1] - M[1][0] * rhs[0]) / det;
    for (int i = 0; i < 2; i++) {
      double delta = w[i] * h * 180 / std::numbers::pi;
      if (!(std::abs(delta) <= 5))
        fail("reduce dt or torque");
      angle[i] += delta;
    }
    O controls{
        {id, O{{"degA", angle[0]}, {"degB", angle[1]}, {"order", order}}}};
    result = step(trial, O{{"controls", controls}, {"dt", h}});
    steps += result["substeps"].toInt();
    hits += result["contactSteps"].toInt();
    bones += result["boneContactSteps"].toInt();
    peak = std::max(peak, result["peakResidualMM"].toDouble());
  }
  update();
  double energy = 0;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++)
      energy += .5 * w[i] * M[i][j] * w[j];
  result["ball"] = O{{"controls", trial.controls},
                     {"massKg", mass},
                     {"pivotTensorKgM2", matrix(I)},
                     {"speedRadS", A{w[0], w[1]}},
                     {"gravityNm", A{load[0], load[1]}},
                     {"biasNm", A{bias[0], bias[1]}},
                     {"kineticJ", energy},
                     {"gravityPotentialJ", potential},
                     {"jointSteps", count}};
  result["substeps"] = steps;
  result["contactSteps"] = hits;
  result["boneContactSteps"] = bones;
  result["peakResidualMM"] = peak;
  trial.driven = "driveBall";
  trial.rates = {{"A", w[0]}, {"B", w[1]}};
  state = std::move(trial);
  return result;
}
} // namespace bfs::units
