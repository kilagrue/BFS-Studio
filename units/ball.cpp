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
D scaled(D x, double k) {
  for (double &v : x)
    v *= k;
  return x;
}
D plus(D x, D y) {
  for (int i = 0; i < 3; ++i)
    x[i] += y[i];
  return x;
}
// All vectors in this projection are expressed in the current body frame.
D projectBall(const Tensor &I, const D u[2], D omega, D transport, D gravityTorque,
              double M[2][2], double load[2], double bias[2]) {
  D gyro = cross(omega, product(I, omega));
  for (int i = 0; i < 2; i++) {
    load[i] = dot(u[i], gravityTorque);
    bias[i] = dot(u[i], gyro) + dot(u[i], product(I, transport));
    for (int j = 0; j < 2; j++)
      M[i][j] = dot(u[i], product(I, u[j]));
  }
  return gyro;
}

A ballFrames(const Model &model, const Cell &body, Tensor I, D pivot, D r,
             const D axes[2], double a, double b, D gravity, const O &req) {
  auto fail = [](S why) { throw O{{"message", why}}; };
  const S order = req.value("order").toString();
  if (order != "AB" && order != "BA")
    fail("ball requires explicit order AB or BA");
  const int inner = order == "AB" ? 0 : 1, outer = 1-inner;
  const int count = req.value("frames").toInt();
  const double dt = req.value("dt").toDouble();
  if (!(dt >= 1e-6 && dt <= 1 && count >= 1 && count <= 1000))
    fail("expected dt in [1e-6,1] and 1..1000 frames");
  for (int i=0; i<3; ++i)
    for (int j=0; j<3; ++j)
      I[i][j] += body.mass*((i==j ? dot(r,r) : 0)-r[i]*r[j]);
  double q[2]{}, speed[2]{a,b}, acc[2]{};
  auto turn = [&](D x, int i, double sign) {
    D c = cross(axes[i],x);
    return plus(x,plus(scaled(c,sign*std::sin(q[i])),
                       scaled(cross(axes[i],c),1-std::cos(q[i]))));
  };
  auto world = [&](D x) { return turn(turn(x,inner,1),outer,1); };
  D omega{}, alpha{}, couple{};
  auto evaluate = [&]() {
    D u[2]{axes[0],axes[1]};
    u[outer] = turn(axes[outer],inner,-1);
    omega = plus(scaled(u[0],speed[0]),scaled(u[1],speed[1]));
    D transport = scaled(cross(u[outer],u[inner]),speed[0]*speed[1]);
    D g = turn(turn(gravity,outer,-1),inner,-1);
    D torque = scaled(cross(r,g),body.mass);
    double M[2][2], load[2], bias[2];
    D gyro = projectBall(I,u,omega,transport,torque,M,load,bias);
    double det = M[0][0]*M[1][1]-M[0][1]*M[1][0];
    if (!(det > 1e-10*M[0][0]*M[1][1]))
      fail("ill-conditioned ball inertia");
    for (int i=0; i<2; ++i) {
      int j = 1-i;
      acc[i] = (M[j][j]*(load[i]-bias[i])-M[i][j]*(load[j]-bias[j]))/det;
      if (!std::isfinite(acc[i]))
        fail("non-finite ball acceleration");
    }
    alpha = plus(transport,plus(scaled(u[0],acc[0]),scaled(u[1],acc[1])));
    couple = diff(plus(product(I,alpha),gyro),torque);
  };
  const int steps = int(std::ceil(dt*480));
  const double h = dt/steps;
  A frames;
  for (int n=1; n<=count; ++n) {
    for (int k=0; k<steps; ++k) {
      evaluate();
      for (int i=0; i<2; ++i) {
        speed[i] += h*acc[i];
        if (!(std::abs(h*speed[i]) <= .25))
          fail("angular step too large, reduce dt");
        q[i] += h*speed[i];
      }
    }
    evaluate();
    D v = cross(omega,r);
    D force = scaled(diff(world(plus(cross(alpha,r),cross(omega,v))),gravity),body.mass);
    O vertices;
    for (auto key : body.points)
      vertices[key] = row(plus(pivot,world(diff(vec(model.points.at(key)),pivot))));
    frames.append(O{{"timeS",n*dt},{"pivotMM",row(pivot)},{"points",vertices},
      {"centerMM",row(plus(pivot,scaled(world(r),1000)))},
      {"angleRad",A{q[0],q[1]}},{"speedRadS",A{speed[0],speed[1]}},
      {"velocityMps",row(world(v))},{"omegaRadS",row(world(omega))},
      {"reactionN",row(force)},{"reactionCoupleNm",row(world(couple))}});
  }
  return frames;
}

// Single generalized coordinate: metres along the rail or radians about the pin.
A jointFrames(const Model &model, const Cell &body, const Tensor &I, D pivot,
              D r, D axis, bool slide, double inertia, double rate, D gravity,
              double dt, int count) {
  auto fail = [](S why) { throw O{{"message", why}}; };
  if (!(dt >= 1e-6 && dt <= 1 && count >= 1 && count <= 1000))
    fail("expected dt in [1e-6,1] and 1..1000 frames");
  auto rotate = [&](D x, double q) {
    if (slide)
      return x;
    D c = cross(axis,x);
    return plus(x,plus(scaled(c,std::sin(q)),scaled(cross(axis,c),1-std::cos(q))));
  };
  auto acceleration = [&](double q) {
    if (slide)
      return dot(axis,gravity);
    return body.mass * dot(axis,cross(rotate(r,q),gravity)) / inertia;
  };
  auto checked = [&](D x) {
    for (double value : x)
      if (!std::isfinite(value))
        fail("non-finite joint trajectory");
    return row(x);
  };
  const int steps = int(std::ceil(dt*240));
  const double h = dt/steps;
  double q = 0;
  A frames;
  for (int n = 1; n <= count; ++n) {
    // Velocity Verlet for the position-dependent gravity load.
    for (int s = 0; s < steps; ++s) {
      rate += .5*h*acceleration(q);
      if (!slide && std::abs(h*rate) > .25)
        fail("angular step too large, reduce dt");
      q += h*rate;
      rate += .5*h*acceleration(q);
    }
    const D at = slide ? plus(pivot,scaled(axis,1000*q)) : pivot;
    const D radius = rotate(r,q);
    const D omega = slide ? D{} : scaled(axis,rate);
    const D velocity = slide ? scaled(axis,rate) : cross(omega,radius);
    const D alpha = scaled(axis,acceleration(q));
    const D acc = slide ? alpha : plus(cross(alpha,radius),cross(omega,velocity));
    const D force = scaled(diff(acc,gravity),body.mass);
    // World derivative of COM angular momentum, then shift to the support.
    D torque = cross(radius,force);
    if (!slide) {
      const D ia = rotate(product(I,axis),q);
      torque = plus(torque,plus(scaled(ia,acceleration(q)),
                                cross(omega,scaled(ia,rate))));
    }
    O vertices;
    for (auto key : body.points) {
      D offset = diff(vec(model.points.at(key)),pivot);
      vertices[key] = checked(plus(at,rotate(offset,q)));
    }
    O frame{{"timeS",n*dt},{"pivotMM",checked(at)},
            {"centerMM",checked(plus(at,scaled(radius,1000)))},
            {"velocityMps",checked(velocity)},{"omegaRadS",checked(omega)},
            {"reactionN",checked(force)},{"reactionCoupleNm",checked(torque)},
            {"points",vertices}};
    frame[slide ? "travelMM" : "angleRad"] = slide ? 1000*q : q;
    frames.append(frame);
  }
  return frames;
}
} // namespace
O Model::massProperties(const Cell &cell) const {
  auto m = integrate(*this, cell);
  return {{"centerMM", row(m.center)}, {"tensorKgM2", matrix(m.I)}};
}
O Model::rigidImpulse(const O &req) const {
  const S id = req.value("id").toString();
  auto fail = [&](S why) { throw O{{"id", id}, {"message", why}}; };
  QStringList keys = {"op", "id", "pointMM", "impulseNs"};
  const bool flight = req.value("op").toString() == "rigidFlight";
  const bool constrained = req.value("op").toString() == "jointFlight";
  if (constrained)
    keys << "order";
  if (flight || constrained)
    keys << "dt" << "frames" << "gravityMps2";
  for (auto key : req.keys())
    if (!keys.contains(key))
      fail("unexpected " + key);
  auto vector = [&](S key) {
    const A a = req.value(key).toArray();
    D v{};
    if (a.size() != 3)
      fail("expected three components for " + key);
    for (int i = 0; i < 3; ++i) {
      if (!a[i].isDouble() || !std::isfinite(a[i].toDouble()))
        fail("expected finite number in " + key);
      v[i] = a[i].toDouble();
    }
    return v;
  };
  if (!cells.count(id) || (cells.at(id).kind != Kind::RigidTet &&
                           cells.at(id).kind != Kind::RigidHex))
    fail("expected a rigid volume");
  const Cell &body = cells.at(id);
  const Mass m = integrate(*this, body);
  const D impulse = vector("impulseNs");
  D arm = diff(vector("pointMM"), m.center);
  for (double &x : arm)
    x *= .001;
  const D moment = cross(arm, impulse);
  // Reciprocal basis of the symmetric inertia tensor, in model axes.
  const Tensor &I = m.I;
  const double det = dot(I[0], cross(I[1], I[2]));
  if (!(body.mass > 0 && det > 1e-12 * I[0][0] * I[1][1] * I[2][2]))
    fail("singular inertia tensor");
  if (constrained || req.value("op").toString() == "jointImpulse") {
    const O rig = source.value("rig").toObject();
    const S joint = rig.value(id).toObject().value("joint").toString();
    if (!cells.count(joint))
      fail("expected body with a bound joint");
    const Cell &j = cells.at(joint);
    const D pivot = vec(points.at(j.points.first()));
    D r = diff(m.center, pivot);
    for (double &x : r)
      x *= .001;
    auto axis = [&](S key) {
      const A a = j.source.value(key).toArray();
      D u{a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble()};
      const double length = std::sqrt(dot(u,u));
      if (!(length > 0 && std::isfinite(length)))
        fail("invalid joint axis");
      for (double &x : u)
        x /= length;
      return u;
    };
    // Each allowed motion has a COM velocity and an angular velocity.
    // Project the external impulse onto these modes using the mass metric.
    const bool ball = j.kind == Kind::Ball;
    D v[2]{}, w[2]{};
    if (j.kind == Kind::Slider)
      v[0] = axis("axis");
    else {
      w[0] = axis(ball ? "rotationA" : "rotation");
      v[0] = cross(w[0], r);
      if (ball) {
        w[1] = axis("rotationB");
        v[1] = cross(w[1], r);
      }
    }
    auto mass = [&](int a, int b) {
      return body.mass * dot(v[a],v[b]) + dot(w[a], product(I,w[b]));
    };
    auto load = [&](int a) {
      return dot(v[a],impulse) + dot(w[a],moment);
    };
    const double aa = mass(0,0), ab = mass(0,1), bb = ball ? mass(1,1) : 1;
    const double determinant = aa*bb - ab*ab;
    if (!(determinant > 1e-12*aa*bb))
      fail("singular joint modes");
    const double a = (bb*load(0)-ab*load(1))/determinant;
    const double b = (aa*load(1)-ab*load(0))/determinant;
    D velocity{}, spin{}, momentum{};
    for (int i = 0; i < 3; ++i) {
      velocity[i] = a*v[0][i] + b*v[1][i];
      spin[i] = a*w[0][i] + b*w[1][i];
      momentum[i] = body.mass*velocity[i];
    }
    const D reaction = diff(momentum, impulse);
    // Shift the reaction moment from the COM to the joint point.
    const D couple = diff(diff(product(I,spin),moment), cross(reaction,r));
    const double energy = .5*(dot(momentum,velocity)+dot(spin,product(I,spin)));
    for (double x : couple)
      if (!std::isfinite(x) || !std::isfinite(energy))
        fail("non-finite constrained response");
    O response{{"joint", joint}, {"pivotMM", row(pivot)},
            {"deltaVelocityMps", row(velocity)}, {"deltaOmegaRadS", row(spin)},
            {"reactionNs", row(reaction)}, {"reactionCoupleNms", row(couple)},
            {"kineticFromRestJ", energy}};
    if (constrained) {
      if (!ball && req.contains("order"))
        fail("order requires a ball");
      const bool slide = j.kind == Kind::Slider;
      D gravity = req.contains("gravityMps2") ? vector("gravityMps2") : D{};
      if (ball) {
        response["order"] = req.value("order");
        response["frames"] = ballFrames(*this,body,I,pivot,r,w,a,b,gravity,req);
        return response;
      }
      response["frames"] = jointFrames(*this, body, I, pivot, r,
          slide ? v[0] : w[0], slide, aa, a, gravity,
          req.value("dt").toDouble(), req.value("frames").toInt());
    }
    return response;
  }
  D linear{}, angular{};
  for (int i = 0; i < 3; ++i) {
    linear[i] = impulse[i] / body.mass;
    angular[i] = dot(moment, cross(I[(i+1)%3], I[(i+2)%3])) / det;
    if (!std::isfinite(linear[i]) || !std::isfinite(angular[i]))
      fail("non-finite impulse response");
  }
  const double energy = .5 * (dot(impulse, linear) + dot(moment, angular));
  if (!std::isfinite(energy))
    fail("non-finite kinetic energy");
  if (flight) {
    const double dt = req.value("dt").toDouble();
    const int count = req.value("frames").toInt();
    if (!(dt >= 1e-6 && dt <= 1 && count >= 1 && count <= 1000))
      fail("expected dt in [1e-6,1] and 1..1000 frames");
    const D gravity = req.contains("gravityMps2") ? vector("gravityMps2") : D{};
    // Columns map body axes to world axes. World angular momentum is constant.
    Tensor axes = {{{1,0,0},{0,1,0},{0,0,1}}};
    auto omega = [&](const Tensor &basis) {
      D local = product(basis, moment), world{};
      for (int i = 0; i < 3; ++i) {
        double rate = dot(local, cross(I[(i+1)%3], I[(i+2)%3])) / det;
        for (int j = 0; j < 3; ++j)
          world[j] += basis[i][j] * rate;
      }
      return world;
    };
    auto rotate = [&](D w, double h) {
      Tensor next = axes;
      const double speed = std::sqrt(dot(w,w));
      if (!std::isfinite(speed) || speed*h > .25)
        fail("angular step too large, reduce dt");
      if (speed == 0)
        return next;
      for (auto &v : w)
        v /= speed;
      const double angle = speed*h;
      for (auto &v : next) {
        D first = cross(w,v), second = cross(w,first);
        for (int j = 0; j < 3; ++j)
          v[j] += std::sin(angle)*first[j] + (1-std::cos(angle))*second[j];
      }
      return next;
    };
    A frames;
    const int steps = int(std::ceil(dt * 240));
    const double h = dt / steps;
    for (int n = 1; n <= count; ++n) {
      for (int s = 0; s < steps; ++s) {
        const Tensor mid = rotate(omega(axes), h*.5);
        axes = rotate(omega(mid), h);
      }
      const double t = n*dt;
      D center{}, velocity{};
      for (int j = 0; j < 3; ++j) {
        velocity[j] = linear[j] + t*gravity[j];
        center[j] = m.center[j] + 1000*t*(linear[j] + .5*t*gravity[j]);
        if (!std::isfinite(center[j]) || !std::isfinite(velocity[j]))
          fail("non-finite trajectory");
      }
      O vertices;
      for (auto key : body.points) {
        D offset = diff(vec(points.at(key)), m.center), p = center;
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j)
            p[j] += offset[i]*axes[i][j];
        vertices[key] = row(p);
      }
      frames.append(O{{"timeS", t}, {"centerMM", row(center)},
                      {"velocityMps", row(velocity)}, {"omegaRadS", row(omega(axes))},
                      {"axes", matrix(axes)}, {"points", vertices}});
    }
    return {{"id", id}, {"frames", frames}};
  }
  return {{"centerMM", row(m.center)}, {"massKg", body.mass},
          {"deltaVelocityMps", row(linear)}, {"deltaOmegaRadS", row(angular)},
          {"angularImpulseNms", row(moment)}, {"kineticFromRestJ", energy}};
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
    projectBall(I,u,omega,alpha,cross(moment,g),M,load,bias);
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
