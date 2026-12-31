#include "elastic.h"
#include "gap.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace bfs::units {
namespace {
using V = std::array<double, 3>;
using Matrix = std::array<V, 3>;
using Nodes = std::array<V, 8>;

V cross(V a, V b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
double dot(V a, V b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double det(const Matrix &e) { return dot(e[0], cross(e[1], e[2])); }
V gradient(const Matrix &e, int i, double d) {
  V g = cross(e[(i + 1) % 3], e[(i + 2) % 3]);
  for (double &v : g)
    v /= d;
  return g;
}
A row(V v) {
  for (double x : v)
    if (!std::isfinite(x))
      throw O{{"message", "non-finite elastic response"}};
  return {v[0], v[1], v[2]};
}
A tensor(const Matrix &m) { return {row(m[0]), row(m[1]), row(m[2])}; }
struct Response {
  double J;
  Matrix F, strain, stress;
  double energy;
  Nodes forces;
};
struct Element {
  S id;
  const Cell &cell;
  O mat;
  int size, nq;
  Nodes rest{};
  Response state{};
  [[noreturn]] void fail(S why) const { throw O{{"id", id}, {"message", why}}; }
  // One constant-gradient sample for a tet, 2x2x2 Gauss integration for Q1
  // hexes.
  struct Sample {
    Nodes grad{};
    double volume = 0;
  };
  std::array<Sample, 8> samples{};
  std::array<double, 8> mass{};
  double maxGrad = 0, volume = 0;

  static const Cell &lookup(const Model &m, S key) {
    if (!m.cells.count(key))
      throw O{{"id", key}, {"message", "unknown cell"}};
    return m.cells.at(key);
  }
  Element(const Model &model, S key)
      : id(key), cell(lookup(model, key)),
        mat(cell.source.value("material").toObject()), size(cell.points.size()),
        nq(size == 4 ? 1 : 8) {
    if (cell.kind != Kind::SoftTet && cell.kind != Kind::SoftHex)
      fail("expected softTet or softHex");
    for (int i = 0; i < size; ++i)
      for (int j = 0; j < 3; ++j)
        rest[i][j] = model.points.at(cell.points[i])[j];
    if (!mat.contains("youngPa") || !mat.contains("poisson"))
      fail("expected youngPa and poisson in material");
    constexpr int signs[8][3] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1},
                                 {-1, 1, -1},  {-1, -1, 1}, {1, -1, 1},
                                 {1, 1, 1},    {-1, 1, 1}};
    for (int q = 0; q < nq; ++q) {
      Nodes natural{};
      std::array<double, 8> shape{};
      if (size == 4) {
        shape.fill(.25);
        natural[0] = {-1, -1, -1};
        for (int j = 0; j < 3; ++j)
          natural[j + 1][j] = 1;
      } else {
        for (int i = 0; i < 8; ++i) {
          V f{};
          for (int j = 0; j < 3; ++j)
            f[j] = 1 + signs[i][j] * signs[q][j] / std::sqrt(3.);
          shape[i] = f[0] * f[1] * f[2] / 8;
          for (int j = 0; j < 3; ++j)
            natural[i][j] = signs[i][j] * f[(j + 1) % 3] * f[(j + 2) % 3] / 8;
        }
      }
      Matrix jac{};
      for (int i = 1; i < size; ++i)
        for (int j = 0; j < 3; ++j)
          for (int k = 0; k < 3; ++k)
            jac[j][k] += natural[i][j] * (rest[i][k] - rest[0][k]);
      double d = det(jac);
      if (!(d > 0))
        fail("invalid reference Jacobian");
      auto &s = samples[q];
      s.volume = d / (size == 4 ? 6. : 1.);
      volume += s.volume;
      for (int i = 0; i < size; ++i) {
        for (int j = 0; j < 3; ++j) {
          V g = gradient(jac, j, d);
          for (int k = 0; k < 3; ++k)
            s.grad[i][k] += natural[i][j] * g[k];
        }
        maxGrad = std::max(maxGrad, dot(s.grad[i], s.grad[i]));
        mass[i] += shape[i] * s.volume;
      }
    }
    for (int i = 0; i < size; ++i)
      mass[i] *= cell.mass / volume;
  }
  double drag() const {
    return 4 * std::numbers::pi * mat["frequencyHz"].toDouble() *
           mat["dampingRatio"].toDouble();
  }
  double required(double dt) const {
    double nu = mat["poisson"].toDouble();
    double wave = std::sqrt(
        mat["youngPa"].toDouble() * (1 - nu) /
        ((1 + nu) * (1 - 2 * nu) * cell.source.value("density").toDouble()));
    return std::ceil(dt * 5000 * wave * std::sqrt(maxGrad));
  }
  Response evaluate(const Nodes &current) const {
    Response out{};
    for (int q = 0; q < nq; ++q) {
      const auto &s = samples[q];
      Matrix F{}, strain{}, stress{};
      for (int k = 1; k < size; ++k)
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j)
            F[i][j] += (current[k][i] - current[0][i]) * s.grad[k][j];
      double J = det(F);
      if (!(J > 0 && std::isfinite(J)))
        fail("collapsed or inverted integration point");
      // Compressible neo-Hookean law. Green strain uses F^T F, Cauchy stress F
      // F^T.
      double E = mat["youngPa"].toDouble(), nu = mat["poisson"].toDouble();
      double mu = E / (2 * (1 + nu)), lambda = 2 * mu * nu / (1 - 2 * nu),
             logJ = std::log(J);
      double trace = 0;
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          double C = 0;
          for (int k = 0; k < 3; ++k)
            C += F[k][i] * F[k][j];
          strain[i][j] = .5 * (C - (i == j));
          stress[i][j] = (mu * (dot(F[i], F[j]) - (i == j)) +
                          (i == j ? lambda * logJ : 0)) /
                         J;
        }
        trace += strain[i][i];
      }
      double energy =
          (mu * (trace - logJ) + .5 * lambda * logJ * logJ) * s.volume * 1e-9;
      if (!std::isfinite(energy))
        fail("non-finite strain energy");
      // First Piola stress P = J sigma F^-T acts on reference gradients.
      Matrix P{};
      for (int j = 0; j < 3; ++j) {
        V cof = cross(F[(j + 1) % 3], F[(j + 2) % 3]);
        for (int i = 0; i < 3; ++i)
          for (int k = 0; k < 3; ++k)
            P[i][k] += stress[i][j] * cof[k];
      }
      for (int k = 0; k < size; ++k)
        for (int i = 0; i < 3; ++i)
          out.forces[k][i] -= dot(P[i], s.grad[k]) * s.volume * 1e-6;
      double weight = s.volume / volume;
      out.J += J * weight;
      out.energy += energy;
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
          out.F[i][j] += F[i][j] * weight;
          out.strain[i][j] += strain[i][j] * weight;
          out.stress[i][j] += stress[i][j] * weight * J;
        }
    }
    for (auto &r : out.stress)
      for (double &x : r)
        x /= out.J;
    return out;
  };
};

} // namespace
O elasticResponse(const Model &model, const O &req) {
  S id = req.value("id").toString();
  auto fail = [&](S why) { throw O{{"id", id}, {"message", why}}; };
  bool dynamic = req.value("op") == "elasticFlight";
  QStringList allowed{"op", "id"};
  if (dynamic)
    allowed << "ids" << "dt" << "frames" << "forcesN" << "loadFrames"
            << "contactNPerMM" << "frictionMu" << "staticMu";
  else
    allowed << "points";
  for (auto key : req.keys())
    if (!allowed.contains(key))
      fail("unexpected " + key);
  if (dynamic) {
    const bool group = req.contains("ids");
    A ids = group ? req.value("ids").toArray() : A{req.value("id")};
    if (ids.isEmpty() || (group && req.contains("id")))
      fail("expected id or nonempty ids");
    const int count = req.value("frames").toInt(),
              loaded = req.value("loadFrames").toInt(-1);
    const double dt = req.value("dt").toDouble();
    if (!(dt >= 1e-6 && dt <= .1 && count >= 1 && count <= 1000 &&
          loaded >= 0 && loaded <= count))
      fail("invalid dt, frames or loadFrames");
    if (!req.value("forcesN").isObject())
      fail("expected forcesN");
    struct Node {
      V x{}, v{}, force{}, load{};
      double mass = 0, damping = 0;
      bool fixed = false;
    };
    std::map<S, Node> nodes;
    std::map<S, Element> elements;
    for (auto value : ids) {
      S key = value.toString();
      if (key.isEmpty() || !elements.try_emplace(key, model, key).second)
        fail("expected distinct material cell IDs");
    }
    double stepsNeeded = 1;
    for (auto &[key, e] : elements) {
      const Cell &c = e.cell;
      if (c.source.contains("under") &&
          !elements.count(c.source.value("under").toString()))
        e.fail("include supporting cell in ids");
      stepsNeeded = std::max(stepsNeeded, e.required(dt));
      for (int i = 0; i < e.size; ++i) {
        S p = c.points[i];
        auto &node = nodes[p];
        node.x = e.rest[i];
        node.mass += e.mass[i];
        node.damping += e.mass[i] * e.drag();
        for (auto field : {"bone", "secondBone"})
          if (c.source.contains(field))
            node.fixed |= model.cells.at(c.source.value(field).toString())
                              .points.contains(p);
      }
    }
    const double stiffness = req.value("contactNPerMM").toDouble(-1);
    const bool contact = req.contains("contactNPerMM");
    const double mu = req.value("frictionMu").toDouble(-1);
    if (req.contains("frictionMu") &&
        (!contact || !(mu >= 0 && std::isfinite(mu))))
      fail("expected nonnegative frictionMu with contactNPerMM");
    const bool stickEnabled = req.contains("staticMu");
    const double staticMu = req.value("staticMu").toDouble(-1);
    if (stickEnabled && !(mu >= 0 && staticMu >= mu && std::isfinite(staticMu)))
      fail("staticMu requires frictionMu and must be at least frictionMu");
    bool loading = loaded > 0;
    if (contact) {
      if (!group || elements.size() < 2 ||
          !(stiffness > 0 && std::isfinite(stiffness)))
        fail("contactNPerMM requires positive stiffness and at least two ids");
      // A node may be active against several neighbours in one substep.
      for (const auto &[key, node] : nodes)
        if (!node.fixed)
          stepsNeeded =
              std::max(stepsNeeded,
                       std::ceil(5 * dt *
                                 std::sqrt(2000 * stiffness *
                                           (elements.size() - 1) / node.mass)));
    }
    if (!(stepsNeeded * count <= 200000))
      fail("reduce dt or frame count");
    int steps = int(stepsNeeded);
    double h = dt / steps;
    O loads = req.value("forcesN").toObject(), masses;
    for (auto key : loads.keys()) {
      A f = loads.value(key).toArray();
      if (!nodes.count(key) || nodes.at(key).fixed || f.size() != 3)
        fail("expected force on a free node: " + key);
      for (int j = 0; j < 3; ++j) {
        double x = f[j].toDouble(NAN);
        if (!std::isfinite(x))
          fail("invalid force");
        nodes.at(key).load[j] = x;
      }
    }
    for (auto &[key, node] : nodes)
      masses[key] = node.mass;
    A contacts;
    double contactEnergy = 0, peakDepth = 0;
    auto collide = [&](const Element &a, const Element &b) {
      for (const auto &p : a.cell.points)
        if (b.cell.points.contains(p))
          return;
      auto hull = [&](const Element &e) {
        gap::Hull h;
        for (const auto &key : e.cell.points) {
          const auto &x = nodes.at(key).x;
          h.push_back({x[0], x[1], x[2]});
        }
        return h;
      };
      auto ha = hull(a), hb = hull(b);
      gap::Point normal{};
      double depth = -gap::distance(ha, hb, &normal);
      if (!(depth > 0))
        return;
      peakDepth = std::max(peakDepth, depth);
      V f{normal.x * depth * stiffness, normal.y * depth * stiffness,
          normal.z * depth * stiffness};
      contactEnergy += .0005 * stiffness * depth * depth;
      // Find the vertices supporting each side of the contact.
      auto supports = [&](const Element &e, const gap::Hull &h, double sign) {
        std::array<double, 8> projection{};
        double extreme = -INFINITY;
        for (int i = 0; i < e.size; ++i) {
          projection[i] = sign * normal.dot(h[i] - h.front());
          extreme = std::max(extreme, projection[i]);
        }
        std::vector<Node *> support;
        for (int i = 0; i < e.size; ++i)
          if (extreme - projection[i] <= 1e-7)
            support.push_back(&nodes.at(e.cell.points[i]));
        return support;
      };
      const auto left = supports(a, ha, 1), right = supports(b, hb, -1);
      V slip{}, friction{}, n{normal.x, normal.y, normal.z};
      double inverseMass = 0;
      V predicted{};
      // Use the same weights for contact velocity and force distribution.
      auto gather = [&](const auto &side, double sign) {
        double weight = 1. / side.size();
        for (auto node : side) {
          if (node->fixed)
            continue;
          const double effective =
              node->mass + (stickEnabled ? h * node->damping : 0);
          inverseMass += weight * weight / effective;
          for (int j = 0; j < 3; ++j) {
            slip[j] += sign * weight * node->v[j];
            if (stickEnabled) {
              double external = loading ? node->load[j] : 0;
              double trial =
                  (node->mass * node->v[j] + h * (node->force[j] + external)) /
                  effective;
              predicted[j] += sign * weight * trial;
            }
          }
        }
      };
      gather(left, -1);
      gather(right, 1);
      const double vn = dot(slip, n);
      for (int j = 0; j < 3; ++j)
        slip[j] -= vn * n[j];
      // Project the unconstrained end-of-step velocity onto the contact plane.
      // Without staticMu retain the original current-velocity sliding law.
      V trial = slip;
      if (stickEnabled) {
        double normalSpeed = dot(predicted, n);
        for (int j = 0; j < 3; ++j)
          trial[j] = predicted[j] - normalSpeed * n[j];
      }
      const double speed = std::sqrt(dot(trial, trial));
      const double required = inverseMass > 0 ? speed / (h * inverseMass) : 0;
      const bool sticking =
          stickEnabled && required <= staticMu * depth * stiffness;
      const double magnitude =
          sticking ? required
                   : std::min(std::max(0., mu) * depth * stiffness, required);
      if (speed > 0 && inverseMass > 0)
        for (int j = 0; j < 3; ++j) {
          friction[j] = -magnitude * (trial[j] / speed);
          f[j] += friction[j];
        }
      auto scatter = [&](const auto &side, double sign) {
        for (auto node : side)
          for (int j = 0; j < 3; ++j)
            node->force[j] += sign * f[j] / side.size();
      };
      scatter(left, -1);
      scatter(right, 1);
      contacts.append(
          O{{"a", a.id},
            {"b", b.id},
            {"depthMM", depth},
            {"normal", row(n)},
            {"slipMps", row(slip)},
            {"frictionState",
             sticking ? "stick" : (magnitude > 0 ? "slide" : "none")},
            {"trialSlipMps", row(trial)},
            {"frictionOnBN", row(friction)},
            {"frictionPowerW", -dot(friction, slip)},
            {"forceOnBN", row(f)},
            {"forceOnAN", row(V{-f[0], -f[1], -f[2]})}});
    };
    // Gather every cell at the same time, then scatter its force before
    // integration.
    auto assemble = [&]() {
      for (auto &[key, node] : nodes)
        node.force = {};
      for (auto &[key, e] : elements) {
        Nodes x{};
        for (int i = 0; i < e.size; ++i)
          x[i] = nodes.at(e.cell.points[i]).x;
        e.state = e.evaluate(x);
        for (int i = 0; i < e.size; ++i) {
          auto &force = nodes.at(e.cell.points[i]).force;
          for (int j = 0; j < 3; ++j)
            force[j] += e.state.forces[i][j];
        }
      }
      if (contact) {
        contacts = A{};
        contactEnergy = 0;
        for (auto a = elements.begin(); a != elements.end(); ++a)
          for (auto b = elements.begin(); b != a; ++b)
            collide(b->second, a->second);
      }
    };
    assemble();
    A frames;
    for (int n = 1; n <= count; ++n) {
      if (stickEnabled && loading && n > loaded) {
        loading = false;
        assemble();
      }
      for (int s = 0; s < steps; ++s) {
        for (auto &[key, node] : nodes) {
          if (node.fixed)
            continue;
          for (int j = 0; j < 3; ++j) {
            double f = node.force[j] + (n <= loaded ? node.load[j] : 0);
            node.v[j] = (node.mass * node.v[j] + h * f) /
                        (node.mass + h * node.damping);
            node.x[j] += 1000 * h * node.v[j];
          }
        }
        assemble();
      }
      O positions, speeds, reactions, ratios;
      double kinetic = 0, energy = 0;
      for (auto &[key, e] : elements) {
        energy += e.state.energy;
        ratios[key] = e.state.J;
      }
      for (auto &[key, node] : nodes) {
        positions[key] = row(node.x);
        speeds[key] = row(node.v);
        kinetic += .5 * node.mass * dot(node.v, node.v);
        if (node.fixed) {
          V reaction = node.force;
          for (auto &x : reaction)
            x = -x;
          reactions[key] = row(reaction);
        }
      }
      if (!std::isfinite(kinetic) || !std::isfinite(energy))
        fail("non-finite energy");
      O frame{{"timeS", n * dt},        {"loaded", n <= loaded},
              {"points", positions},    {"velocityMps", speeds},
              {"reactionN", reactions}, {"energyJ", energy},
              {"kineticJ", kinetic}};
      if (group)
        frame["volumeRatios"] = ratios;
      else
        frame["volumeRatio"] = ratios.value(id);
      if (contact) {
        frame["contacts"] = contacts;
        frame["contactEnergyJ"] = contactEnergy;
        frame["peakDepthMM"] = peakDepth;
        peakDepth = 0;
      }
      frames.append(frame);
    }
    O out{{"frames", frames}, {"substepsPerFrame", steps}};
    if (group) {
      out["ids"] = ids;
      out["nodeMassKg"] = masses;
    } else
      out["id"] = id;
    return out;
  }
  Element element(model, id);
  const auto &cell = element.cell;
  int size = element.size;
  Nodes current{};
  O points = req.value("points").toObject();
  for (int i = 0; i < size; ++i) {
    S key = cell.points[i];
    A p = points.value(key).toArray();
    if (p.size() != 3)
      fail("expected current coordinates for " + key);
    for (int j = 0; j < 3; ++j) {
      current[i][j] = p[j].toDouble(NAN);
      if (!std::isfinite(current[i][j]))
        fail("invalid coordinate for " + key);
    }
  }
  auto [J, F, strain, stress, energy, forces] = element.evaluate(current);
  O nodes;
  for (int k = 0; k < size; ++k)
    nodes[cell.points[k]] = row(forces[k]);
  return {{"id", id},
          {"volumeRatio", J},
          {"deformationGradient", tensor(F)},
          {"greenStrain", tensor(strain)},
          {"cauchyPa", tensor(stress)},
          {"energyJ", energy},
          {"internalForcesN", nodes}};
}
} // namespace bfs::units
