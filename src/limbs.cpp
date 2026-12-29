#include "limbs.h"
#include <algorithm>
#include <cmath>
#include <numbers>
namespace bfs {
namespace {
const QStringList fingers = {"thumb", "index", "middle", "ring", "little"};
const QStringList sides = {"L", "R"};
// Sweep a tapered cross section along each three-link chain. Shared rings
// bisect the bend at the knuckles, so adjacent links leave no gap.
void digit(Surface &m, const std::array<Vec, 4> &p, Vec lateral, float radius,
           int bone) {
  int start = m.points.size();
  QColor color = m.colors[bone];
  Vec rgb(color.red(), color.green(), color.blue());
  constexpr int sides = 14;
  int rings = 0;
  auto ring = [&](Vec center, Vec axis, float r) {
    Vec up = Vec::crossProduct(axis, lateral).normalized();
    Vec across = Vec::crossProduct(up, axis).normalized();
    for (int j = 0; j < sides; j++) {
      float a = j * 2 * std::numbers::pi_v<float> / sides;
      m.points.push_back(
          center + r * radius * (across * std::cos(a) + up * std::sin(a)));
      m.vertexColors.push_back(rgb);
      if (rings) {
        int i = start + (rings - 1) * sides + j,
            k = start + (rings - 1) * sides + (j + 1) % sides;
        m.faces.push_back({i, k, k + sides, bone, false});
        m.faces.push_back({i, k + sides, i + sides, bone, false});
      }
    }
    rings++;
  };
  for (int j = 0; j < 3; j++) {
    Vec dir = (p[j + 1] - p[j]).normalized();
    Vec axis = j ? (dir + (p[j] - p[j - 1]).normalized()).normalized() : dir;
    ring(p[j], axis, 1.06f - .09f * j);
    ring((p[j] + p[j + 1]) * .5f, dir, .95f - .08f * j);
  }
  Vec end = (p[3] - p[2]).normalized();
  ring(p[3] - .4f * radius * end, end, .65f);
  ring(p[3] - .12f * radius * end, end, .4f);
  int tip = m.points.size(), last = tip - sides;
  m.points.push_back(p[3]);
  m.vertexColors.push_back(rgb);
  m.points.push_back(p[0]);
  m.vertexColors.push_back(rgb);
  for (int j = 0; j < sides; j++) {
    int k = (j + 1) % sides;
    m.faces.push_back({last + j, last + k, tip, bone, false});
    m.faces.push_back({start + k, start + j, tip + 1, bone, false});
  }
}
} // namespace
QStringList handChannels() {
  QStringList names;
  for (auto side : sides) {
    names << "grip" + side << "spread" + side;
    for (auto finger : fingers)
      names << finger + side;
  }
  return names;
}
void validateHands(J value, const QStringList &order) {
  if (!value.isObject())
    fail("HANDS", "/model/hands", "Expected an object");
  for (auto side : sides)
    if (!order.contains("hand_" + side))
      fail("HANDS", "/model/hands", "Expected both hand bones");
  auto o = value.toObject();
  fields(o, "/model/hands", handChannels(), false);
  for (auto k : o.keys())
    number(o[k], "/model/hands/" + k, 0, 100);
}
O handRig(const Compiled &c, const Body &body, Surface *mesh) {
  O result;
  auto args = c.project.hands.toObject();
  for (auto side : sides) {
    int b = c.order.indexOf("hand_" + side);
    float sign = side == "L" ? 1 : -1;
    auto rot = body.rotations[b];
    float length = (body.tips[b] - body.anchors[b]).length();
    auto world = [&](Vec p) { return body.anchors[b] + rot * (p * length); };
    if (mesh) {
      std::vector<bool> used(mesh->points.size());
      for (auto f : mesh->faces)
        if (f.bone == b)
          for (int i : {f.a, f.b, f.c})
            if (!used[i]) {
              used[i] = true;
              Vec p = rot.conjugated() * (mesh->points[i] - body.anchors[b]) /
                      length;
              float t = std::clamp(p.x() * 4.f, 0.f, 1.f);
              p[0] *= 1 - .30f * t;
              p[1] *= 1 + t * (.10f + .32f * std::max(0.f, p.x() - .35f));
              p[2] *= 1 - .51f * t;
              mesh->points[i] = world(p);
            }
    }
    int grip = args.value("grip" + side).toInt();
    float spread = args.value("spread" + side).toInt(25) * .01f;
    O joints;
    for (int i = 0; i < 5; i++) {
      float curl = args.value(fingers[i] + side).toInt(grip) * .01f;
      constexpr float lengths[] = {.59f, .66f, .72f, .665f, .52f};
      constexpr float roots[] = {.23f, .53f, .568f, .55f, .495f};
      float y = i == 0 ? .193f : (2.5f - i) * .148f;
      Vec local(roots[i], sign * y, i == 0 ? .011f : 0.f);
      std::array<Vec, 4> points{world(local)};
      float fan = sign * (i == 0 ? (44 + 15 * spread) * (1 - curl) - 60 * curl
                                 : (2.5f - i) * (2 + 10 * spread) * (1 - curl));
      auto yaw = QQuaternion::fromAxisAndAngle(0, 0, 1, fan);
      float flex = 0;
      for (int j = 0; j < 3; j++) {
        constexpr float bend[] = {74, 92, 61}, thumb[] = {67, -15, -57},
                        fraction[] = {.44f, .32f, .24f};
        flex += curl * (i == 0 ? thumb[j] : bend[j]);
        auto q = yaw * QQuaternion::fromAxisAndAngle(0, 1, 0, -flex);
        local += q * Vec(lengths[i] * fraction[j], 0, 0);
        points[j + 1] = world(local);
      }
      A chain;
      for (auto p : points)
        chain.append(J(xyz(p)));
      joints[fingers[i]] = O{{"joints", chain},
                             {"tip", xyz(points.back())},
                             {"curl", qRound(curl * 100)}};
      if (mesh)
        digit(*mesh, points, rot * (yaw * Vec(0, 1, 0)),
              length * (i == 0   ? .093f
                        : i == 4 ? .066f
                                 : .076f),
              b);
    }
    result[side] = joints;
  }
  return result;
}
O footContacts(const Compiled &c, const Body &body, float floor) {
  O feet;
  for (auto side : sides) {
    int b = c.order.indexOf("foot_" + side);
    if (b < 0)
      continue;
    Vec low = body.anchors[b], axis = body.tips[b] - low;
    Vec zones[3] = {low, low + .5f * axis, body.tips[b]};
    for (size_t i = 0; i < body.points.size(); i++)
      if (body.owner[i] == b) {
        Vec p = body.points[i];
        float u =
            Vec::dotProduct(p - body.anchors[b], axis) / axis.lengthSquared();
        auto &zone = zones[u < .32f ? 0 : u < .60f ? 1 : 2];
        if (p.y() < zone.y())
          zone = p;
        if (p.y() < low.y())
          low = p;
      }
    float delta = low.y() - floor;
    feet[side] = O{{"lowest", xyz(low)},
                   {"heel", xyz(zones[0])},
                   {"arch", xyz(zones[1])},
                   {"forefoot", xyz(zones[2])},
                   {"clearance", delta},
                   {"contact", std::abs(delta) < .001f},
                   {"penetration", std::max(0.f, -delta)}};
  }
  return feet;
}
} // namespace bfs
