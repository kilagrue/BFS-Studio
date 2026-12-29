#include "face.h"
#include <algorithm>
#include <cmath>
#include <numbers>
namespace bfs {
QStringList expressionChannels() {
  return {"smile", "open",  "blink", "blinkL", "blinkR",
          "gaze",  "gazeY", "brow",  "pucker"};
}
void validateFace(J value, S path) {
  if (!value.isObject())
    fail("FACE", path, "Expected an object");
  auto params = value.toObject();
  auto channels = expressionChannels();
  fields(params, path,
         channels + QStringList{"jaw", "nose", "eyeSize", "eyeSpacing", "ears",
                                "hair"},
         false);
  for (auto key : params.keys()) {
    auto p = path + "/" + key;
    if (key == "hair") {
      auto v = params[key].toString();
      if (v.size() != 7 || !v.startsWith('#') || !QColor(v).isValid())
        fail("COLOR", p, "Expected #RRGGBB");
    } else if (channels.contains(key)) {
      bool positive =
          key.startsWith("blink") || key == "open" || key == "pucker";
      number(params[key], p, positive ? 0 : -100, 100);
    } else {
      int extent = key == "nose"         ? 50
                   : key == "eyeSpacing" ? 15
                   : key == "ears"       ? 30
                                         : 20;
      number(params[key], p, 100 - extent, 100 + extent);
    }
  }
}
namespace {
struct Controls {
  QQuaternion jaw, eyes;
  float left, right, pucker;
  explicit Controls(O p) {
    auto val = [&](S name) { return p.value(name).toInt() * .01f; };
    jaw = QQuaternion::fromAxisAndAngle(1, 0, 0, 10 * val("open"));
    eyes =
        QQuaternion::fromEulerAngles(-16 * val("gazeY"), 22 * val("gaze"), 0);
    left = std::max(val("blink"), val("blinkL"));
    right = std::max(val("blink"), val("blinkR"));
    pucker = val("pucker");
  }
};
} // namespace
O faceRig(O p) {
  Controls r(p);
  auto quat = [](QQuaternion q) { return A{q.x(), q.y(), q.z(), q.scalar()}; };
  return {{"jawRotation", quat(r.jaw)},
          {"eyeRotation", quat(r.eyes)},
          {"lidL", r.left},
          {"lidR", r.right}};
}
void sculptFace(Surface &mesh, const Body &body, const Compiled &c, O params) {
  validateFace(params, "/face");
  Controls rig(params);
  auto get = [&](S k, int fallback = 0) {
    return params.value(k).toInt(fallback) * .01f;
  };
  float jaw = get("jaw", 100), nose = get("nose", 100),
        eye = get("eyeSize", 100), spacing = get("eyeSpacing", 100),
        ears = get("ears", 100), smile = get("smile"), brow = get("brow"),
        open = get("open");
  int h = c.order.indexOf("head");
  if (h < 0)
    fail("FACE", "/face", "Expected a head bone");
  // Work in a right-handed head frame, with +Z pointing out of the face.
  Vec origin = body.anchors[h];
  auto rot = body.rotations[h];
  float height = .1f * c.project.bones[h].length;
  auto local = [&](Vec p) {
    auto q = rot.conjugated() * (p - origin);
    return Vec(-q.y(), q.x() / height, q.z());
  };
  auto world = [&](Vec p) {
    return origin + rot * Vec(p.y() * height, -p.x(), p.z());
  };
  std::vector<Vec> pos(mesh.points.size());
  std::vector<bool> head(pos.size());
  for (auto f : mesh.faces)
    if (f.bone == h)
      for (int i : {f.a, f.b, f.c})
        head[i] = true;
  float width = 0, depth = 0;
  for (size_t i = 0; i < pos.size(); i++)
    if (head[i]) {
      auto p = pos[i] = local(mesh.points[i]);
      if (p.y() > .32f && p.y() < .65f) {
        width = std::max(width, std::abs(p.x()));
        depth = std::max(depth, p.z());
      }
    }
  if (width < .1f || depth < .1f)
    fail("FACE", "/face", "Head has insufficient surface");
  auto gaussian = [](float x, float y) { return std::exp(-x * x - y * y); };
  auto skin = mesh.colors[h];
  Vec complexion(skin.red(), skin.green(), skin.blue());
  for (size_t i = 0; i < pos.size(); i++)
    if (head[i]) {
      auto &p = pos[i];
      float x = p.x() / width, y = p.y(),
            front = std::clamp(p.z() / depth * 2.f, 0.f, 1.f);
      float chin =
          gaussian(0, (y - .16f) / .18f) * std::clamp(y * 10.f, 0.f, 1.f);
      p[0] *= 1 + (jaw - 1) * chin;
      // Rotate the lower face about a hinge near the ears, fading into the
      // neck.
      Vec pivot(0, .405f * height, .10f * depth);
      Vec arm = Vec(p.x(), p.y() * height, p.z()) - pivot;
      Vec delta = (rig.jaw * arm - arm) * chin * front;
      p[1] += delta.y() / height;
      p[2] += delta.z();
      float cheek = gaussian((std::abs(x) - .48f) / .28f,
                             (y - .36f - .025f * smile) / .10f);
      float bridge = .12f * gaussian(x / .119f, (y - .412f) / .13f) +
                     .11f * gaussian(x / .168f, (y - .35f) / .049f);
      p[2] +=
          front * depth *
          (nose * bridge + .044f * cheek -
           .032f * gaussian((std::abs(x) - .4f) / .26f, (y - .49f) / .074f));
      float blush = cheek * front * .29f;
      mesh.vertexColors[i] =
          (1 - blush) * mesh.vertexColors[i] + blush * Vec(244, 123, 116);
      mesh.points[i] = world(p);
    }
  // Project the sculpted triangles into a local depth buffer for attachment.
  constexpr int N = 384;
  std::vector<float> z(N * N, -1);
  auto project = [&](Vec p) {
    return Vec((p.x() / width * .5f + .5f) * (N - 1), p.y() * (N - 1), p.z());
  };
  for (auto f : mesh.faces)
    if (f.bone == h) {
      Vec a = project(pos[f.a]), b = project(pos[f.b]), d = project(pos[f.c]);
      Vec u = b - a, v = d - a;
      float det = u.x() * v.y() - u.y() * v.x();
      if (std::abs(det) < 1e-7f)
        continue;
      int x0 = std::max(0, int(std::min({a.x(), b.x(), d.x()}))),
          x1 = std::min(N - 1, int(std::max({a.x(), b.x(), d.x()})));
      int y0 = std::max(0, int(std::min({a.y(), b.y(), d.y()}))),
          y1 = std::min(N - 1, int(std::max({a.y(), b.y(), d.y()})));
      for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
          float s = ((x - a.x()) * v.y() - (y - a.y()) * v.x()) / det,
                t = ((y - a.y()) * u.x() - (x - a.x()) * u.y()) / det;
          if (s >= 0 && t >= 0 && s + t <= 1)
            z[y * N + x] =
                std::max(z[y * N + x], a.z() + s * u.z() + t * v.z());
        }
    }
  auto attach = [&](float x, float y, float lift) {
    auto q = project({x * width, y, 0});
    int i = std::clamp(int(q.x()), 0, N - 2),
        j = std::clamp(int(q.y()), 0, N - 2);
    float a = q.x() - i, b = q.y() - j;
    auto p = z.data() + j * N + i;
    float front =
        std::lerp(std::lerp(p[0], p[1], a), std::lerp(p[N], p[N + 1], a), b);
    if (front < 0)
      fail("FACE", "/face", "Feature falls outside head surface");
    return world({x * width, y, front + lift * depth});
  };
  // Detail patches use their own vertex colours and do not sample the head PNG.
  int detail = int(mesh.colors.size());
  mesh.colors.push_back(skin);
  auto patch = [&](int nx, int ny, auto fn) {
    int start = mesh.points.size();
    for (int j = 0; j <= ny; j++)
      for (int i = 0; i <= nx; i++) {
        auto [p, color] = fn(2.f * i / nx - 1, float(j) / ny);
        mesh.points.push_back(p);
        mesh.vertexColors.push_back(color);
        if (i && j) {
          int k = start + j * (nx + 1) + i;
          mesh.faces.push_back({k - nx - 2, k - nx - 1, k, detail, false});
          mesh.faces.push_back({k - nx - 2, k, k - 1, detail, false});
        }
      }
  };
  if (params.contains("hair")) {
    auto value = params["hair"].toString();
    QColor dye(value);
    if (value.size() != 7 || !value.startsWith('#') || !dye.isValid())
      fail("COLOR", "/face/hair", "Expected #RRGGBB");
    Vec base(dye.red(), dye.green(), dye.blue());
    patch(180, 48, [&](float t, float s) {
      float angle = std::numbers::pi_v<float> * t;
      float front = std::cos(angle);
      float line = .385f + .36f * front +
                   .08f * gaussian((angle - .47f) / .25f, 0) -
                   .055f * gaussian((angle + .34f) / .43f, 0) +
                   .13f * gaussian((std::abs(angle) - 1.5f) / .19f, 0);
      float latitude = std::lerp(std::asin((line - .5f) / .604f), 1.569f, s);
      float wave = angle + .95f * s * (1 - s) + .10f * std::sin(angle * 3) * s;
      float ridge = std::cos(16 * wave) + .34f * std::sin(31 * wave);
      float radius = std::cos(latitude) *
                     (1.117f + .019f * ridge - .185f * std::exp(-s * 44));
      Vec p(width * (radius * std::sin(angle) - .086f * s),
            .5f + .604f * std::sin(latitude), depth * (radius * front - .025f));
      float k = std::clamp(.92f + .14f * ridge + .055f * std::cos(86 * wave),
                           0.f, 1.f);
      return std::pair{world(p), k * base};
    });
  }
  Vec ink(46, 34, 49);
  for (float side : {-1.f, 1.f}) {
    float blink = side > 0 ? rig.left : rig.right;
    auto eyePoint = [&](float t, float s, float offset) {
      float arc = 1.0002f - t * t;
      float x = side * .39f * spacing + .246f * eye * t;
      float y = .48f + .012f * side * t + .012f * blink * arc +
                (s - .42f) * .115f * eye * (1.0002f - blink) * arc;
      return attach(x, y,
                    offset + .049f * arc * (1.0002f - blink) * 4 * s * (1 - s));
    };
    patch(72, 32, [&](float t, float s) {
      // Rotate a virtual unit eyeball beneath the eyelid aperture.
      float ny = (s - .42f) * (1 - t * t) * 1.18f * (1 - blink) - .038f;
      auto iris = rig.eyes.conjugated() *
                  Vec(t, ny, std::sqrt(std::max(0.f, 1 - t * t - ny * ny)));
      float x = iris.x(), y = iris.y();
      float r = std::hypot(x, y);
      Vec color(255, 249, 234);
      if (r < .535f)
        color = ink;
      if (r < .455f)
        color = Vec(31, 114, 123) * (1.1f - .95f * y);
      if (r < .26f)
        color = Vec(19, 23, 40);
      if (std::hypot(x + .14f, y - .16f) < .112f)
        color = Vec(255, 255, 255);
      return std::pair{eyePoint(t, s, .009f), color};
    });
    patch(40, 3, [&](float t, float s) {
      auto p = local(eyePoint(t, 1, .019f));
      return std::pair{attach(p.x() / width,
                              p.y() + .018f * (s - .28f) * (1 - .58f * t * t),
                              .022f),
                       ink};
    });
    patch(40, 4, [&](float t, float s) {
      float x = side * .4f * spacing + .245f * t;
      float y = .613f + .036f * brow + .024f * (1 - t * t) - .009f * side * t;
      return std::pair{
          attach(x, y + .032f * (s - .5f) * (1 - .77f * t * t), .012f),
          Vec(77, 44, 46)};
    });
    patch(40, 22, [&](float t, float s) {
      float theta = t * std::numbers::pi_v<float>, phi = (s - .5f) * 3.13f;
      float dx = std::cos(phi) * std::sin(theta),
            dz = std::cos(phi) * std::cos(theta);
      Vec p(width * (side * .945f + .19f * ears * dx),
            .421f + .124f * ears * std::sin(phi),
            depth * (.065f + .152f * ears * dz));
      float shade = .48f *
                    gaussian((dx - .36f * side) / .44f, (s - .52f) / .23f) *
                    std::max(0.f, dz);
      return std::pair{world(p),
                       complexion * (1 - shade) + shade * Vec(187, 89, 79)};
    });
  }
  patch(64, 16, [&](float t, float s) {
    float arc = 1.0002f - t * t,
          x = (.29f + .054f * smile) * (1 - .4f * rig.pucker) * t;
    float y = .214f + .057f * smile * t * t + .009f * arc;
    float lip = .023f + .012f * (1 - std::abs(t));
    y += (s - .5f) * lip * arc - open * .075f * (1 - s) * arc;
    auto color = std::abs(s - .5f) < .112f + .24f * open ? Vec(87, 37, 49)
                                                         : Vec(201, 89, 92);
    return std::pair{attach(x, y,
                            .015f + .054f * rig.pucker * arc +
                                .026f * arc * 4 * s * (1 - s)),
                     color};
  });
}
} // namespace bfs
