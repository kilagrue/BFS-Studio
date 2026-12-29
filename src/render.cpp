#include "render.h"
#include <algorithm>
#include <cmath>
#include <numbers>
namespace bfs {
Surface snapshot(const Project &project, const Body &body) {
  Surface s{body.points, body.skin, {}};
  for (auto &bone : project.bones)
    s.colors.emplace_back(bone.color);
  return s;
}
namespace {
float dot(Vec a, Vec b) { return Vec::dotProduct(a, b); }
QRgb shade(QColor base, Vec n, float power, bool toon) {
  static const Vec key = Vec(-.5, .82, .72).normalized(),
                   half = (key + Vec(0, 0, 1)).normalized();
  float diffuse =
      .32f + power * (.74f * std::max(0.f, dot(key, n)) + .12f * (1 + n.y()));
  float shine = power * (.25f * std::pow(std::max(0.f, dot(n, half)), 32.f) +
                         .16f * std::pow(1 - std::abs(n.z()), 3.f));
  if (toon) {
    float level = dot(key, n) + .12f * n.y();
    diffuse = .40f + power * (level < .02f   ? .16f
                              : level < .46f ? .38f
                              : level < .83f ? .58f
                                             : .69f);
    shine = level > .83f ? .045f * power : 0;
  }
  auto channel = [&](int x) {
    return std::clamp(qRound(x * diffuse + 255 * shine), 0, 255);
  };
  return qRgb(channel(base.red()), channel(base.green()), channel(base.blue()));
}
// Premultiplied bilinear filtering keeps transparent texels from bleeding.
QColor sample(const Texture &tex, Vec uv, QColor base) {
  const auto &im = tex.image;
  float x = (uv.x() - std::floor(uv.x())) * im.width() - .5f;
  float y = std::clamp(1.f - uv.y(), 0.f, 1.f) * (im.height() - 1);
  int i = int(std::floor(x)), j = int(y);
  float a = x - i, b = y - j, alpha = 0;
  Vec rgb;
  for (int dy : {0, 1})
    for (int dx : {0, 1}) {
      auto pixel = im.pixel((i + dx + im.width()) % im.width(),
                            std::min(j + dy, im.height() - 1));
      float w = tex.opacity * (dx ? a : 1 - a) * (dy ? b : 1 - b);
      alpha += w * qAlpha(pixel) / 255.f;
      rgb += w * Vec(qRed(pixel), qGreen(pixel), qBlue(pixel));
    }
  rgb += (1 - alpha) * Vec(base.red(), base.green(), base.blue());
  return QColor(qRound(rgb.x()), qRound(rgb.y()), qRound(rgb.z()));
}
float edge(Vec a, Vec b, float x, float y) {
  return (b.x() - a.x()) * (y - a.y()) - (b.y() - a.y()) * (x - a.x());
}
} // namespace
QImage render(const Surface &s, const Camera &c,
              const std::atomic_bool *cancel) {
  if (s.faces.empty() || c.width < 1 || c.height < 1 || c.width > 2048 ||
      c.height > 2048)
    return {};
  int w = c.width * 2, h = c.height * 2;
  QImage img(w, h, QImage::Format_ARGB32_Premultiplied);
  if (img.isNull())
    return {};
  img.fill(c.background);
  std::vector<float> depth(w * h, -INFINITY);
  auto pos = s.points;
  auto rotation = QQuaternion::fromEulerAngles(c.pitch, -c.yaw, 0);
  Vec low = rotation * pos.front(), high = low;
  for (auto &p : pos) {
    p = rotation * p;
    for (int k = 0; k < 3; k++) {
      low[k] = std::min(low[k], p[k]);
      high[k] = std::max(high[k], p[k]);
    }
  }
  Vec center = (low + high) * .5f;
  if (c.orthoHeight > 0)
    center = rotation * c.focus;
  float focal = .5f * h / std::tan(c.fov * std::numbers::pi_v<float> / 360);
  float span = .00001f, distance = 0;
  // Fit all vertices before projection. The near plane remains in front of the
  // closest vertex.
  for (auto &p : pos) {
    p -= center;
    float extent = std::max(std::abs(p.x()) / w, std::abs(p.y()) / h) / .43f;
    span = std::max(span, extent);
    distance = std::max(distance, p.z() + focal * extent);
  }
  if (c.orthoHeight > 0)
    span = c.orthoHeight / h;
  distance += std::max(.01f, (high - low).length() * .06f);
  std::vector<Vec> normals(pos.size());
  for (auto f : s.faces) {
    if (cancel && *cancel)
      return {};
    Vec n = Vec::crossProduct(pos[f.b] - pos[f.a], pos[f.c] - pos[f.a]);
    for (int i : {f.a, f.b, f.c})
      normals[i] += n;
  }
  for (auto &n : normals)
    n.normalize();
  for (auto &p : pos) {
    float inv = 1 / (distance - p.z());
    float scale = c.perspective ? focal * inv : 1 / span;
    scale *= c.zoom;
    p = Vec(w * (.5f + c.offsetX) + p.x() * scale,
            h * (.5f + c.offsetY) - p.y() * scale, c.perspective ? inv : p.z());
  }
  // Resolve the nearest translucent surface over the opaque pass. Always
  // blend against the saved background so back faces cannot double tint it.
  bool translucent =
      std::any_of(s.colors.begin(), s.colors.end(),
                  [](const QColor &c) { return c.alpha() < 255; });
  QImage opaque;
  for (int pass = 0; pass <= int(translucent); ++pass) {
    if (pass) {
      opaque = img.copy();
      if (opaque.isNull())
        return {};
    }
    for (size_t index = 0; index < s.faces.size(); index++) {
      auto f = s.faces[index];
      int alpha = s.colors[f.bone].alpha();
      if (!alpha || (alpha < 255) != bool(pass))
        continue;
      if (cancel && *cancel)
        return {};
      Vec a = pos[f.a], b = pos[f.b], d = pos[f.c];
      float area = edge(a, b, d.x(), d.y());
      if (std::abs(area) < 1e-6f)
        continue;
      int xmin = std::max(0, int(std::min({a.x(), b.x(), d.x()}))),
          xmax = std::min(w - 1, int(std::max({a.x(), b.x(), d.x()})));
      int ymin = std::max(0, int(std::min({a.y(), b.y(), d.y()}))),
          ymax = std::min(h - 1, int(std::max({a.y(), b.y(), d.y()})));
      for (int y = ymin; y <= ymax; y++) {
        auto row = reinterpret_cast<QRgb *>(img.scanLine(y));
        for (int x = xmin; x <= xmax; x++) {
          float u = edge(b, d, x + .5f, y + .5f) / area,
                v = edge(d, a, x + .5f, y + .5f) / area, t = 1 - u - v;
          if (std::min({u, v, t}) < -.00001f)
            continue;
          float z = u * a.z() + v * b.z() + t * d.z();
          float &prev = depth[y * w + x];
          if (z <= prev)
            continue;
          prev = z;
          if (c.perspective) {
            u *= a.z();
            v *= b.z();
            t *= d.z();
          }
          Vec normal = (normals[f.a] * u + normals[f.b] * v + normals[f.c] * t)
                           .normalized();
          auto color = s.colors[f.bone];
          if (s.vertexColors.size() == pos.size()) {
            auto &rgb = s.vertexColors;
            auto value =
                (rgb[f.a] * u + rgb[f.b] * v + rgb[f.c] * t) / (u + v + t);
            color =
                QColor(qRound(value.x()), qRound(value.y()), qRound(value.z()));
          }
          if (index < s.uv.size() && size_t(f.bone) < c.textures.size() &&
              !c.textures[f.bone].image.isNull()) {
            auto &tri = s.uv[index];
            color = sample(c.textures[f.bone],
                           (tri[0] * u + tri[1] * v + tri[2] * t) / (u + v + t),
                           color);
          }
          auto lit = shade(color, normal, c.light * .01f, c.toon);
          if (!pass)
            row[x] = lit;
          else {
            QRgb bg = opaque.pixel(x, y);
            auto mix = [&](int src, int dst) {
              return (src * alpha + dst * (255 - alpha) + 127) / 255;
            };
            row[x] =
                qRgba(mix(qRed(lit), qRed(bg)), mix(qGreen(lit), qGreen(bg)),
                      mix(qBlue(lit), qBlue(bg)), mix(255, qAlpha(bg)));
          }
        }
      }
    }
  }
  // Stamp only outside the original depth mask, before 2x downsampling.
  int radius = 2 * std::clamp(c.outline, 0, 4);
  if (radius) {
    for (int y = 0; y < h; y++) {
      if (cancel && *cancel)
        return {};
      for (int x = 0; x < w; x++) {
        int p = y * w + x;
        if (!std::isfinite(depth[p]))
          continue;
        if (x && x + 1 < w && y && y + 1 < h && std::isfinite(depth[p - 1]) &&
            std::isfinite(depth[p + 1]) && std::isfinite(depth[p - w]) &&
            std::isfinite(depth[p + w]))
          continue;
        for (int dy = -radius; dy <= radius; dy++) {
          if (y + dy < 0 || y + dy >= h)
            continue;
          auto row = reinterpret_cast<QRgb *>(img.scanLine(y + dy));
          for (int dx = -radius; dx <= radius; dx++)
            if (x + dx >= 0 && x + dx < w &&
                dx * dx + dy * dy <= radius * radius &&
                !std::isfinite(depth[p + dy * w + dx]))
              row[x + dx] = c.ink.rgb();
        }
      }
    }
  }
  return img.scaled(c.width, c.height, Qt::IgnoreAspectRatio,
                    Qt::SmoothTransformation);
}
} // namespace bfs
