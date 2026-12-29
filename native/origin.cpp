#include "render.h"
#include <QFile>
#include <QJsonArray>
#include <QJsonObject>
#include <QTextStream>
#include <cmath>
#include <map>
#include <set>
using namespace bfs;
using O = QJsonObject;
Vec point(QJsonValue value) {
  auto a = value.toArray();
  if (a.size() != 3)
    throw "invalid vector";
  return {float(a[0].toDouble()), float(a[1].toDouble()),
          float(a[2].toDouble())};
}
struct Rigid {
  Vec bind, position;
  QQuaternion orientation;
  Vec map(Vec p) const { return position + orientation * (p - bind); }
};
#include "intersections.h"
#include "tissue.h"
struct Field {
  int n[3], stride[3];
  float h;
  Vec origin;
  std::vector<float> data;
  Field(Vec low, Vec high, float step) : h(step), origin(low) {
    long long length = 1;
    for (int k = 0; k < 3; k++) {
      stride[k] = length;
      n[k] = int(ceil((high[k] - low[k]) / step)) + 1;
      length *= n[k];
      if (n[k] < 3 || length > 115000000)
        throw "volume outside supported range";
    }
    data.assign(length, 1e4f);
  }
  Vec at(int id) const {
    return origin + h * Vec(id % n[0], (id / n[0]) % n[1], id / stride[2]);
  }
  void apply(O item, Rigid transform = {}) {
    Vec a = point(item["a"]), b = point(item["b"]), r = point(item["radius"]),
        d = b - a;
    float k = item["blend"].toDouble(), scale = item["end"].toDouble(1);
    bool cut = item["cut"].toBool();
    float small = std::min({r.x(), r.y(), r.z()});
    if (small <= 0 || scale <= 0 || k < 0)
      throw "invalid field";
    Vec worldA = transform.map(a), worldB = transform.map(b);
    auto inverse = transform.orientation.conjugated();
    int lo[3], hi[3];
    for (int j = 0; j < 3; j++) {
      float pad = std::max({r.x(), r.y(), r.z()}) *
                  (std::max(1.f, scale) + (k + 2 * h) / small);
      lo[j] = std::max(
          0,
          int(floor((std::min(worldA[j], worldB[j]) - pad - origin[j]) / h)));
      hi[j] = std::min(n[j], 1 + int(ceil((std::max(worldA[j], worldB[j]) +
                                           pad - origin[j]) /
                                          h)));
    }
    Vec u = d / r;
    float den = std::max(1e-9f, u.lengthSquared());
    for (int z = lo[2]; z < hi[2]; ++z)
      for (int y = lo[1]; y < hi[1]; ++y)
        for (int x = lo[0]; x < hi[0]; ++x) {
          int id = x + y * stride[1] + z * stride[2];
          Vec v = (inverse * (origin + h * Vec(x, y, z) - worldA)) / r;
          float t = Vec::dotProduct(v, u) / den;
          if (scale != 1 && den > 1e-6f) {
            float slope = scale - 1;
            if (den > slope * slope)
              t += slope * (v - t * u).length() /
                   std::sqrt(den * (den - slope * slope));
            else
              t = scale > 1 ? 1.f : 0.f;
          }
          t = std::clamp(t, 0.f, 1.f);
          float f = ((v - t * u).length() - 1 - t * (scale - 1)) * small;
          float prev = cut ? -data[id] : data[id];
          float w = std::max(0.f, k - std::abs(f - prev));
          float val = std::min(f, prev) - (k > 0 ? w * w / (4 * k) : 0);
          data[id] = cut ? -val : val;
        }
  }
  // Dual surface net. One vertex per boundary cell, one quad per sign-changing
  // edge. Resolve alternating signs on grid faces before joining dual vertices.
  // Monotonic filling prevents conflicting choices between adjacent cells.
  void resolve() {
    bool changed;
    do {
      changed = false;
      for (int z = 1; z < n[2] - 1; z++)
        for (int y = 1; y < n[1] - 1; y++)
          for (int x = 1; x < n[0] - 1; x++) {
            int i = x + y * stride[1] + z * stride[2];
            if (data[i] < 0 || data[i] > h * 2)
              continue;
            auto inside = [&](int k) { return data[k] < 0; };
            if (inside(i - 1) && inside(i + 1) && inside(i - stride[1]) &&
                inside(i + stride[1]) && inside(i - stride[2]) &&
                inside(i + stride[2])) {
              data[i] = -.15f * h;
              changed = true;
              continue;
            }
            for (int k = 0; k < 3; k++) {
              int u = stride[k], v = stride[(k + 1) % 3];
              for (int sign : {1, -1}) {
                int j = i + u + v * sign;
                if (!inside(j) && inside(i + u) && inside(i + v * sign)) {
                  data[data[i] < data[j] ? i : j] = -.12f * h;
                  changed = true;
                }
              }
            }
          }
    } while (changed);
  }
  void surface(Surface &s, int material) {
    resolve();
    std::map<int, int> verts;
    auto vertex = [&](int id) {
      auto [it, inserted] = verts.emplace(id, int(s.points.size()));
      if (inserted) {
        Vec sum;
        int count = 0;
        for (int k = 0; k < 3; k++)
          for (int a = 0; a < 2; a++)
            for (int b = 0; b < 2; b++) {
              int p = id + a * stride[(k + 1) % 3] + b * stride[(k + 2) % 3],
                  q = p + stride[k];
              if ((data[p] < 0) == (data[q] < 0))
                continue;
              float t = data[p] / (data[p] - data[q]);
              sum += at(p) * (1 - t) + at(q) * t;
              count++;
            }
        if (count == 0)
          throw "empty cell";
        s.points.push_back(sum / count);
      }
      return it->second;
    };
    for (int z = 1; z < n[2] - 1; z++)
      for (int y = 1; y < n[1] - 1; y++)
        for (int x = 1; x < n[0] - 1; x++) {
          int i = x + y * stride[1] + z * stride[2];
          for (int k = 0; k < 3; k++) {
            if ((data[i] < 0) == (data[i + stride[k]] < 0))
              continue;
            if (x == 1 || y == 1 || z == 1 || x == n[0] - 2 || y == n[1] - 2 ||
                z == n[2] - 2)
              throw "clipped volume";
            int u = stride[(k + 1) % 3], v = stride[(k + 2) % 3];
            int a = vertex(i), b = vertex(i - u), c = vertex(i - u - v),
                d = vertex(i - v);
            if (data[i] >= 0)
              std::swap(b, d);
            s.faces.push_back({a, b, c, material, false});
            s.faces.push_back({a, c, d, material, false});
          }
        }
  }
};
void save(QString path, Surface const &s) {
  QFile file(path + ".obj");
  if (!file.open(QIODevice::WriteOnly))
    throw "write";
  QTextStream out(&file);
  for (auto p : s.points)
    out << "v " << p.x() / 1000 << " " << p.y() / 1000 << " " << p.z() / 1000
        << "\n";
  for (auto f : s.faces)
    out << "f " << f.a + 1 << " " << f.b + 1 << " " << f.c + 1 << "\n";
}
void picture(QString path, Surface const &s, int yaw = 0) {
  Camera cam;
  cam.width = 1400;
  cam.height = 1500;
  cam.yaw = yaw;
  cam.orthoHeight = 1840;
  cam.focus = {0, 850, 0};
  cam.background = QColor("#112132");
  for (auto p : s.points) {
    cam.orthoHeight =
        std::max(cam.orthoHeight, 2.09f * std::max(std::abs(p.y() - 850),
                                                   std::hypot(p.x(), p.z()) *
                                                       cam.height / cam.width));
  }
  if (!render(s, cam).save(path + ".png"))
    throw "png";
}
int main(int argc, char **argv) try {
  bool probe = argc == 4 && QString(argv[3]) == "--probe";
  if (argc != 3 && !probe)
    throw "origin model.json output-directory/";
  QFile src(argv[1]);
  if (!src.open(QIODevice::ReadOnly))
    throw "read";
  auto doc = QJsonDocument::fromJson(src.readAll()).object();
  QString path = argv[2];
  std::set<QString> ids;
  std::map<QString, Rigid> frames;
  std::vector<int> owners;
  std::vector<QString> names;
  std::vector<Vec> bind;
  Surface bones;
  bones.colors.emplace_back("#ead6ae");
  for (auto entry : doc["bones"].toArray()) {
    auto bone = entry.toObject();
    auto id = bone["id"].toString();
    if (id.isEmpty() ||
        (!ids.empty() && !ids.count(bone["parent"].toString())) ||
        !ids.insert(id).second)
      throw "bone hierarchy";
    Vec pivot = point(bone["pivot"]);
    Rigid parent = frames[bone["parent"].toString()];
    auto angles = doc["pose"].toObject().value(id);
    auto rotation = angles.isUndefined()
                        ? QQuaternion()
                        : QQuaternion::fromEulerAngles(point(angles));
    Rigid frame{pivot, parent.map(pivot),
                (parent.orientation * rotation).normalized()};
    frames[id] = frame;

    Vec low(5000, 5000, 5000), high = -low;
    auto parts = bone["solid"].toArray();
    if (parts.isEmpty())
      throw "missing rigid shape";
    for (auto part : parts)
      for (auto key : {"a", "b"}) {
        auto p = point(part.toObject()[key]),
             r = point(part.toObject()["radius"]) *
                 std::max(1., part.toObject()["end"].toDouble(1));
        for (int k = 0; k < 3; k++) {
          low[k] = std::min(low[k], p[k] - r[k] - 16);
          high[k] = std::max(high[k], p[k] + r[k] + 16);
        }
      }
    Field rigid(low, high, 2.8);
    for (auto part : parts)
      rigid.apply(part.toObject());
    auto first = bones.points.size();
    rigid.surface(bones, 0);
    if (first == bones.points.size())
      throw "empty bone";
    bind.insert(bind.end(), bones.points.begin() + first, bones.points.end());
    owners.resize(bones.points.size(), int(names.size()));
    names.push_back(id);
    for (auto i = first; i < bones.points.size(); ++i)
      bones.points[i] = frame.map(bones.points[i]);
  }
  if (ids.empty())
    throw "no bones";
  // A new rigid intersection is a pose error, not a flesh constraint.
  QJsonArray conflicts;
  if (!doc["pose"].toObject().isEmpty()) {
    audit::Hits original, posed;
    audit::count(bind, bones.faces, nullptr, &owners, &original);
    audit::count(bones.points, bones.faces, nullptr, &owners, &posed);
    for (const auto &[pair, count] : posed)
      if (!original.count(pair))
        conflicts.append(O{{"a", names[pair.first]},
                           {"b", names[pair.second]},
                           {"crossings", count}});
  }
  if (!conflicts.isEmpty()) {
    QFile report(path + "contacts.json");
    if (!report.open(QIODevice::WriteOnly))
      throw "contact report";
    report.write(QJsonDocument(O{{"status", "rigidConflict"},
                                 {"rigidConflicts", conflicts}})
                     .toJson());
    fprintf(stderr,
            "New rigid collisions detected. No flesh or skin generated.\n");
    return probe ? 0 : 2;
  }
  if (!probe) {
    save(path + "bones", bones);
    picture(path + "bones", bones);
  }
  Vec lo(5000, 5000, 5000), hi = -lo;
  for (auto entry : doc["flesh"].toArray()) {
    auto value = entry.toObject();
    auto key = value["bone"].toString();
    if (!ids.count(key))
      throw "unbound flesh";
    auto r = point(value["radius"]);
    float pad = std::max({r.x(), r.y(), r.z()}) *
                    std::max(1., value["end"].toDouble(1)) +
                value["blend"].toDouble() + 24;
    for (auto endpoint : {"a", "b"}) {
      auto v = point(value[endpoint]);
      for (int k = 0; k < 3; k++) {
        lo[k] = std::min(lo[k], v[k] - pad);
        hi[k] = std::max(hi[k], v[k] + pad);
      }
    }
  }
  if (doc["flesh"].toArray().isEmpty())
    throw "no flesh";
  Field volume(lo, hi, 3.5);
  for (auto value : doc["flesh"].toArray()) {
    if (!ids.count(value.toObject()["bone"].toString()))
      throw "unbound flesh";
    volume.apply(value.toObject());
  }
  Surface body;
  volume.surface(body, 0);
  if (body.points.empty())
    throw "no flesh";
  auto metrics = tissue::deform(
      doc["flesh"].toArray(),
      frames.at(doc["bones"].toArray().first().toObject()["id"].toString())
          .orientation,
      frames, body.points, body.faces);
  metrics["status"] =
      metrics["crossingsAfter"].toInt() ? "surfaceConflict" : "solved";
  metrics["rigidConflicts"] = conflicts;
  QFile diagnostics(path + "contacts.json");
  if (!diagnostics.open(QIODevice::WriteOnly))
    throw "contact report";
  diagnostics.write(QJsonDocument(metrics).toJson());
  if (probe)
    return 0;
  body.colors.emplace_back("#cb7864");
  picture(path + "flesh", body);
  auto skin = doc["skin"].toArray();
  if (skin.size() != 1 || skin[0].toObject()["flesh"].toString() != "body")
    throw "skin attachment";
  body.colors[0] = QColor(skin[0].toObject()["color"].toString());
  save(path + "body", body);
  picture(path + "front", body);
  picture(path + "three", body, 36);
  picture(path + "back", body, 180);
  printf("%zu bones, %zu rigid triangles, %zu flesh triangles\n", ids.size(),
         bones.faces.size(), body.faces.size());
} catch (const char *msg) {
  fprintf(stderr, "%s\n", msg);
  return 1;
}
