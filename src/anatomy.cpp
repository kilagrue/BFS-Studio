#include "anatomy.h"
#include "atlasprobe.h"
#include "hinge.h"
#include "pose.h"
#include "render.h"
#include <QCoreApplication>
#include <QCryptographicHash>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>
#include <QtEndian>
#include <bit>

namespace bfs {
namespace {
// This reader accepts only the versioned GLB produced by anatomy/build.py.
// Verify the shipped asset before using its fixed accessor layout.
struct Atlas {
  QByteArray glb;
  O doc;
  int start;
  Atlas() {
    QFile f(QCoreApplication::applicationDirPath() + "/skeleton.glb");
    if (!f.open(QIODevice::ReadOnly) || f.size() != BFS_ATLAS_BYTES)
      fail("ATLAS", "/op", "Install skeleton.glb next to bfs-cli");
    glb = f.readAll();
    if (QCryptographicHash::hash(glb, QCryptographicHash::Sha256).toHex() !=
        BFS_ATLAS_HASH)
      fail("ATLAS", "/op", "Unexpected skeleton.glb version");
    int length = qFromLittleEndian<quint32>(glb.constData() + 12);
    doc = QJsonDocument::fromJson(glb.mid(20, length)).object();
    start = 28 + length;
  }
  const char *data(int i) const {
    auto view = doc["bufferViews"].toArray()[i].toObject();
    return glb.constData() + start + view["byteOffset"].toInt();
  }
};
struct Joint {
  Vec pivot;
  QQuaternion rotation;
  bool selected;
};
} // namespace
O anatomy(O req, S output) {
  QStringList keys = {"apiVersion", "requestId", "op",
                      "root",       "rotations", "part",
                      "limits",     "ground",    "pronation"};
  if (!output.isEmpty())
    keys << "width" << "height" << "yaw" << "pitch" << "file" << "highlight"
         << "fixedFrame" << "palette";
  fields(req, "", keys, false);
  if (req.contains("pronation") && !req.value("pronation").isObject())
    fail("TYPE", "/pronation", "Expected L and/or R angles");
  O roll = req.value("pronation").toObject();
  fields(roll, "/pronation", {"L", "R"}, false);
  for (auto key : roll.keys())
    number(roll.value(key), "/pronation/" + key, 0, 100);
  // Atlas-specific axis through radial head and distal ulna. Endpoints are
  // centroids of the terminal 10 mm of each mesh, in elbow-local metres.
  auto turn = [&](Joint j, bool left) {
    int angle = roll.value(left ? "L" : "R").toInt();
    if (!angle)
      return j;
    Vec head =
        left ? Vec(.01921, -.00856, .00278) : Vec(-.01928, -.00942, .00272);
    Vec end =
        left ? Vec(.02745, -.22997, .04359) : Vec(-.02684, -.22969, .04331);
    auto q = QQuaternion::fromAxisAndAngle((end - head).normalized(),
                                           left ? angle : -angle);
    j.pivot += j.rotation * (head - q * head);
    j.rotation = (j.rotation * q).normalized();
    return j;
  };
  const S palette =
      req.value("palette").toString(req.contains("palette") ? "" : "natural");
  if (palette != "natural" && palette != "diagnostic")
    fail("VALUE", "/palette", "Expected natural or diagnostic");
  const bool natural = palette == "natural";
  const S mode =
      req.value("limits").toString(req.contains("limits") ? "" : "off");
  if (!QStringList{"off", "report", "clamp", "strict"}.contains(mode))
    fail("VALUE", "/limits", "Expected off, report, clamp or strict");
  if (req.contains("fixedFrame") && !req.value("fixedFrame").isBool())
    fail("TYPE", "/fixedFrame", "Expected boolean");
  O report;
  static const Atlas atlas;
  auto nodes = atlas.doc["nodes"].toArray();
  auto root = req.value("root").toString("pelvis");
  S part = req.value("part").toString(),
    highlight = req.value("highlight").toString();
  for (S field : QStringList{"root", "part", "highlight"})
    if (req.contains(field))
      ident(req[field], "/" + field);
  if (req.contains("rotations") && !req["rotations"].isObject())
    fail("TYPE", "/rotations", "Expected joint map");
  if (req.contains("ground") && !req.value("ground").isBool())
    fail("TYPE", "/ground", "Expected boolean");
  bool ground = req.value("ground").toBool();
  if (ground && (root != "pelvis" || !part.isEmpty()))
    fail("VALUE", "/ground", "Grounding requires the full skeleton");
  auto rotations = req.value("rotations").toObject();
  QMap<S, Joint> joints;
  Surface mesh;
  A parts;
  O controls;
  bool highlighted = false;
  int vertices = 0, triangles = 0;
  Vec lo(100, 100, 100), hi(-100, -100, -100);
  for (auto entry : nodes) {
    auto node = entry.toObject(), meta = node["extras"].toObject();
    S name = node["name"].toString();
    if (!node.contains("mesh")) {
      auto parent = meta["parent"].toString();
      auto base = joints.value(parent);
      if (name == "hand_L" || name == "hand_R")
        base = turn(base, name == "hand_L");
      auto pivot = base.pivot +
                   base.rotation * vector3(node["translation"], "/translation");
      QQuaternion local;
      if (rotations.contains(name)) {
        auto value = rotations.take(name);
        S path = "/rotations/" + name;
        if (value.toArray().size() == 4)
          local = quaternion(value, path);
        else {
          Vec angles = vector3(value, path);
          for (int k = 0; k < 3; k++)
            if (std::abs(angles[k]) > 180)
              fail("RANGE", path, "Expected degrees within ±180");
          local = QQuaternion::fromEulerAngles(angles);
        }
      }
      local = limitHinge(name, local, mode, report);
      Joint j{pivot, (base.rotation * local).normalized(),
              name == root || base.selected};
      joints[name] = j;
      if (j.selected)
        controls[name] = O{{"parent", meta["parent"]}};
      continue;
    }
    S id = meta["id"].toString(), kind = meta["kind"].toString();
    auto j = joints.value(meta["joint"].toString());
    if (id == "FJ3277" || id == "FJ3349")
      j = turn(j, id == "FJ3277");
    if (!j.selected || (!part.isEmpty() && part != id))
      continue;
    int n = meta["vertices"].toInt(), t = meta["triangles"].toInt(),
        idx = node["mesh"].toInt();
    meta.remove("sha256");
    meta.remove("boundsMM");
    auto p = atlas.data(idx * 3);
    auto positions = [&](int k) {
      return std::bit_cast<float>(qFromLittleEndian<quint32>(p + 4 * k));
    };
    Vec low(100, 100, 100), high(-100, -100, -100);
    for (int k = 0; k < n; k++) {
      Vec v = j.pivot + j.rotation * Vec(positions(3 * k), positions(3 * k + 1),
                                         positions(3 * k + 2));
      for (int d = 0; d < 3; d++) {
        low[d] = std::min(low[d], v[d]);
        high[d] = std::max(high[d], v[d]);
      }
      if (!output.isEmpty())
        mesh.points.push_back(v);
    }
    for (int d = 0; d < 3; d++) {
      lo[d] = std::min(lo[d], low[d]);
      hi[d] = std::max(hi[d], high[d]);
    }
    meta["bounds"] = A{xyz(low), xyz(high)};
    parts.append(meta);
    if (!output.isEmpty()) {
      int color = int(mesh.colors.size());
      highlighted |= id == highlight;
      mesh.colors.emplace_back(
          id == highlight   ? "#ed7241"
          : kind == "bone"  ? (natural ? "#e9e3d7" : "#ebdaba")
          : kind == "tooth" ? "#fffbed"
                            : (natural ? "#d9dfded9" : "#86bbbf"));
      auto indices = atlas.data(idx * 3 + 2);
      auto vertex = [&](int k) {
        return vertices + int(qFromLittleEndian<quint32>(indices + 4 * k));
      };
      for (int k = 0; k < t; k++)
        mesh.faces.push_back({vertex(3 * k), vertex(3 * k + 1),
                              vertex(3 * k + 2), color, false});
    }
    vertices += n;
    triangles += t;
  }
  if (!rotations.empty())
    fail("REFERENCE", "/rotations",
         "Unknown joint: " + rotations.keys().first());
  if (!joints.contains(root))
    fail("REFERENCE", "/root", "Unknown joint");
  if (parts.empty())
    fail("REFERENCE", "/part", "No matching structure under root");
  if (!highlight.isEmpty() && !highlighted)
    fail("REFERENCE", "/highlight", "Structure outside selection");
  float dy = ground ? -lo.y() : 0.f;
  if (ground) {
    lo.setY(0);
    hi[1] += dy;
    for (auto &v : mesh.points)
      v[1] += dy;
    if (output.isEmpty()) {
      for (int i = 0; i < parts.size(); ++i) {
        auto item = parts.at(i).toObject();
        auto bounds = item.value("bounds").toArray();
        for (int k = 0; k < 2; ++k) {
          auto point = bounds.at(k).toArray();
          point[1] = point.at(1).toDouble() + dy;
          bounds[k] = point;
        }
        item["bounds"] = bounds;
        parts[i] = item;
      }
    }
  }
  for (auto key : controls.keys()) {
    auto j = joints.value(key);
    j.pivot[1] += dy;
    auto item = controls.value(key).toObject();
    item["pivot"] = xyz(j.pivot);
    item["worldRotation"] = xyzw(j.rotation);
    item["worldMatrix"] = poseMatrix(j.pivot, j.rotation);
    controls[key] = item;
  }
  O result{{"groundOffsetM", dy},
           {"units", "m"},
           {"bounds", A{xyz(lo), xyz(hi)}},
           {"vertices", vertices},
           {"triangles", triangles},
           {"structures", parts.size()},
           {"credit", atlas.doc["asset"].toObject()["copyright"]}};
  if (mode != "off")
    result["hinges"] = report;
  result["probe"] = atlasProbe(controls);
  if (output.isEmpty()) {
    result["joints"] = controls;
    result["parts"] = parts;
  } else {
    auto get = [&](S key, int def, int a, int b) {
      return req.contains(key) ? number(req[key], "/" + key, a, b) : def;
    };
    Camera camera;
    camera.width = get("width", 720, 32, 2048);
    camera.height = get("height", 1440, 32, 2048);
    camera.yaw = get("yaw", 0, -180, 180);
    camera.pitch = get("pitch", 0, -90, 90);
    if (req.value("fixedFrame").toBool()) {
      camera.orthoHeight = 2.0f;
      camera.focus = Vec(0, .85f, 0);
    }
    if (QFileInfo::exists(output))
      fail("EXISTS", "/file", "Choose unused filename");
    QSaveFile f(output);
    if (!f.open(QIODevice::WriteOnly) ||
        !render(mesh, camera).save(&f, "PNG") || !f.commit())
      fail("WRITE", "/file", "Cannot write PNG");
    result["palette"] = palette;
    result["file"] = output;
  }
  return result;
}
} // namespace bfs
