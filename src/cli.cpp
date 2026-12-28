#include "model.h"
#include "render.h"
#include <QBuffer>
#include <QColor>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonObject>
#include <QQueue>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSet>
#include <cmath>
#include <iostream>
using namespace bfs;
using O = QJsonObject;
using A = QJsonArray;
using S = QString;
using J = QJsonValue;
const QStringList layers = {"bones", "flesh", "skins"};
const QStringList operations = {"capabilities", "validate", "create",
                                "inspect",      "apply",    "save",
                                "load",         "export",   "render"};
[[noreturn]] void fail(S code, S path, S message) {
  throw O{{"code", code}, {"path", path}, {"message", message}};
}
void fields(O obj, S path, QStringList keys, bool required = true) {
  for (auto k : obj.keys())
    if (!keys.contains(k))
      fail("UNKNOWN_FIELD", path + "/" + k, "Unexpected field");
  if (required)
    for (auto k : keys)
      if (!obj.contains(k))
        fail("REQUIRED", path + "/" + k, "Missing field");
}
S ident(J v, S path) {
  static QRegularExpression re("\\A[A-Za-z][A-Za-z0-9_-]{0,63}\\z");
  if (!re.match(v.toString()).hasMatch())
    fail("INVALID_ID", path, "Expected [A-Za-z][A-Za-z0-9_-]{0,63}");
  return v.toString();
}
int number(J value, S path, int low, int high, int scale = 1) {
  double n = value.toDouble(-10000) * scale;
  if (n < low || n > high || std::round(n) != n)
    fail("RANGE", path,
         S("Expected %1..%2 in steps of %3")
             .arg(double(low) / scale)
             .arg(double(high) / scale)
             .arg(1. / scale));
  return int(n);
}
struct Compiled {
  Project project;
  QStringList order;
};
Compiled compileModel(O model) {
  fields(model, "/model", {"id", "bones", "flesh", "skins"});
  ident(model["id"], "/model/id");
  QSet<S> ids;
  QMap<S, O> bones, flesh, skins;
  QMap<S, S> paths;
  QStringList pending;
  for (auto layer : layers) {
    A items = model[layer].toArray();
    S base = "/model/" + layer;
    if (items.empty() || items.size() > 64)
      fail("COUNT", base, "Expected 1..64 items");
    int i = 0;
    for (auto value : items) {
      S path = base + "/" + S::number(i++);
      O o = value.toObject();
      S id = ident(o["id"], path + "/id");
      if (ids.contains(id))
        fail("DUPLICATE", path + "/id", "Object IDs must be unique");
      ids.insert(id);
      paths[id] = path;
      if (layer == "bones") {
        fields(o, path, {"id", "parent", "length", "bendDeg", "yawDeg"});
        bones[id] = o;
        pending << id;
      } else {
        bool meat = layer == "flesh";
        S ref = meat ? "bone" : "flesh";
        if (meat)
          fields(o, path, {"id", "bone", "radius", "stiffness", "damping"});
        else
          fields(o, path, {"id", "flesh", "color"});
        auto target = ident(o[ref], path + "/" + ref);
        auto &table = meat ? flesh : skins;
        if (table.contains(target))
          fail("ATTACHMENT", path + "/" + ref,
               "Only one attachment per target");
        table[target] = o;
      }
    }
  }
  for (auto key : flesh.keys())
    if (!bones.contains(key))
      fail("REFERENCE", paths[flesh[key]["id"].toString()] + "/bone",
           "Unknown bone");
  QSet<S> volumes;
  for (auto f : flesh)
    volumes.insert(f["id"].toString());
  for (auto key : skins.keys())
    if (!volumes.contains(key))
      fail("REFERENCE", paths[skins[key]["id"].toString()] + "/flesh",
           "Unknown flesh");
  Compiled out;
  out.project.bones.clear();
  while (!pending.empty()) {
    int before = pending.size();
    for (auto id : QStringList(pending)) {
      auto b = bones[id];
      S path = paths[id];
      int parent = -1;
      if (!b["parent"].isNull()) {
        S ref = ident(b["parent"], path + "/parent");
        if (!bones.contains(ref))
          fail("REFERENCE", path + "/parent", "Unknown parent");
        parent = out.order.indexOf(ref);
        if (parent < 0)
          continue;
      } else if (!out.order.empty())
        fail("ROOT", path + "/parent", "Only one root allowed");
      if (!flesh.contains(id))
        fail("ATTACHMENT", path, "Bone needs flesh");
      auto f = flesh[id];
      auto fid = f["id"].toString();
      auto fp = paths[fid];
      if (!skins.contains(fid))
        fail("ATTACHMENT", fp, "Flesh needs skin");
      auto s = skins[fid];
      auto color = s["color"].toString();
      if (color.size() != 7 || !color.startsWith('#') ||
          !QColor(color).isValid())
        fail("COLOR", paths[s["id"].toString()] + "/color", "Expected #RRGGBB");
      out.project.bones.push_back(
          {parent, number(b["length"], path + "/length", 10, 60, 10),
           number(f["radius"], fp + "/radius", 2, 12, 10),
           number(b["bendDeg"], path + "/bendDeg", -180, 180),
           number(b["yawDeg"], path + "/yawDeg", -180, 180),
           number(f["stiffness"], fp + "/stiffness", 0, 100),
           number(f["damping"], fp + "/damping", 0, 100), color});
      out.order << id;
      pending.removeOne(id);
    }
    if (before == pending.size())
      fail("CYCLE", paths[pending.first()] + "/parent", "Cyclic ancestry");
  }
  return out;
}
O migrate(Project p) {
  A bones, flesh, skins;
  int n = 0;
  for (auto b : p.bones) {
    S i = S::number(n++);
    bones.append(
        O{{"id", "b" + i},
          {"parent", b.parent < 0 ? J(J::Null) : J("b" + S::number(b.parent))},
          {"length", b.length / 10.},
          {"bendDeg", b.bend},
          {"yawDeg", b.twist}});
    flesh.append(O{{"id", "f" + i},
                   {"bone", "b" + i},
                   {"radius", b.radius / 10.},
                   {"stiffness", b.stiffness},
                   {"damping", b.damping}});
    skins.append(O{{"id", "s" + i},
                   {"flesh", "f" + i},
                   {"color", QColor(b.color).name()}});
  }
  return {
      {"id", "legacy"}, {"bones", bones}, {"flesh", flesh}, {"skins", skins}};
}
O patch(O model, A edits) {
  if (edits.empty() || edits.size() > 256)
    fail("COUNT", "/changes", "Expected 1..256 changes");
  int i = 0;
  for (auto value : edits) {
    auto edit = value.toObject();
    S path = "/changes/" + S::number(i++);
    fields(edit, path, {"id", "set"});
    S id = ident(edit["id"], path + "/id");
    auto props = edit["set"].toObject();
    if (props.empty() || props.contains("id"))
      fail("PATCH", path + "/set", "Set at least one field, id is immutable");
    bool found = false;
    for (auto layer : layers) {
      auto items = model[layer].toArray();
      for (int j = 0; j < items.size(); j++) {
        auto item = items[j].toObject();
        if (item["id"] != id)
          continue;
        fields(props, path + "/set", item.keys(), false);
        for (auto key : props.keys())
          item[key] = props[key];
        items[j] = item;
        model[layer] = items;
        found = true;
        break;
      }
      if (found)
        break;
    }
    if (!found)
      fail("REFERENCE", path + "/id", "Unknown object");
  }
  return model;
}
A xyz(Vec v) { return {v.x(), v.y(), v.z()}; }
O describe(const Compiled &c) {
  Body body;
  body.build(c.project);
  Vec low = body.rest.front(), high = low;
  A joints;
  for (auto v : body.rest)
    for (int k = 0; k < 3; k++) {
      low[k] = std::min(low[k], v[k]);
      high[k] = std::max(high[k], v[k]);
    }
  for (int i = 0; i < c.order.size(); i++)
    joints.append(O{{"id", c.order[i]},
                    {"start", xyz(body.anchors[i])},
                    {"end", xyz(body.tips[i])}});
  int capped = c.order.size() - 1 - body.welded;
  return {{"joints", joints},
          {"bounds", A{xyz(low), xyz(high)}},
          {"nodes", int(body.points.size())},
          {"tetrahedra", int(body.cells.size())},
          {"triangles", int(body.skin.size())},
          {"welded", body.welded},
          {"warnings",
           capped ? A{O{{"code", "SEPARATE_CAPS"}, {"count", capped}}} : A{}}};
}
S filename(J value, S op) {
  S name = value.toString();
  static QRegularExpression safe(
      "\\A[A-Za-z0-9_-]{1,80}\\.(bfs|bfs4|obj|png)\\z");
  QFileInfo info(name);
  if (!safe.match(name).hasMatch() || info.isSymLink() ||
      (info.exists() && !info.isFile()) ||
      ((op == "render") != name.endsWith(".png")) ||
      (op == "load" && name.endsWith(".obj")) ||
      (op == "save" && !name.endsWith(".bfs4")) ||
      (op == "export" && name.endsWith(".bfs4")))
    fail("FILE", "/file",
         "Local basename only: load .bfs/.bfs4, save .bfs4, export .obj/.bfs, "
         "render .png");
  return name;
}
class Session {
  O model;
  int revision = 0;
  QMap<S, std::pair<O, O>> cache;
  QQueue<S> fifo;
  O execute(O req) {
    S op = req["op"].toString();
    if (req["apiVersion"].toInt() != 1)
      fail("VERSION", "/apiVersion", "Expected 1");
    if (!operations.contains(op))
      fail("OP", "/op", "Unknown operation");
    QStringList keys = {"requestId", "op", "apiVersion"};
    if (op == "validate" || op == "create")
      keys << "model";
    if (op == "apply")
      keys << "expectedRevision" << "changes";
    if (op == "save" || op == "load" || op == "export")
      keys << "file";
    if (op == "render") {
      keys << "file";
      if (req.contains("options"))
        keys << "options";
    }
    fields(req, "", keys);
    if (op == "capabilities")
      return {
          {"operations", A::fromStringList(operations)},
          {"maxBones", 64},
          {"render", O{{"format", "PNG"},
                       {"size", A{32, 2048}},
                       {"views", A{"front", "side", "top", "perspective"}}}},
          {"maxChanges", 256},
          {"attachment", "one flesh per bone, one skin per flesh"},
          {"length", A{1, 6, .1}},
          {"radius", A{.2, 1.2, .1}},
          {"anglesDeg", A{-180, 180, 1}},
          {"material", A{0, 100, 1}},
          {"units", "scene units, degrees"}};
    if (op == "create" || op == "validate" || op == "apply" || op == "load") {
      O candidate = req["model"].toObject();
      int next = revision + 1;
      if (op == "apply") {
        if (model.empty())
          fail("EMPTY", "/op", "Create or load first");
        if (req["expectedRevision"].toInt(-1) != revision)
          fail("STALE", "/expectedRevision", "Inspect current revision");
        candidate = patch(model, req["changes"].toArray());
      }
      if (op == "load") {
        S name = filename(req["file"], op);
        QFile f(name);
        if (!f.open(QIODevice::ReadOnly) || f.size() > 262144)
          fail("READ", "/file", "Missing or too large");
        auto data = f.readAll();
        if (name.endsWith(".bfs")) {
          Project p;
          if (!p.decode(data))
            fail("FORMAT", "/file", "Invalid BFS 1");
          candidate = migrate(p);
        } else {
          auto root = QJsonDocument::fromJson(data).object();
          if (root["format"] != "BFS4")
            fail("FORMAT", "/file", "Invalid BFS4");
          next = std::max(next,
                          number(root["revision"], "/revision", 1, 2000000000));
          candidate = root["model"].toObject();
        }
      }
      auto c = compileModel(candidate);
      auto result = describe(c);
      if (op != "validate") {
        model = candidate;
        revision = next;
      }
      return result;
    }
    if (model.empty())
      fail("EMPTY", "/op", "Create or load first");
    auto c = compileModel(model);
    if (op == "inspect") {
      auto result = describe(c);
      result["model"] = model;
      return result;
    }
    S name = filename(req["file"], op);
    QByteArray data;
    if (op == "render") {
      if (req.contains("options") && !req["options"].isObject())
        fail("TYPE", "/options", "Expected object");
      O opts = req["options"].toObject();
      fields(opts, "/options",
             {"width", "height", "view", "yaw", "pitch", "fov", "light",
              "background"},
             false);
      auto get = [&](S key, int def, int lo, int hi) {
        return opts.contains(key) ? number(opts[key], "/options/" + key, lo, hi)
                                  : def;
      };
      Camera camera;
      camera.width = get("width", 960, 32, 2048);
      camera.height = get("height", 720, 32, 2048);
      S view = opts.contains("view") ? opts["view"].toString() : "front";
      if (!QStringList{"front", "side", "top", "perspective"}.contains(view))
        fail("VIEW", "/options/view",
             "Expected front, side, top or perspective");
      camera.perspective = view == "perspective";
      camera.yaw = get("yaw",
                       camera.perspective ? 30
                       : view == "side"   ? 90
                                          : 0,
                       -180, 180);
      camera.pitch = get("pitch",
                         camera.perspective ? 20
                         : view == "top"    ? 90
                                            : 0,
                         -90, 90);
      camera.fov = get("fov", 40, 15, 100);
      camera.light = get("light", 100, 0, 200);
      if (opts.contains("background") && opts["background"] != "transparent") {
        auto bg = opts["background"].toString();
        if (bg.size() != 7 || !bg.startsWith('#') || !QColor(bg).isValid())
          fail("COLOR", "/options/background",
               "Expected transparent or #RRGGBB");
        camera.background = QColor(bg);
      }
      Body body;
      body.build(c.project);
      QBuffer buffer(&data);
      buffer.open(QIODevice::WriteOnly);
      if (!render(snapshot(c.project, body), camera).save(&buffer, "PNG"))
        fail("PNG", "/file", "Image encoding failed");
    } else if (op == "save")
      data =
          QJsonDocument(
              O{{"format", "BFS4"}, {"revision", revision}, {"model", model}})
              .toJson();
    else if (name.endsWith(".obj")) {
      Body b;
      b.build(c.project);
      data = b.obj();
    } else
      data = c.project.encode();
    if (QFileInfo::exists(name))
      fail("EXISTS", "/file", "Choose an unused filename");
    QSaveFile f(name);
    if (!f.open(QIODevice::WriteOnly) || f.write(data) != data.size() ||
        !f.commit())
      fail("WRITE", "/file", "Save failed");
    return {{"file", name}, {"bytes", data.size()}};
  }

public:
  O run(QByteArray line) {
    auto doc = QJsonDocument::fromJson(line);
    auto req = doc.object();
    O reply{{"apiVersion", 1},
            {"requestId", req.value("requestId")},
            {"revision", revision},
            {"ok", false}};
    try {
      if (!doc.isObject())
        fail("JSON", "", "Expected one JSON object per line");
      S id = ident(req["requestId"], "/requestId");
      if (cache.contains(id)) {
        auto &old = cache[id];
        if (old.first != req)
          fail("CONFLICT", "/requestId",
               "Request ID reused with different input");
        return old.second;
      }
      try {
        reply["result"] = execute(req);
        reply["ok"] = true;
        reply["revision"] = revision;
      } catch (O err) {
        reply["error"] = err;
      }
      cache[id] = {req, reply};
      fifo.enqueue(id);
      if (fifo.size() > 128)
        cache.remove(fifo.dequeue());
    } catch (O err) {
      reply["error"] = err;
    }
    return reply;
  }
};
int main() {
  Session session;
  std::string line;
  while (std::getline(std::cin, line)) {
    auto reply = session.run(
        line.size() > 262144 ? QByteArray() : QByteArray::fromStdString(line));
    std::cout << QJsonDocument(reply).toJson(QJsonDocument::Compact).constData()
              << std::endl;
  }
}
