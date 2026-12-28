#include "compile.h"
#include <QColor>
#include <QRegularExpression>
#include <QSet>
#include <cmath>
namespace bfs {
[[noreturn]] void fail(S code, S path, S message) {
  throw O{{"code", code}, {"path", path}, {"message", message}};
}
void fields(O obj, S path, QStringList keys, bool required) {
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
int number(J value, S path, int low, int high, int scale) {
  double n = value.toDouble(-10000) * scale;
  if (n < low || n > high || std::round(n) != n)
    fail("RANGE", path,
         S("Expected %1..%2 in steps of %3")
             .arg(double(low) / scale)
             .arg(double(high) / scale)
             .arg(1. / scale));
  return int(n);
}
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
} // namespace bfs
