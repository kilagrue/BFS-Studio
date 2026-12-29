#include "compile.h"
#include "face.h"
#include "limbs.h"
#include "pose.h"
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
namespace {
std::vector<Stroke> strokes(J value, S path) {
  auto list = value.toArray();
  if (list.empty() || list.size() > 32)
    fail("COUNT", path, "Expected 1..32 strokes");
  std::vector<Stroke> result;
  for (auto v : list) {
    auto o = v.toObject();
    S p = path + "/" + S::number(result.size());
    fields(o, p, {"at", "angle", "width", "arc", "amount"});
    result.push_back({number(o["at"], p + "/at", 10, 90),
                      number(o["angle"], p + "/angle", -180, 180),
                      number(o["width"], p + "/width", 13, 100),
                      number(o["arc"], p + "/arc", 20, 180),
                      number(o["amount"], p + "/amount", -45, 55)});
  }
  return result;
}
O strokeJson(Stroke s) {
  return {{"at", s.at},
          {"angle", s.angle},
          {"width", s.width},
          {"arc", s.arc},
          {"amount", s.amount}};
}
void mirrorSculpt(A &items, const O &source, O &props, S path) {
  S bone = source["bone"].toString();
  bool left = bone.endsWith("_L"), right = bone.endsWith("_R");
  bool paired = left || right;
  if (!paired &&
      !QStringList{"pelvis", "spine", "chest", "neck", "head"}.contains(bone))
    fail("MIRROR", path, "Expected a central humanoid bone or _L/_R pair");
  A reflected;
  auto value = props["sculpt"];
  if (!value.isNull()) {
    for (auto s : strokes(value, path + "/set/sculpt")) {
      if (!paired && std::abs(s.angle) == 90)
        continue;
      s.angle = s.angle >= 0 ? 180 - s.angle : -180 - s.angle;
      reflected.append(strokeJson(s));
    }
  }
  if (!paired) {
    if (!value.isNull()) {
      auto all = value.toArray();
      for (auto v : reflected)
        all.append(v);
      props["sculpt"] = all;
    }
    return;
  }
  S other = bone.left(bone.size() - 2) + (left ? "_R" : "_L");
  for (int i = 0; i < items.size(); i++) {
    auto target = items[i].toObject();
    if (target["bone"] != other)
      continue;
    if (value.isNull())
      target.remove("sculpt");
    else
      target["sculpt"] = reflected;
    items[i] = target;
    return;
  }
  fail("REFERENCE", path + "/mirror", "Missing paired flesh");
}
} // namespace
Compiled compileModel(O model) {
  auto requiredModel = model;
  requiredModel.remove("face");
  requiredModel.remove("hands");
  int sides = 12;
  if (requiredModel.contains("sides")) {
    sides = requiredModel.take("sides").toInt();
    if (sides != 12 && sides != 24 && sides != 36)
      fail("RANGE", "/model/sides", "Expected 12, 24 or 36 samples per ring");
  }
  fields(requiredModel, "/model", {"id", "bones", "flesh", "skins"});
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
        auto base = o;
        base.remove("pose");
        base.remove("offset");
        fields(base, path, {"id", "parent", "length", "bendDeg", "yawDeg"});
        bones[id] = o;
        pending << id;
      } else {
        bool meat = layer == "flesh";
        S ref = meat ? "bone" : "flesh";
        if (meat) {
          auto required = o;
          required.remove("muscle");
          required.remove("bundles");
          required.remove("profile");
          required.remove("pins");
          required.remove("contour");
          required.remove("sculpt");
          fields(required, path,
                 {"id", "bone", "radius", "stiffness", "damping"});
        } else {
          auto required = o;
          required.remove("texture");
          fields(required, path, {"id", "flesh", "color"});
        }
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
  out.project.sides = sides;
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
      auto &added = out.project.bones.back();
      if (b.contains("pose"))
        added.pose = quaternion(b["pose"], path + "/pose");
      if (b.contains("offset")) {
        if (parent >= 0)
          fail("ROOT", path + "/offset", "Translation is root only");
        added.offset = vector3(b["offset"], path + "/offset");
      }
      added.boneId = id;
      added.fleshId = fid;
      if (f.contains("sculpt"))
        added.sculpt = strokes(f["sculpt"], fp + "/sculpt");
      if (f.contains("bundles")) {
        S path = fp + "/bundles";
        if (f.contains("muscle"))
          fail("MUSCLE", path, "Choose muscle or bundles");
        auto list = f["bundles"].toArray();
        if (list.empty() || list.size() > 8)
          fail("COUNT", path, "Expected 1..8 bundles");
        QSet<S> names;
        for (auto value : list) {
          O m = value.toObject();
          S mp = path + "/" + S::number(added.bundles.size());
          Bundle unit;
          if (m.contains("attachment")) {
            auto a = m.take("attachment").toObject();
            S ap = mp + "/attachment";
            fields(a, ap, {"child", "origin", "insertion"});
            unit.child = ident(a["child"], ap + "/child");
            if (!bones.contains(unit.child) ||
                bones.value(unit.child)["parent"] != id)
              fail("REFERENCE", ap + "/child", "Expected a direct child");
            unit.origin = number(a["origin"], ap + "/origin", 0, 90);
            unit.insertion = number(a["insertion"], ap + "/insertion", 10, 100);
          }
          fields(m, mp, {"id", "gain", "peak", "tone", "direction", "bias"});
          unit.id = ident(m["id"], mp + "/id");
          if (names.contains(unit.id))
            fail("DUPLICATE", mp + "/id", "Duplicate bundle");
          names.insert(unit.id);
          unit.gain = number(m["gain"], mp + "/gain", 0, 35);
          unit.peak = number(m["peak"], mp + "/peak", 38, 62);
          unit.tone = number(m["tone"], mp + "/tone", 0, 100);
          unit.direction = number(m["direction"], mp + "/direction", -180, 180);
          unit.bias = number(m["bias"], mp + "/bias", 0, 100);
          added.bundles.push_back(unit);
        }
      }
      if (f.contains("muscle")) {
        S mp = fp + "/muscle";
        auto m = f["muscle"].toObject();
        if (m.contains("direction"))
          added.muscleDirection =
              number(m.take("direction"), mp + "/direction", -180, 180);
        if (m.contains("bias"))
          added.muscleBias = number(m.take("bias"), mp + "/bias", 0, 100);
        fields(m, mp, {"gain", "peak", "tone"});
        added.muscleGain = number(m["gain"], mp + "/gain", 0, 35);
        added.musclePeak = number(m["peak"], mp + "/peak", 38, 62);
        added.muscleTone = number(m["tone"], mp + "/tone", 0, 100);
      }
      added.skinId = s["id"].toString();
      if (s.contains("texture")) {
        S tp = paths[added.skinId] + "/texture";
        auto tx = s["texture"].toObject();
        fields(tx, tp, {"file", "opacity"}, false);
        static const QRegularExpression png(R"(\A[A-Za-z0-9_-]{1,80}\.png\z)");
        added.textureFile = tx["file"].toString();
        if (!png.match(added.textureFile).hasMatch())
          fail("TEXTURE", tp + "/file", "Expected local PNG basename");
        if (tx.contains("opacity"))
          added.textureOpacity = number(tx["opacity"], tp + "/opacity", 0, 100);
      }
      if (f.contains("contour")) {
        auto rings = f["contour"].toArray();
        if (rings.size() != 9)
          fail("COUNT", fp + "/contour", "Expected nine rings");
        for (int r = 0; r < 9; r++) {
          auto pair = rings[r].toArray();
          S path = fp + "/contour/" + S::number(r);
          if (pair.size() != 2)
            fail("COUNT", path, "Expected two radius percentages");
          for (int k = 0; k < 2; k++)
            added.contour[r][k] =
                number(pair[k], path + "/" + S::number(k), 10, 200);
        }
      }
      if (f.contains("pins"))
        added.pins = number(f["pins"], fp + "/pins", 0, 31);
      if (f.contains("profile")) {
        auto values = f["profile"].toArray();
        if (values.size() != 5)
          fail("COUNT", fp + "/profile", "Expected five percentages");
        for (int j = 0; j < 5; j++)
          added.profile[j] =
              number(values[j], fp + "/profile/" + S::number(j), 50, 150);
      }
      out.order << id;
      pending.removeOne(id);
    }
    if (before == pending.size())
      fail("CYCLE", paths[pending.first()] + "/parent", "Cyclic ancestry");
  }
  if (model.contains("face")) {
    if (!out.order.contains("head"))
      fail("FACE", "/model/face", "Expected head bone");
    validateFace(model["face"], "/model/face");
    out.project.face = model.value("face");
  }
  if (model.contains("hands")) {
    validateHands(model.value("hands"), out.order);
    out.project.hands = model.value("hands");
  }
  out.project.modelId = model["id"].toString();
  return out;
}
} // namespace bfs

namespace bfs {
O migrate(Project p) {
  A bones, flesh, skins;
  for (int i = 0; i < int(p.bones.size()); i++) {
    auto &b = p.bones[i];
    if (b.boneId.isEmpty()) {
      auto suffix = S::number(i);
      b.boneId = "b" + suffix;
      b.fleshId = "f" + suffix;
      b.skinId = "s" + suffix;
    }
    bones.append(
        O{{"id", b.boneId},
          {"parent", b.parent < 0 ? J(J::Null) : J(p.bones[b.parent].boneId)},
          {"length", b.length / 10.},
          {"bendDeg", b.bend},
          {"yawDeg", b.twist}});
    auto joint = bones.last().toObject();
    if (!b.pose.isIdentity())
      joint["pose"] = xyzw(b.pose);
    if (!b.offset.isNull())
      joint["offset"] = xyz(b.offset);
    bones[i] = joint;
    O f{{"id", b.fleshId},
        {"bone", b.boneId},
        {"radius", b.radius / 10.},
        {"stiffness", b.stiffness},
        {"damping", b.damping}};
    if (!b.sculpt.empty()) {
      A a;
      for (auto stroke : b.sculpt)
        a.append(strokeJson(stroke));
      f["sculpt"] = a;
    }
    if (!b.bundles.empty()) {
      A list;
      for (auto &u : b.bundles) {
        O item{{"id", u.id},     {"gain", u.gain},           {"peak", u.peak},
               {"tone", u.tone}, {"direction", u.direction}, {"bias", u.bias}};
        if (!u.child.isEmpty())
          item["attachment"] = O{{"child", u.child},
                                 {"origin", u.origin},
                                 {"insertion", u.insertion}};
        list.append(item);
      }
      f["bundles"] = list;
    }
    if (b.muscleGain >= 0) {
      O m{{"gain", b.muscleGain},
          {"peak", b.musclePeak},
          {"tone", b.muscleTone}};
      if (b.muscleDirection)
        m["direction"] = b.muscleDirection;
      if (b.muscleBias)
        m["bias"] = b.muscleBias;
      f["muscle"] = m;
    }
    if (b.contour[0][0]) {
      A rings;
      for (auto pair : b.contour)
        rings.append(A{pair[0], pair[1]});
      f["contour"] = rings;
    }
    if (b.profile != Bone{}.profile) {
      A a;
      for (int v : b.profile)
        a.append(v);
      f["profile"] = a;
    }
    if (b.pins)
      f["pins"] = b.pins;
    flesh.append(f);
    O skin{{"id", b.skinId}, {"flesh", b.fleshId}, {"color", b.color}};
    if (!b.textureFile.isEmpty())
      skin["texture"] =
          O{{"file", b.textureFile}, {"opacity", b.textureOpacity}};
    skins.append(skin);
  }
  O result{
      {"id", p.modelId}, {"bones", bones}, {"flesh", flesh}, {"skins", skins}};
  if (p.sides != 12)
    result["sides"] = p.sides;
  if (!p.face.isUndefined())
    result["face"] = p.face;
  if (!p.hands.isUndefined())
    result["hands"] = p.hands;
  return result;
}
O patch(O model, A edits) {
  if (edits.empty() || edits.size() > 256)
    fail("COUNT", "/changes", "Expected 1..256 changes");
  int i = 0;
  for (auto value : edits) {
    auto edit = value.toObject();
    S path = "/changes/" + S::number(i++);
    bool mirror = false;
    if (edit.contains("mirror")) {
      if (!edit["mirror"].isBool() || edit.contains("bundle"))
        fail("MIRROR", path + "/mirror",
             "Expected a boolean for a sculpt edit");
      mirror = edit.take("mirror").toBool();
    }
    S bundle;
    if (edit.contains("bundle"))
      bundle = ident(edit.take("bundle"), path + "/bundle");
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
        if (mirror) {
          if (layer != "flesh" || props.size() != 1 ||
              !props.contains("sculpt"))
            fail("MIRROR", path, "Mirror only supports sculpt");
          mirrorSculpt(items, item, props, path);
        }
        if (!bundle.isEmpty()) {
          auto units = item.value("bundles").toArray();
          fields(props, path + "/set",
                 {"gain", "peak", "direction", "bias", "tone", "attachment"},
                 false);
          for (int k = 0; k < units.size(); k++) {
            auto unit = units[k].toObject();
            if (unit["id"] != bundle)
              continue;
            for (auto field : props.keys()) {
              if (field == "attachment" && props[field].isNull())
                unit.remove(field);
              else
                unit[field] = props[field];
            }
            units[k] = unit;
            found = true;
            break;
          }
          if (!found)
            fail("REFERENCE", path + "/bundle", "Unknown bundle on this flesh");
          item["bundles"] = units;
          items[j] = item;
          model[layer] = items;
          break;
        }
        auto allowed = item.keys();
        if (layer == "bones")
          allowed << "pose" << "offset";
        if (layer == "flesh")
          allowed << "sculpt" << "bundles" << "muscle" << "profile" << "pins"
                  << "contour";
        if (layer == "skins")
          allowed << "texture";
        fields(props, path + "/set", allowed, false);
        for (auto key : props.keys())
          if (((layer == "skins" && key == "texture") ||
               (layer == "flesh" &&
                (key == "muscle" || key == "bundles" || key == "sculpt"))) &&
              props[key].isNull())
            item.remove(key);
          else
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
} // namespace bfs
