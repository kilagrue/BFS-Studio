#include "pose.h"
#include <QMatrix4x4>
#include <QtMath>
#include <cmath>
namespace bfs {
A xyz(Vec v) { return {v.x(), v.y(), v.z()}; }
A xyzw(QQuaternion q) { return {q.x(), q.y(), q.z(), q.scalar()}; }
static A components(J value, S path, int count, double limit) {
  auto a = value.toArray();
  if (a.size() != count)
    fail("VECTOR", path, S("Expected %1 components").arg(count));
  for (auto x : a)
    if (!x.isDouble() || !std::isfinite(x.toDouble()) ||
        std::abs(x.toDouble()) > limit)
      fail("RANGE", path,
           S("Expected finite components within ±%1").arg(limit));
  return a;
}
Vec vector3(J value, S path) {
  auto a = components(value, path, 3, 10000);
  return Vec(a[0].toDouble(), a[1].toDouble(), a[2].toDouble());
}
QQuaternion quaternion(J value, S path) {
  auto a = components(value, path, 4, 1);
  QQuaternion q(a[3].toDouble(), a[0].toDouble(), a[1].toDouble(),
                a[2].toDouble());
  if (std::abs(q.length() - 1) > .001f)
    fail("QUATERNION", path, "Expected unit quaternion [x,y,z,w]");
  return q.normalized();
}
O humanoid(J shape) {
  Project p;
  p.modelId = "humanoid";
  p.bones.clear();
  auto add = [&](S id, int parent, int length, int radius, int bend, S color,
                 int yaw = 0) {
    Bone b{parent, length, radius, bend, yaw, 65, 35, color};
    b.boneId = id;
    b.fleshId = id + "_volume";
    b.skinId = id + "_skin";
    p.bones.push_back(b);
    return int(p.bones.size()) - 1;
  };
  S blue = "#415788", dark = "#233452", gold = "#eb9849", teal = "#34b8b2",
    ivory = "#ffe3c0";
  int pelvis = add("pelvis", -1, 10, 11, 90, blue);
  int spine = add("spine", pelvis, 19, 10, 0, teal);
  int chest = add("chest", spine, 22, 12, 0, teal);
  int neck = add("neck", chest, 10, 4, 0, ivory);
  int head = add("head", neck, 21, 10, 0, ivory);
  for (int sign : {1, -1}) {
    S side = sign > 0 ? "_L" : "_R";
    int shoulder = add("clavicle" + side, chest, 16, 6, -sign * 90, teal);
    int arm = add("upperArm" + side, shoulder, 28, 5, -sign * 60, teal);
    int fore = add("forearm" + side, arm, 24, 4, -sign * 10, ivory);
    add("hand" + side, fore, 13, 4, -sign * 5, gold);
    int hip = add("hip" + side, pelvis, 10, 8, -sign * 90, blue);
    int thigh = add("thigh" + side, hip, 43, 8, -sign * 85, blue);
    int shin = add("shin" + side, thigh, 41, 6, -sign * 5, dark);
    add("foot" + side, shin, 19, 4, 0, gold, -90);
  }
  if (!shape.isUndefined()) {
    if (!shape.isObject())
      fail("TYPE", "/shape", "Expected an object");
    auto o = shape.toObject();
    fields(o, "/shape",
           {"shoulders", "chest", "waist", "hips", "depth", "arms", "legs",
            "torso", "footWidth"},
           false);
    auto ratio = [&](S key) {
      return o.contains(key) ? number(o[key], "/shape/" + key, 80, 120) * .01
                             : 1.;
    };
    double shoulder = ratio("shoulders"), bust = ratio("chest"),
           waist = ratio("waist"), hips = ratio("hips"), depth = ratio("depth"),
           arms = ratio("arms"), legs = ratio("legs"), torso = ratio("torso");
    // Width and depth in world units, from the proximal to the distal ring.
    auto contour = [&](int i, std::array<double, 9> w,
                       std::array<double, 9> d) {
      auto &b = p.bones[i];
      for (int r = 0; r < 9; r++)
        b.contour[r] = {qRound(1000 * w[r] / b.radius),
                        qRound(1000 * d[r] * depth / b.radius)};
    };
    double hip = 1.38 * hips, mid = 1.03 * waist, rib = 1.26 * bust,
           top = 1.62 * shoulder;
    contour(pelvis,
            {hip * .72, hip * .84, hip * .92, hip * .98, hip, hip, hip * .99,
             hip * .98, hip * .97},
            {.65, .79, .88, .93, .95, .96, .96, .95, .94});
    contour(spine,
            {hip * .97, hip * .94, hip * .82 + mid * .1, hip * .45 + mid * .5,
             mid, mid, mid * .8 + rib * .2, mid * .4 + rib * .6, rib},
            {.94, .91, .86, .81, .78, .78, .8, .84, .87});
    contour(chest,
            {rib, rib * 1.05, rib * 1.1, rib * 1.14, rib * 1.16, rib * 1.16,
             rib * .65 + top * .35, top * .92, top * .80},
            {.87, .91, .96, 1, 1.03, 1.02, .96, .83, .65});
    contour(head, {.42, .62, .76, .83, .86, .86, .8, .65, .3},
            {.55, .8, .93, 1, 1.02, 1, .94, .76, .35});
    for (auto &b : p.bones) {
      auto id = b.boneId.section('_', 0, 0);
      if (id == "foot" && o.contains("footWidth")) {
        constexpr int widths[] = {72, 90, 87, 78, 93, 113, 121, 108, 61};
        constexpr int heights[] = {68, 80, 76, 63, 64, 76, 80, 75, 46};
        for (int r = 0; r < 9; r++)
          b.contour[r] = {qRound(widths[r] * ratio("footWidth")), heights[r]};
      }
      double scale = 1;
      if (id == "clavicle")
        scale = shoulder;
      if (id == "hip")
        scale = hips;
      if (id == "upperArm" || id == "forearm")
        scale = arms;
      if (id == "thigh" || id == "shin")
        scale = legs;
      if (id == "spine" || id == "chest")
        scale = torso;
      b.length = qRound(b.length * scale);
    }
  }
  return migrate(p);
}
O poseEdit(O model, O req) {
  auto items = model["bones"].toArray();
  auto edits = req["rotations"].toObject();
  bool reset = req["op"] == "pose.reset";
  if (!reset && (!req["rotations"].isObject() ||
                 (edits.empty() && !req.contains("offset"))))
    fail("EMPTY", "/rotations", "Provide rotations or root offset");
  for (int i = 0; i < items.size(); i++) {
    auto b = items[i].toObject();
    auto id = b["id"].toString();
    if (reset) {
      b.remove("pose");
      b.remove("offset");
    } else {
      if (b["parent"].isNull() && req.contains("offset"))
        b["offset"] = xyz(vector3(req["offset"], "/offset"));
      if (edits.contains(id)) {
        auto entry = edits.take(id);
        auto path = "/rotations/" + id;
        if (entry.toArray().size() == 4)
          b["pose"] = xyzw(quaternion(entry, path));
        else {
          auto a = components(entry, path, 3, 360);
          b["pose"] =
              xyzw(QQuaternion::fromEulerAngles(
                       a[0].toDouble(), a[1].toDouble(), a[2].toDouble())
                       .normalized());
        }
      }
    }
    items[i] = b;
  }
  if (!edits.empty())
    fail("REFERENCE", "/rotations/" + edits.keys().first(), "Unknown bone");
  model["bones"] = items;
  return model;
}
A poseMatrix(Vec origin, QQuaternion q) {
  QMatrix4x4 m;
  m.translate(origin);
  m.rotate(q);
  A rows;
  for (int i = 0; i < 4; i++)
    rows.append(J(A{m(i, 0), m(i, 1), m(i, 2), m(i, 3)}));
  return rows;
}
O samplePose(const Compiled &c, O req) {
  Body body;
  body.build(c.project);
  auto &bones = c.project.bones;
  auto index = [&](J id, S path) {
    int i = c.order.indexOf(id.toString());
    if (i < 0)
      fail("REFERENCE", path, "Unknown bone");
    return i;
  };
  auto dir = [&](int i) { return body.rotations[i] * Vec(1, 0, 0); };
  A results;
  if (req["op"] == "probe.read") {
    auto probes = req["probes"].toArray();
    if (probes.empty() || probes.size() > 256)
      fail("COUNT", "/probes", "Expected 1..256 probes");
    for (auto value : probes) {
      auto p = value.toObject();
      S path = "/probes/" + S::number(results.size()),
        type = p["type"].toString();
      QStringList keys = {"bone", "type"};
      if (type == "distance" || type == "angle")
        keys << "other";
      else if (type != "start" && type != "end" && type != "direction" &&
               type != "lengthError")
        fail("TYPE", path + "/type", "Unsupported probe");
      fields(p, path, keys);
      int i = index(p["bone"], path + "/bone");
      J result;
      if (type == "start")
        result = xyz(body.anchors[i]);
      else if (type == "end")
        result = xyz(body.tips[i]);
      else if (type == "direction")
        result = xyz(dir(i));
      else if (type == "lengthError")
        result = std::abs((body.tips[i] - body.anchors[i]).length() -
                          .1f * bones[i].length);
      else {
        int k = index(p["other"], path + "/other");
        if (type == "distance")
          result = (body.tips[i] - body.tips[k]).length();
        else
          result = qRadiansToDegrees(std::acos(
              std::clamp(Vec::dotProduct(dir(i), dir(k)), -1.f, 1.f)));
      }
      p["value"] = result;
      results.append(p);
    }
    return {{"samples", results}};
  }
  A ids =
      req.contains("ids") ? req["ids"].toArray() : A::fromStringList(c.order);
  if (ids.empty() || ids.size() > 64)
    fail("COUNT", "/ids", "Expected 1..64 bone ids");
  for (auto id : ids) {
    int i = index(id, "/ids/" + S::number(results.size()));
    auto &b = bones[i];
    O row{{"id", id}};
    if (req["op"] == "pose.matrix") {
      Vec t = b.parent < 0 ? b.offset : Vec(.1f * bones[b.parent].length, 0, 0);
      row["local"] = poseMatrix(t, b.local());
      row["world"] = poseMatrix(body.anchors[i], body.rotations[i]);
    } else {
      row["pose"] = xyzw(b.pose);
      row["worldRotation"] = xyzw(body.rotations[i]);
      row["start"] = xyz(body.anchors[i]);
      row["end"] = xyz(body.tips[i]);
    }
    results.append(row);
  }
  return {{"bones", results}, {"offset", xyz(bones[0].offset)}};
}
} // namespace bfs
