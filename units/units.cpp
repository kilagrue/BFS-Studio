#include "units.h"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>
namespace bfs::units {
namespace {
struct Spec {
  const char *name;
  const char *family;
  int count;
  const char *extra;
};
constexpr Spec specs[] = {{"link", "bone", 2, ""},
                          {"slider", "bone", 1, "origin axis"},
                          {"hinge", "bone", 1, "rotation"},
                          {"ball", "bone", 1, "rotationA rotationB"},
                          {"rigidTet", "bone", 4, "density"},
                          {"rigidHex", "bone", 8, "density"},
                          {"softTet", "flesh", 4, "bone density"},
                          {"softHex", "flesh", 8, "bone density"},
                          {"triangle", "skin", 3, "flesh"},
                          {"quad", "skin", 4, "flesh"},
                          {"strand", "hair", 1, "curve"},
                          {"shell", "hair", 0, "strand outer inner density"}};
const Spec &spec(Kind k) { return specs[int(k)]; }
[[noreturn]] void bad(S id, S field, S message) {
  throw O{{"id", id}, {"field", field}, {"message", message}};
}
void keys(O obj, S id, QStringList allowed) {
  for (const auto &k : obj.keys())
    if (!allowed.contains(k))
      bad(id, k, "unexpected field");
  for (const auto &k : allowed)
    if (!obj.contains(k))
      bad(id, k, "missing field");
}
double scalar(J v, S id, S field, double min, double max) {
  double d = v.toDouble(NAN);
  if (!std::isfinite(d) || d < min || d > max)
    bad(id, field, "number outside supported range");
  return d;
}
Vec vec(J v, S id, S field) {
  A a = v.toArray();
  if (a.size() != 3)
    bad(id, field, "expected three coordinates");
  return {float(scalar(a[0], id, field, -1e6, 1e6)),
          float(scalar(a[1], id, field, -1e6, 1e6)),
          float(scalar(a[2], id, field, -1e6, 1e6))};
}
double det(Vec a, Vec b, Vec c) {
  return double(a.x()) * (double(b.y()) * c.z() - double(b.z()) * c.y()) +
         double(a.y()) * (double(b.z()) * c.x() - double(b.x()) * c.z()) +
         double(a.z()) * (double(b.x()) * c.y() - double(b.y()) * c.x());
}
using FaceIDs = QStringList;
std::vector<FaceIDs> faces(const QStringList &v) {
  if (v.size() == 4)
    return {{v[0], v[2], v[1]},
            {v[0], v[1], v[3]},
            {v[1], v[2], v[3]},
            {v[2], v[0], v[3]}};
  std::vector<FaceIDs> out{{v[0], v[3], v[2], v[1]}, {v[4], v[5], v[6], v[7]}};
  for (int i = 0; i < 4; ++i) {
    int j = (i + 1) % 4;
    out.push_back({v[i], v[j], v[j + 4], v[i + 4]});
  }
  return out;
}
FaceIDs sorted(FaceIDs f) {
  f.sort();
  return f;
}
bool cyclic(const FaceIDs &f, const FaceIDs &g) {
  if (f.size() != g.size())
    return false;
  for (int i = 0; i < f.size(); ++i)
    if (f[i] != g[(i + g.indexOf(f[0]) + g.size()) % g.size()])
      return false;
  return true;
}
// Strict first edition: positive orientation, convex cells, planar quads.
double volume(const Model &m, const Cell &c, S id) {
  auto pos = [&](S i) { return m.points.at(i); };
  double sum = 0;
  for (auto face : faces(c.points)) {
    for (int j = 0; j < face.size(); ++j) {
      Vec o = pos(face[j]), u = pos(face[(j + 1) % face.size()]) - o,
          v = pos(face[(j + 2) % face.size()]) - o;
      double area = Vec::crossProduct(u, v).length();
      if (area < 1e-8)
        bad(id, "points", "degenerate face");
      for (auto k : c.points) {
        double z = det(u, v, pos(k) - o) / area;
        if (face.contains(k) ? std::abs(z) > 1e-4 : z >= -1e-6)
          bad(id, "points", "inverted, flat, warped or non-convex cell");
      }
    }
    Vec base = pos(c.points[0]);
    for (int j = 1; j + 1 < face.size(); ++j)
      sum += det(pos(face[0]) - base, pos(face[j]) - base,
                 pos(face[j + 1]) - base) /
             6;
  }
  if (!(sum > 0))
    bad(id, "points", "non-positive volume");
  return sum;
}
} // namespace
Model Model::compile(O input) {
  QStringList expected = {"format", "points", "units"};
  if (input.contains("rig")) {
    expected << "rig";
    if (!input["rig"].isObject())
      bad("model", "rig", "expected object");
  }
  keys(input, "model", expected);
  if (input["format"] != "BFS-Units/1" || !input["points"].isObject() ||
      !input["units"].isObject())
    bad("model", "format", "expected BFS-Units/1 with point and unit maps");
  Model m;
  m.source = input;
  O pts = input["points"].toObject(), data = input["units"].toObject();
  for (auto id : pts.keys()) {
    if (id.trimmed().isEmpty())
      bad(id, "id", "empty point ID");
    m.points[id] = vec(pts[id], id, "point");
  }
  for (auto id : data.keys()) {
    if (id.trimmed().isEmpty() || pts.contains(id))
      bad(id, "id", "invalid or reused ID");
    O o = data[id].toObject();
    int n = 0;
    while (n < int(std::size(specs)) && o["type"] != specs[n].name)
      ++n;
    if (n == int(std::size(specs)))
      bad(id, "type", "unknown unit");
    auto &s = specs[n];
    Cell c{};
    c.kind = Kind(n);
    c.source = o;
    QStringList allowed = {"type"};
    if (s.count)
      allowed << "points";
    allowed += S(s.extra).split(' ', Qt::SkipEmptyParts);
    if ((c.kind == Kind::SoftTet || c.kind == Kind::SoftHex) &&
        o.contains("material")) {
      allowed << "material";
      auto m = o["material"].toObject();
      QStringList materialKeys{"frequencyHz", "dampingRatio"};
      if (m.contains("strainLimit")) {
        materialKeys << "strainLimit";
        scalar(m["strainLimit"], id, "material.strainLimit", .01, .95);
      }
      if (c.kind == Kind::SoftHex && m.contains("cornerFloor")) {
        materialKeys << "cornerFloor";
        scalar(m["cornerFloor"], id, "material.cornerFloor", .01, .95);
      }
      if (c.kind == Kind::SoftTet && m.contains("volumeLimit")) {
        materialKeys << "volumeLimit";
        scalar(m["volumeLimit"], id, "material.volumeLimit", .01, .95);
      }
      if (m.contains("youngPa") || m.contains("poisson")) {
        materialKeys << "youngPa" << "poisson";
        scalar(m["youngPa"], id, "material.youngPa", 1e-6, 1e12);
        scalar(m["poisson"], id, "material.poisson", -.999, .4999);
      }
      keys(m, id, materialKeys);
      scalar(m["frequencyHz"], id, "material.frequencyHz", 0.1, 60);
      scalar(m["dampingRatio"], id, "material.dampingRatio", 0, 4);
    }
    if (c.kind == Kind::SoftTet && o.contains("fiber")) {
      allowed << "fiber";
      auto fiber = o["fiber"].toObject();
      QStringList fields = {"axis", "strength"};
      if (fiber.contains("bundle")) {
        fields << "bundle" << "maxShortening";
        if (fiber["bundle"].toString().trimmed().isEmpty())
          bad(id, "fiber.bundle", "expected bundle ID");
        scalar(fiber["maxShortening"], id, "fiber.maxShortening", 0, 0.8);
      }
      keys(fiber, id, fields);
      if (vec(fiber["axis"], id, "fiber.axis").length() < 1e-5f)
        bad(id, "fiber.axis", "zero direction");
      scalar(fiber["strength"], id, "fiber.strength", 0, 1);
    }
    if ((c.kind == Kind::SoftHex || c.kind == Kind::SoftTet) &&
        o.contains("under"))
      allowed << "under";
    if (c.kind == Kind::SoftTet && o.contains("under") &&
        o.value("poolWithUnder").toBool())
      allowed << "poolWithUnder";
    if ((c.kind == Kind::SoftHex || c.kind == Kind::SoftTet) &&
        o.contains("secondBone") && !o.contains("under"))
      allowed << "secondBone";
    keys(o, id, allowed);
    A refs = o.value("points").toArray();
    if (refs.size() != s.count)
      bad(id, "points", "wrong number of connections");
    for (auto ref : refs) {
      S p = ref.toString();
      if (!pts.contains(p) || c.points.contains(p))
        bad(id, "points", "unknown or repeated point");
      c.points << p;
    }
    m.cells.emplace(id, c);
  }
  std::map<FaceIDs, int> incidence;
  std::map<FaceIDs, FaceIDs> outward;
  std::set<FaceIDs> solids, skins;
  for (auto &[id, c] : m.cells) {
    O o = c.source;
    auto p = [&](int k) { return m.points.at(c.points[k]); };
    auto host = [&](S key, S family) {
      c.host = o[key].toString();
      auto it = m.cells.find(c.host);
      if (it == m.cells.end() || S(spec(it->second.kind).family) != family)
        bad(id, key, "missing host or wrong family");
      return &it->second;
    };
    switch (c.kind) {
    case Kind::Link:
      if ((p(0) - p(1)).length() < 1e-6)
        bad(id, "points", "zero length link");
      break;
    case Kind::Slider: {
      Vec axis = vec(o["axis"], id, "axis");
      if (axis.length() < 1e-6)
        bad(id, "axis", "zero line direction");
      if (Vec::crossProduct(p(0) - vec(o["origin"], id, "origin"),
                            axis.normalized())
              .length() > 1e-4)
        bad(id, "points", "slider point off line");
      break;
    }
    case Kind::Hinge:
      vec(o["rotation"], id, "rotation");
      break;
    case Kind::Ball:
      vec(o["rotationA"], id, "rotationA");
      vec(o["rotationB"], id, "rotationB");
      break;
    case Kind::SoftTet:
    case Kind::SoftHex: {
      const auto *bone = host("bone", "bone");
      if (o.contains("secondBone")) {
        auto other = m.cells.find(o["secondBone"].toString());
        auto rigid = [](Kind k) {
          return k == Kind::Link || k == Kind::RigidTet || k == Kind::RigidHex;
        };
        if (other == m.cells.end() || !rigid(other->second.kind) ||
            !rigid(bone->kind))
          bad(id, "secondBone", "expected two rigid bodies or links");
        bool first = false, second = false;
        for (auto key : c.points) {
          bool a = bone->points.contains(key),
               b = other->second.points.contains(key);
          first |= a && !b;
          second |= b && !a;
        }
        if (!first || !second)
          bad(id, "secondBone", "each end needs a distinct attachment");
      }
      bool attached = false;
      for (auto v : c.points)
        attached |= bone->points.contains(v);
      if (o.contains("under")) {
        auto it = m.cells.find(o["under"].toString());
        if (it == m.cells.end() || it->second.kind != c.kind ||
            it->second.source.value("bone") != o.value("bone"))
          bad(id, "under", "expected same cell type and bone");
        auto &lower = it->second.points;
        if (c.kind == Kind::SoftHex) {
          if (!cyclic(c.points.mid(0, 4), lower.mid(4, 4)))
            bad(id, "under", "expected matching top face");
        } else {
          int common = 0;
          for (auto key : c.points)
            common += lower.contains(key);
          if (common != 3)
            bad(id, "under", "expected shared triangular face");
        }
      } else if (!attached)
        bad(id, "bone", "expected shared attachment point");

      [[fallthrough]];
    }
    case Kind::RigidTet:
    case Kind::RigidHex:
      if (!solids.insert(sorted(c.points)).second)
        bad(id, "points", "duplicate solid");
      c.volume = volume(m, c, id);
      for (auto face : faces(c.points)) {
        auto key = sorted(face);
        if (++incidence[key] > 2)
          bad(id, "points", "non-manifold shared face");
        if (incidence[key] == 1)
          outward[key] = face;
        else {
          std::reverse(face.begin(), face.end());
          if (!cyclic(face, outward[key]))
            bad(id, "points", "shared face winding conflict");
        }
      }
      break;
    case Kind::Triangle:
    case Kind::Quad: {
      auto target = host("flesh", "flesh");
      bool ok = false;
      for (auto f : faces(target->points))
        if (cyclic(c.points, f))
          ok = true;
      if (!ok || !skins.insert(sorted(c.points)).second)
        bad(id, "points", "expected unique outward flesh face");
      break;
    }
    case Kind::Strand: {
      Vec last = p(0);
      auto curve = o["curve"].toArray();
      if (curve.isEmpty())
        bad(id, "curve", "empty curve");
      for (auto item : curve) {
        Vec next = vec(item, id, "curve");
        if ((next - last).length() < 1e-6)
          bad(id, "curve", "zero segment");
        last = next;
      }
      break;
    }
    case Kind::Shell: {
      auto strand = host("strand", "hair");
      if (strand->kind != Kind::Strand)
        bad(id, "strand", "expected strand");
      Vec last = m.points.at(strand->points[0]);
      double length = 0;
      for (auto item : strand->source.value("curve").toArray()) {
        Vec next = vec(item, c.host, "curve");
        length += (next - last).length();
        last = next;
      }
      double outer = scalar(o["outer"], id, "outer", 1e-8, 1e6),
             inner = scalar(o["inner"], id, "inner", 0, 1e6);
      if (inner >= outer)
        bad(id, "inner", "inner radius must be smaller");
      c.volume = std::numbers::pi * (outer - inner) * (outer + inner) * length;
      break;
    }
    }
    if (c.volume > 0)
      c.mass = c.volume * scalar(o["density"], id, "density", 1e-9, 1e9) * 1e-9;
  }
  for (auto &[id, c] : m.cells)
    if (S(spec(c.kind).family) == "skin" && incidence[sorted(c.points)] != 1)
      bad(id, "points", "internal face");
  // Each supported column must terminate at a directly anchored cell.
  std::set<S> anchored;
  for (auto &[id, c] : m.cells)
    if (c.source.contains("under")) {
      std::set<S> path;
      S key = id;
      while (!anchored.count(key) && m.cells.at(key).source.contains("under")) {
        if (!path.insert(key).second)
          bad(id, "under", "cyclic tissue support");
        key = m.cells.at(key).source.value("under").toString();
      }
      anchored.insert(path.begin(), path.end());
    }
  if (input.contains("rig"))
    m.pose({});
  return m;
}
O catalog() {
  A types;
  for (auto &s : specs) {
    auto extra = S(s.extra).split(' ', Qt::SkipEmptyParts);
    types.append(O{{"type", s.name},
                   {"family", s.family},
                   {"points", s.count},
                   {"parameters", A::fromStringList(extra)},
                   {"massive", extra.contains("density")}});
  }
  return {{"types", types}, {"optionalSoftHexMaterial", O{{"cornerFloor", A{.01, .95}}}},
          {"optionalFleshMaterial",
           O{{"frequencyHz", A{0.1, 60}}, {"dampingRatio", A{0, 4}}, {"strainLimit", A{.01, .95}}}}};
}
std::vector<QStringList> boundary(const QStringList &v) { return faces(v); }
O Model::probe(S id) const {
  if (!id.isEmpty() && !cells.count(id))
    bad(id, "id", "unknown unit");
  O reports, counts;
  double total = 0, vol = 0;
  for (const auto &[key, c] : cells) {
    const auto &s = spec(c.kind);
    if (!id.isEmpty() && id != key)
      continue;
    reports[key] = O{{"family", s.family},
                     {"unit", c.source},
                     {"massKg", c.mass},
                     {"volumeMM3", c.volume}};
    if (c.kind == Kind::RigidTet || c.kind == Kind::RigidHex) {
      auto row = reports.value(key).toObject();
      row["massProperties"] = massProperties(c);
      reports[key] = row;
    }
    counts[s.family] = counts.value(s.family).toInt() + 1;
    total += c.mass;
    vol += c.volume;
  }
  return {{"units", reports},
          {"counts", counts},
          {"massKg", total},
          {"volumeMM3", vol}};
}
} // namespace bfs::units
