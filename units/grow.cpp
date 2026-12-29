#include "units.h"
#include <cmath>

namespace bfs::units {
// Match by connectivity, not by coincidence in space.
O Model::attachments() const {
  std::map<QStringList, int> uses;
  for (auto &[id, c] : cells)
    if (c.volume > 0 && c.kind != Kind::Shell)
      for (auto f : boundary(c.points)) {
        f.sort();
        ++uses[f];
      }
  A available;
  for (auto &[id, c] : cells) {
    if (c.kind != Kind::RigidTet && c.kind != Kind::RigidHex)
      continue;
    int index = 0;
    for (auto f : boundary(c.points)) {
      auto key = f;
      key.sort();
      if (uses[key] == 1)
        available.append(
            O{{"bone", id}, {"face", index}, {"points", A::fromStringList(f)}});
      ++index;
    }
  }
  return {{"faces", available}};
}
// Emit regular BFS units into a candidate document. Session commits only
// after the same topology and material checks as a hand-built model.
O Model::grow(const O &req, O &report) const {
  S prefix = req.value("prefix").toString();
  auto fail = [&](S field, S message) {
    throw O{{"id", prefix}, {"field", field}, {"message", message}};
  };
  QStringList fields = {"op",      "revision", "prefix",   "faces",
                        "density", "material", "heightMM", "profile",
                        "layers",  "fill",     "fiber"};
  for (auto k : req.keys())
    if (!fields.contains(k))
      fail(k, "unexpected field");
  bool tet = req.contains("fill");
  if (tet && req.value("fill").toString() != "tet")
    fail("fill", "expected tet");
  A selection = req.value("faces").toArray();
  if (prefix.trimmed().isEmpty() || prefix.size() > 128)
    fail("prefix", "expected nonempty prefix up to 128 characters");
  if (selection.isEmpty() || selection.size() > 4096)
    fail("faces", "select 1 to 4096 rigid boundary faces");
  auto height = [&](J v) {
    double h = v.toDouble(-1);
    if (!(h > 0 && h <= 1e6))
      fail("heightMM", "expected positive thickness in mm");
    return float(h);
  };
  float base = height(req.value("heightMM"));
  if (req.contains("profile") && !req["profile"].isObject())
    fail("profile", "expected point to thickness map");
  O profile = req.value("profile").toObject();
  O out = source, pts = source["points"].toObject(),
    units = source["units"].toObject();
  int layers = req.contains("layers") ? req["layers"].toInt(-1) : 1;
  if (layers < 1 || layers > 32 ||
      selection.size() * layers * (tet ? 3 : 1) > 4096)
    fail("layers", "expected 1..32 layers and up to 4096 cells");
  A ids, byLayer;
  struct Patch {
    S bone;
    QStringList f;
    Vec normal;
  };
  std::vector<Patch> patches;
  O tips;
  std::map<S, Vec> normals;
  auto fresh = [&](S id) {
    if (pts.contains(id) || units.contains(id))
      fail("prefix", "generated ID already exists: " + id);
  };
  auto add = [&](Vec v) {
    S id = prefix + ".p" + S::number(pts.size() - points.size());
    fresh(id);
    pts[id] = A{v.x(), v.y(), v.z()};
    return id;
  };
  for (auto ref : selection) {
    O entry = ref.toObject();
    S bone = entry.value("bone").toString();
    int index = entry.value("face").toInt(-1);
    auto it = cells.find(bone);
    if (entry.size() != 2 || it == cells.end() ||
        (it->second.kind != Kind::RigidHex &&
         it->second.kind != Kind::RigidTet))
      fail("faces", "expected rigid bone and face index");
    auto faces = boundary(it->second.points);
    if (index < 0 || index >= int(faces.size()))
      fail("faces", "face index out of range");
    auto f = faces[index];
    auto a = points.at(f[0]), b = points.at(f[1]), c = points.at(f[2]);
    Vec n = Vec::crossProduct(b - a, c - a);
    if (!(n.length() > 0))
      fail("faces", "degenerate normal");
    n /= n.length();
    if (tet && f.size() != 3)
      fail("fill", "tet requires triangular bone faces");
    if (!tet && f.size() == 3 && layers > 1)
      fail("layers", "multiple layers require quadrilateral faces");
    patches.push_back({bone, f, n});
    if (tet || f.size() == 4)
      for (auto key : f)
        normals[key] += n;
  }
  for (auto &[key, n] : normals) {
    if (n.length() < 1e-5f)
      fail("faces", "opposing normals at " + key);
    n /= n.length();
  }
  A prior;
  for (int layer = 1; layer <= layers; ++layer) {
    O below = tips;
    tips = O{};
    A row;
    for (auto &[bone, f, n] : patches) {
      A refs;
      for (auto key : f)
        refs.append(layer == 1 ? J(key) : below.value(key));
      if (!tet && f.size() == 3) {
        Vec center;
        for (auto key : f)
          center += points.at(key);
        refs.append(add(center / 3 + n * base));
      } else
        for (auto key : f) {
          Vec direction = normals.at(key);
          if (Vec::dotProduct(direction, n) <= 1e-5f)
            fail("faces", "inward extrusion at " + key);
          if (!tips.contains(key)) {
            float h = profile.contains(key) ? height(profile.value(key)) : base;
            tips[key] = add(points.at(key) + direction * (h * layer / layers));
          }
          refs.append(tips.value(key));
        }
      auto appendCell = [&](A vertices, J support) {
        S id = prefix + ".c" + S::number(ids.size());
        fresh(id);
        O cell{{"type", vertices.size() == 4 ? "softTet" : "softHex"},
               {"bone", bone},
               {"points", vertices},
               {"density", req.value("density")}};
        for (auto k : {"material", "fiber"})
          if (req.contains(k))
            cell[k] = req.value(k);
        if (tet && row.size() % 3 != 0)
          cell["poolWithUnder"] = true;
        if (support.isString())
          cell["under"] = support;
        row.append(id);
        units[id] = cell;
        ids.append(id);
      };
      if (!tet) {
        appendCell(refs, layer > 1 ? prior.at(row.size()) : J());
        continue;
      }
      // Globally order the base vertices so adjacent wedges choose the
      // same diagonal on their shared side, regardless of face winding.
      QStringList ordered = f;
      ordered.sort();
      int a = f.indexOf(ordered[0]), b = f.indexOf(ordered[1]),
          c = f.indexOf(ordered[2]);
      bool reverse = (a + 1) % 3 != b;
      auto piece = [&](int i, int j, int k, int l, J support) {
        if (reverse)
          std::swap(i, j);
        appendCell(A{refs.at(i), refs.at(j), refs.at(k), refs.at(l)}, support);
      };
      piece(a, b, c, c + 3, layer > 1 ? prior.at(row.size() + 2) : J());
      piece(a, b, c + 3, b + 3, row.last());
      piece(a, a + 3, b + 3, c + 3, row.last());
    }
    prior = row;
    byLayer.append(row);
  }
  for (auto key : profile.keys())
    if (!tips.contains(key))
      fail("profile", "unknown extrusion corner: " + key);
  out["points"] = pts;
  out["units"] = units;
  report = {{"units", ids},
            {"byLayer", byLayer},
            {"newPoints", pts.size() - int(points.size())},
            {"outerPoints", tips}};
  return out;
}
} // namespace bfs::units
