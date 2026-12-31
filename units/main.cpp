#include "elastic.h"
#include <algorithm>
#include <set>
#include "units.h"
#include <QFile>
using namespace bfs::units;
namespace {
[[noreturn]] void error(S reason) { throw O{{"message", reason}}; }
// Connectivity is by point ID and complete edges, never by spatial proximity.
O skinTopology(const Model &model, const O &req) {
  std::set<S> selected;
  if (req.contains("faces")) {
    A ids = req.value("faces").toArray();
    if (ids.isEmpty())
      error("Expected nonempty skin face array");
    for (auto value : ids) {
      S id = value.toString();
      if (id.isEmpty() || !selected.insert(id).second)
        error("Expected unique skin IDs");
    }
  }
  using Edge = std::pair<S, S>;
  std::map<Edge, QStringList> edges;
  std::map<S, QStringList> graph;
  for (const auto &[id, cell] : model.cells) {
    if (cell.kind != Kind::Triangle && cell.kind != Kind::Quad)
      continue;
    if (!selected.empty() && !selected.count(id))
      continue;
    graph[id];
    const auto &p = cell.points;
    for (int i = 0; i < p.size(); ++i)
      edges[std::minmax(p[i], p[(i + 1) % p.size()])].append(id);
  }
  if (!selected.empty() && graph.size() != selected.size())
    error("Unknown or non-skin face");
  A boundary, multiple, components;
  for (const auto &[edge, ids] : edges) {
    if (ids.size() == 1)
      boundary.append(A{edge.first, edge.second});
    if (ids.size() > 2)
      multiple.append(A{edge.first, edge.second});
    for (int i = 1; i < ids.size(); ++i) {
      graph[ids.first()].append(ids[i]);
      graph[ids[i]].append(ids.first());
    }
  }
  std::set<S> visited;
  // Walk only simple boundary cycles. A junction has no unique continuation.
  std::map<S, QStringList> neighbors;
  for (auto value : boundary) {
    auto edge = value.toArray();
    S a = edge[0].toString(), b = edge[1].toString();
    neighbors[a].append(b);
    neighbors[b].append(a);
  }
  A loops, irregular;
  std::set<S> seen;
  for (const auto &[first, adjacent] : neighbors) {
    if (adjacent.size() != 2)
      irregular.append(first);
    if (!seen.insert(first).second)
      continue;
    QStringList vertices{first};
    bool simple = true;
    for (int i = 0; i < vertices.size(); ++i) {
      const auto &next = neighbors.at(vertices[i]);
      simple &= next.size() == 2;
      for (const S &v : next)
        if (seen.insert(v).second)
          vertices.append(v);
    }
    if (!simple)
      continue;
    QStringList ordered{first};
    S previous = first, current = adjacent.first();
    while (current != first) {
      ordered.append(current);
      const auto &next = neighbors.at(current);
      S following = next.first() == previous ? next.last() : next.first();
      previous = current;
      current = following;
    }
    loops.append(A::fromStringList(ordered));
  }
  for (const auto &entry : graph) {
    if (!visited.insert(entry.first).second)
      continue;
    QStringList group{entry.first};
    for (int i = 0; i < group.size(); ++i)
      for (const S &other : graph.at(group[i]))
        if (visited.insert(other).second)
          group.append(other);
    components.append(A::fromStringList(group));
  }
  return {{"components", components}, {"boundaryEdges", boundary},
          {"boundaryLoops", loops}, {"irregularBoundaryVertices", irregular},
          {"nonManifoldEdges", multiple}, {"edgeCount", int(edges.size())}};
}
S filename(O req) {
  S name = req["file"].toString();
  if (name.isEmpty() || name.contains('/') || name.contains('\\') ||
      !name.endsWith(".bfsu") || name.contains(QChar(0)))
    error("Use a local .bfsu filename");
  return name;
}
// Generate a proposal only. A normal revision-checked patch commits it.
O skinPlan(const Model &model, int revision) {
  auto key = [](QStringList ids) {
    std::sort(ids.begin(), ids.end());
    return ids;
  };
  std::map<QStringList, int> incidence;
  std::set<QStringList> covered;
  for (const auto &[id, c] : model.cells) {
    if (c.kind == Kind::Triangle || c.kind == Kind::Quad)
      covered.insert(key(c.points));
    if (c.kind == Kind::RigidHex || c.kind == Kind::RigidTet ||
        c.kind == Kind::SoftHex || c.kind == Kind::SoftTet)
      for (auto face : boundary(c.points))
        ++incidence[key(face)];
  }
  O add;
  int serial = 0;
  for (const auto &[id, c] : model.cells) {
    if (c.kind != Kind::SoftHex && c.kind != Kind::SoftTet)
      continue;
    for (auto face : boundary(c.points)) {
      auto f = key(face);
      if (incidence.at(f) != 1 || covered.count(f))
        continue;
      S name;
      do {
        name = "autoSkin" + S::number(++serial);
      } while (model.cells.count(name) || model.points.count(name));
      add[name] = O{{"type", face.size() == 3 ? "triangle" : "quad"},
                    {"flesh", id},
                    {"points", A::fromStringList(face)}};
    }
  }
  O result{{"covered", int(covered.size())}, {"missing", int(add.size())}};
  if (!add.isEmpty())
    result["patch"] = O{{"op", "patch"},
                        {"revision", revision},
                        {"changes", O{{"units", add}}}};
  return result;
}
// With no prefix the patch mirrors in place. Otherwise add an independent copy.
O mirrorPlan(const Model &model, const O &req, int revision) {
  for (auto k : req.keys())
    if (!QStringList{"op", "axis", "planeMM", "prefix", "requestId"}.contains(
            k))
      error("unexpected mirror field: " + k);
  int axis = QStringList{"x", "y", "z"}.indexOf(req.value("axis").toString());
  if (axis < 0 || (req.contains("planeMM") && !req.value("planeMM").isDouble()))
    error("expected axis x/y/z and optional numeric planeMM");
  double plane = req.value("planeMM").toDouble();
  S prefix = req.value("prefix").toString();
  if (req.contains("prefix") && prefix.trimmed().isEmpty())
    error("empty prefix");
  auto name = [&](S id) {
    S key = prefix + id;
    if (!prefix.isEmpty() &&
        (model.cells.count(key) || model.points.count(key)))
      error("ID conflict: " + key);
    return key;
  };
  auto reflect = [&](J v, bool position, bool axial = false) {
    A a = v.toArray();
    for (int i = 0; i < 3; ++i) {
      double value = a[i].toDouble();
      if (i == axis)
        value = (position ? 2 * plane : 0) - value;
      a[i] = axial ? -value : value;
    }
    return a;
  };
  O points, units, rig;
  auto source = model.source.value("points").toObject();
  for (auto id : source.keys())
    points[name(id)] = reflect(source.value(id), true);
  for (const auto &[id, c] : model.cells) {
    O u = c.source;
    if (u.contains("points")) {
      auto ids = c.points;
      // Preserve the bottom/top correspondence of layered hexes.
      if (c.kind == Kind::RigidHex || c.kind == Kind::SoftHex) {
        ids.swapItemsAt(1, 3);
        ids.swapItemsAt(5, 7);
      } else if (c.kind == Kind::RigidTet || c.kind == Kind::SoftTet)
        ids.swapItemsAt(1, 2);
      else if (c.kind == Kind::Triangle || c.kind == Kind::Quad)
        std::reverse(ids.begin() + 1, ids.end());
      for (auto &p : ids)
        p = prefix + p;
      u["points"] = A::fromStringList(ids);
    }
    for (S key : QStringList{"bone", "secondBone", "under", "flesh", "strand"})
      if (u.contains(key))
        u[key] = prefix + u.value(key).toString();
    for (S key : QStringList{"rotation", "rotationA", "rotationB"})
      if (u.contains(key))
        u[key] = reflect(u.value(key), false, true);
    if (c.kind == Kind::Slider) {
      u["axis"] = reflect(u.value("axis"), false);
      u["origin"] = reflect(u.value("origin"), true);
    }
    if (u.contains("fiber")) {
      auto f = u.value("fiber").toObject();
      f["axis"] = reflect(f.value("axis"), false);
      if (f.contains("bundle"))
        f["bundle"] = prefix + f.value("bundle").toString();
      u["fiber"] = f;
    }
    if (c.kind == Kind::Strand) {
      A curve;
      for (auto v : u.value("curve").toArray())
        curve.append(reflect(v, true));
      u["curve"] = curve;
    }
    units[name(id)] = u;
  }
  auto links = model.source.value("rig").toObject();
  for (auto id : links.keys()) {
    auto edge = links.value(id).toObject();
    for (S key : QStringList{"parent", "joint"})
      if (edge.value(key).isString())
        edge[key] = prefix + edge.value(key).toString();
    rig[name(id)] = edge;
  }
  O changes{{"points", points}, {"units", units}};
  if (!rig.isEmpty())
    changes["rig"] = rig;
  return {{"patch",
           O{{"op", "patch"}, {"revision", revision}, {"changes", changes}}}};
}
struct Session {
  Model current = Model::compile(
      {{"format", "BFS-Units/1"}, {"points", O{}}, {"units", O{}}});
  Motion motion;
  int revision = 0;
  O execute(O req) {
    S op = req["op"].toString();
    if (req.contains("activation") &&
        ((op != "deform" && op != "step" && op != "balance" && op != "drive" &&
          op != "driveChain") ||
         !req["activation"].isObject()))
      error("activation requires deform, balance, drive, driveChain or step "
            "and a bundle "
            "map");
    if (op == "rigidImpulse" || op == "rigidFlight" || op == "jointImpulse" || op == "jointFlight")
      return current.rigidImpulse(req);
    if (op == "elasticResponse" || op == "elasticFlight")
      return elasticResponse(current, req);
    if (op == "balance")
      return current.balance(req);
    if (op == "rigidContacts") {
      if (!req["controls"].isObject())
        error("expected controls");
      return {{"contacts",
               current.rigidContacts(current.pose(req["controls"].toObject())
                                         .value("points")
                                         .toObject())}};
    }
    if (op == "pose" || op == "deform") {
      if (!req["controls"].isObject())
        error("Expected controls");
      if (op == "deform")
        return current.deform(req["controls"].toObject(), nullptr, 0, 0, 0,
                              req.value("activation").toObject());
      return current.pose(req["controls"].toObject());
    }
    if (op == "mirrorPlan")
      return mirrorPlan(current, req, revision);
    if (op == "skinPlan")
      return skinPlan(current, revision);
    if (op == "skinTopology")
      return skinTopology(current, req);
    if (op == "attachments")
      return current.attachments();
    if (op == "catalog")
      return catalog();
    if (op == "query") {
      if (req.contains("id") && req["id"].toString().isEmpty())
        error("Expected unit ID");
      return current.probe(req["id"].toString());
    }
    if (op == "export")
      return {{"model", current.source}};
    if (op == "save") {
      S name = filename(req);
      QFile f(name);
      if (!f.open(QIODevice::WriteOnly | QIODevice::NewOnly))
        error("Cannot create file");
      auto bytes = QJsonDocument(current.source).toJson();
      if (f.write(bytes) != bytes.size() || !f.flush()) {
        f.remove();
        error("Write failed");
      }
      return {{"file", name}};
    }
    if (req.value("revision").toInt(-1) != revision)
      error("Stale or missing revision");
    if (op == "startPose") {
      if (!req.value("controls").isObject())
        error("expected controls");
      Motion trial;
      O result = current.deform(req.value("controls").toObject(), nullptr,
                                0, 0, 0, {}, 0, &trial);
      if (!result.value("converged").toBool())
        error("initial deformation did not converge");
      if (!current.rigidContacts(result.value("points").toObject()).isEmpty())
        error("initial rigid overlap");
      motion = std::move(trial);
      result["timeS"] = 0;
      return result;
    }
    if (op == "driveBall")
      return current.driveBall(req, motion);
    if (op == "driveChain")
      return current.driveChain(req, motion);
    if (op == "drive")
      return current.balance(req, &motion);
    if (op == "step" && !motion.driven.isEmpty())
      error("resetMotion before switching to prescribed motion");
    if (op == "step")
      return current.step(motion, req);
    if (op == "resetMotion") {
      motion = {};
      return {{"timeS", 0}};
    }
    O input, generated;
    if (op == "grow")
      input = current.grow(req, generated);
    else if (op == "create")
      input = req["model"].toObject();
    else if (op == "load") {
      QFile f(filename(req));
      if (f.symLinkTarget().size() || !f.open(QIODevice::ReadOnly) ||
          f.size() > 16 * 1024 * 1024)
        error("Cannot read model");
      input = QJsonDocument::fromJson(f.readAll()).object();
    } else if (op == "patch") {
      input = current.source;
      O changes = req["changes"].toObject();
      if (changes.isEmpty())
        error("Empty patch");
      for (auto group : changes.keys()) {
        if ((group != "points" && group != "units" && group != "rig") ||
            !changes[group].isObject())
          error("Expected point, unit or rig changes");
        O data = input[group].toObject(), patch = changes[group].toObject();
        for (auto key : patch.keys()) {
          if (patch[key].isNull()) {
            if (!data.contains(key))
              error("Unknown deletion");
            data.remove(key);
          } else
            data[key] = patch[key];
        }
        input[group] = data;
      }
    } else
      error("Unknown operation");
    if (QJsonDocument(input).toJson().size() > 16 * 1024 * 1024)
      error("Model too large");
    auto next = Model::compile(input);
    auto summary = next.probe();
    summary.remove("units");
    if (op == "grow")
      summary["generated"] = generated;
    current = std::move(next);
    motion = {};
    ++revision;
    return summary;
  }
};
} // namespace
int main() {
  QFile in, out;
  in.open(stdin, QIODevice::ReadOnly);
  out.open(stdout, QIODevice::WriteOnly);
  Session session;
  while (true) {
    auto line = in.readLine();
    if (line.isEmpty())
      break;
    auto req = QJsonDocument::fromJson(line).object();
    O reply{{"requestId", req.value("requestId")}};
    try {
      reply["result"] = session.execute(req);
      reply["ok"] = true;
    } catch (const O &e) {
      reply["error"] = e;
      reply["ok"] = false;
    }
    reply["revision"] = session.revision;
    out.write(QJsonDocument(reply).toJson(QJsonDocument::Compact) + "\n");
    out.flush();
  }
}
