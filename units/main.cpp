#include "units.h"
#include <QFile>
using namespace bfs::units;
namespace {
[[noreturn]] void error(S reason) { throw O{{"message", reason}}; }
S filename(O req) {
  S name = req["file"].toString();
  if (name.isEmpty() || name.contains('/') || name.contains('\\') ||
      !name.endsWith(".bfsu") || name.contains(QChar(0)))
    error("Use a local .bfsu filename");
  return name;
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
