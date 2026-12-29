#include "binding.h"
#include "compile.h"
#include "curvature.h"
#include "face.h"
#include "gait.h"
#include "limbs.h"
#include "model.h"
#include "motion.h"
#include "pose.h"
#include "render.h"
#include "rig.h"
#include "surface.h"
#include <QBuffer>
#include <QColor>
#include <QFileInfo>
#include <QImageReader>
#include <QJsonArray>
#include <QJsonObject>
#include <QPainter>
#include <QQueue>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSet>
#include <cmath>
#include <iostream>
using namespace bfs;
const QStringList operations = {"capabilities",  "validate",
                                "create",        "inspect",
                                "apply",         "save",
                                "load",          "export",
                                "render",        "skeleton.create",
                                "pose.set",      "pose.reset",
                                "pose.get",      "pose.matrix",
                                "probe.read",    "diagnose",
                                "mesh.set",      "skin.inspect",
                                "ik.solve",      "rig.solve",
                                "motion.create", "motion.sample",
                                "motion.atlas",  "motion.bake",
                                "face.set",      "hands.set",
                                "feet.plant",    "feet.read"};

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
  int invalid = 0;
  float worst = 0;
  A tissue;
  struct Stats {
    double bind = 0, posed = 0, minimum = 1e30;
    double shortest = 1, longest = 1;
    int bad = 0;
  };
  std::vector<Stats> stats(c.order.size());
  for (const auto &e : body.edges) {
    if (e.length <= 0)
      continue;
    double ratio = (body.points[e.i] - body.points[e.j]).length() / e.length;
    auto &st = stats[body.owner[e.j]];
    st.shortest = std::min(st.shortest, ratio);
    st.longest = std::max(st.longest, ratio);
  }
  for (auto &t : body.cells) {
    auto [a, b, d, e] = t.ids;
    auto &p = body.points;
    float current = Vec::dotProduct(
        p[b] - p[a], Vec::crossProduct(p[d] - p[a], p[e] - p[a]));
    // The final vertex always belongs to the distal ring of this prism.
    auto &st = stats[body.owner[e]];
    st.bind += std::abs(t.volume);
    st.posed += std::abs(current);
    st.minimum =
        std::min(st.minimum, t.volume ? double(current) / t.volume : 0.);
    if (t.volume * current <= 0) {
      invalid++;
      st.bad++;
    }
  }
  for (int i = 0; i < c.order.size(); i++) {
    auto &st = stats[i];
    auto muscle = body.muscles[i];
    O tissueRow{{"bone", c.order[i]},
                {"activation", muscle.activation},
                {"centerScale", muscle.centerScale},
                {"peakScale", muscle.peakScale},
                {"muscleLimited", muscle.limited},
                {"compression", 1 - st.shortest},
                {"stretch", st.longest - 1},
                {"volumeRatio", st.bind ? st.posed / st.bind : 0.},
                {"minCellRatio", st.minimum},
                {"invalidCells", st.bad}};
    if (!muscle.probes.empty()) {
      O units;
      for (size_t j = 0; j < muscle.probes.size(); j++) {
        auto &u = c.project.bones[i].bundles[j];
        auto &probe = muscle.probes[j];
        O data{{"tone", u.tone}, {"activation", probe.activation}};
        if (!u.child.isEmpty()) {
          data["start"] = xyz(probe.start);
          data["end"] = xyz(probe.end);
          data["shortening"] = probe.shortening;
        }
        units[u.id] = data;
      }
      tissueRow["bundles"] = units;
      tissueRow["responseScale"] = muscle.responseScale;
    }
    if (!c.project.bones[i].sculpt.empty()) {
      auto &m = body.sculptStats[i];
      tissueRow["sculpt"] = O{{"affected", m.affected},
                              {"limited", m.limited},
                              {"minScale", m.minScale},
                              {"maxScale", m.maxScale}};
    }
    tissue.append(tissueRow);
  }
  for (int i = 0; i < c.order.size(); i++)
    worst = std::max(worst, std::abs((body.tips[i] - body.anchors[i]).length() -
                                     .1f * c.project.bones[i].length));
  A warnings;
  if (capped)
    warnings.append(O{{"code", "SEPARATE_CAPS"}, {"count", capped}});
  if (invalid)
    warnings.append(O{{"code", "INVERTED_OR_COLLAPSED"}, {"count", invalid}});
  O description{{"joints", joints},
                {"sides", c.project.sides},
                {"tissue", tissue},
                {"maxLengthError", worst},
                {"invalidCells", invalid},
                {"bounds", A{xyz(low), xyz(high)}},
                {"nodes", int(body.points.size())},
                {"tetrahedra", int(body.cells.size())},
                {"triangles", int(body.skin.size())},
                {"welded", body.welded},
                {"warnings", warnings}};
  if (!c.project.face.isUndefined()) {
    description["face"] = c.project.face;
    description["faceRig"] = faceRig(c.project.face.toObject());
  }
  if (!c.project.hands.isUndefined()) {
    description["hands"] = c.project.hands;
    description["handRig"] = handRig(c, body);
  }
  description["centerOfMass"] = xyz(massCenter(body));
  return description;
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
  Motion motion;
  SkinBinding binding;
  int revision = 0;
  QMap<S, std::pair<O, O>> cache;
  QQueue<S> fifo;
  O atlas(O req) {
    if (!motion.frames)
      fail("MOTION", "/clip", "Create motion first");
    S name = filename(req["file"], "render");
    if (QFileInfo::exists(name))
      fail("EXISTS", "/file", "Choose an unused filename");
    int w = number(req["width"], "/width", 32, 512),
        h = number(req["height"], "/height", 32, 512);
    int cols = number(req["columns"], "/columns", 1, motion.frames);
    A views = req["yaws"].toArray();
    int rows = (motion.frames + cols - 1) / cols;
    if (views.empty() || views.size() > 8 || motion.frames * views.size() > 600)
      fail("COUNT", "/yaws", "Expected 1..8 views and up to 600 cells");
    for (auto v : views)
      number(v, "/yaws", -180, 180);
    int W = cols * w, H = rows * h * views.size();
    if (W > 8192 || H > 8192 || qint64(W) * H > 16777216)
      fail("SIZE", "/columns", "Atlas exceeds pixel budget");
    auto focus = vector3(req["focus"], "/focus");
    if (req.contains("followZ") && !req["followZ"].isBool())
      fail("TYPE", "/followZ", "Expected boolean");
    bool follow = req.value("followZ").toBool(true);
    QImage sheet(W, H, QImage::Format_ARGB32_Premultiplied);
    if (sheet.isNull())
      fail("SIZE", "/width", "Allocation failed");
    sheet.fill(Qt::transparent);
    QPainter painter(&sheet);
    Session worker;
    A edges, blank;
    for (int i = 0; i < motion.frames; i++) {
      worker.model = motion.sample(double(i) / motion.fps).model;
      auto center = focus;
      if (follow)
        center[2] +=
            compileModel(worker.model).project.bones.front().offset.z();
      for (int j = 0; j < views.size(); j++) {
        QImage tile;
        O opts{{"width", w},
               {"height", h},
               {"focus", xyz(center)},
               {"yaw", views[j]},
               {"orthoHeight", req["orthoHeight"]}};
        for (S key : QStringList{"toon", "outline", "ink"})
          if (req.contains(key))
            opts[key] = req[key];
        worker.execute({{"apiVersion", 1},
                        {"requestId", "cell"},
                        {"op", "render"},
                        {"surface", "bound"},
                        {"smooth", req.value("smooth").toInt()},
                        {"options", opts},
                        {"file", "cell.png"}},
                       &tile);
        bool edge = false, visible = false;
        for (int y = 0; y < h; y++)
          for (int x = 0; x < w; x++)
            if (qAlpha(tile.pixel(x, y))) {
              visible = true;
              edge |= x == 0 || x == w - 1 || y == 0 || y == h - 1;
            }
        if (edge)
          edges.append(A{j, i});
        if (!visible)
          blank.append(A{j, i});
        painter.drawImage(i % cols * w, (j * rows + i / cols) * h, tile);
      }
    }
    painter.end();
    QSaveFile f(name);
    if (!f.open(QIODevice::WriteOnly) || !sheet.save(&f, "PNG") || !f.commit())
      fail("WRITE", "/file", "Save failed");
    return {{"file", name},
            {"width", W},
            {"height", H},
            {"cellWidth", w},
            {"cellHeight", h},
            {"columns", cols},
            {"frames", motion.frames},
            {"fps", motion.fps},
            {"rowsPerView", rows},
            {"yaws", views},
            {"followZ", follow},
            {"smooth", req.value("smooth").toInt()},
            {"edgeCells", edges},
            {"emptyCells", blank}};
  }
  O execute(O req, QImage *capture = nullptr) {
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
    bool editPose = op == "pose.set" || op == "pose.reset";
    bool readPose = op == "pose.get" || op == "pose.matrix";
    bool rig = op == "rig.solve" || op == "ik.solve";
    if (op == "rig.solve")
      keys << "constraints";
    if (op == "ik.solve") {
      keys << "chain" << "target";
      if (req.contains("pole"))
        keys << "pole";
    }
    if (editPose || rig)
      keys << "expectedRevision";
    if (op == "pose.set") {
      keys << "rotations";
      if (req.contains("offset"))
        keys << "offset";
    }
    if (readPose && req.contains("ids"))
      keys << "ids";
    if (op == "probe.read")
      keys << "probes";
    if (op == "motion.atlas")
      keys << "file" << "width" << "height" << "columns" << "yaws" << "followZ"
           << "focus" << "orthoHeight";
    if (op == "motion.create")
      keys << "clip" << "expectedRevision";
    if (op == "motion.sample")
      keys << "time" << "expectedRevision";
    if (op == "mesh.set")
      keys << "sides" << "expectedRevision";
    if (op == "skeleton.create" && req.contains("sides"))
      keys << "sides";
    if (req.contains("smooth") &&
        (op == "skin.inspect" || op == "motion.atlas" || op == "render" ||
         op == "export"))
      keys << "smooth";
    if (op == "skeleton.create" && req.contains("shape"))
      keys << "shape";
    if ((op == "render" || op == "export") && req.contains("surface"))
      keys << "surface";
    if (op == "render" && req.contains("textures"))
      keys << "textures";
    if (op == "export" && req.contains("uv"))
      keys << "uv";
    if ((op == "render" || op == "export") && req.contains("face"))
      keys << "face";
    if (op == "skeleton.create" && req.contains("face"))
      keys << "face";
    if (op == "face.set")
      keys << "face" << "expectedRevision";
    if (op == "skeleton.create" && req.contains("hands"))
      keys << "hands";
    if (op == "hands.set")
      keys << "expectedRevision" << "hands";
    if (op == "feet.read" || op == "feet.plant")
      keys << "floor";
    if (op == "feet.plant")
      keys << "expectedRevision";
    if (op == "motion.atlas")
      for (S key : QStringList{"toon", "outline", "ink"})
        if (req.contains(key))
          keys << key;
    if (op == "motion.atlas" && !req.contains("followZ"))
      req["followZ"] = true;
    fields(req, "", keys);
    bool bound = req.value("surface") == "bound";
    if (req.contains("smooth") && !bound && (op == "render" || op == "export"))
      fail("SURFACE", "/surface", "Smoothing requires bound skin");
    int smooth =
        req.contains("smooth") ? number(req["smooth"], "/smooth", 0, 4) : 0;
    if ((req.contains("textures") || req.contains("uv")) && !bound)
      fail("SURFACE", "/surface", "Textures and UVs require bound");
    if (req.contains("uv") && !req["uv"].isBool())
      fail("TYPE", "/uv", "Expected boolean");
    if ((op == "render" || op == "export") && req.contains("face") &&
        (!bound || !req["face"].isObject()))
      fail("FACE", "/face", "Expected face object with bound surface");
    bool fused = req.contains("surface");
    if (fused && ((!bound && req["surface"] != "fused") ||
                  (op == "export" && !req["file"].toString().endsWith(".obj"))))
      fail("SURFACE", "/surface", "Expected fused or bound for PNG or OBJ");
    if (op == "skeleton.create") {
      auto candidate = humanoid(req.value("shape"));
      if (req.contains("sides"))
        candidate["sides"] = req["sides"];
      if (req.contains("hands"))
        candidate["hands"] = req.value("hands");
      if (req.contains("face"))
        candidate["face"] = req.value("face");
      auto result = describe(compileModel(candidate));
      motion = {};
      model = candidate;
      revision++;
      return result;
    }
    if (op == "capabilities")
      return {
          {"operations", A::fromStringList(operations)},
          {"maxBones", 64},
          {"sides", A{12, 24, 36}},
          {"smooth", A{0, 4}},
          {"probes",
           A{"start", "end", "direction", "lengthError", "distance", "angle"}},
          {"render", O{{"format", "PNG"},
                       {"size", A{32, 2048}},
                       {"views", A{"front", "side", "top", "perspective"}}}},
          {"maxChanges", 256},
          {"attachment", "one flesh per bone, one skin per flesh"},
          {"maxBundlesPerFlesh", 8},
          {"bundleToneKey", "boneId.bundleId"},
          {"length", A{1, 6, .1}},
          {"radius", A{.2, 1.2, .1}},
          {"anglesDeg", A{-180, 180, 1}},
          {"material", A{0, 100, 1}},
          {"units", "scene units, degrees"}};
    if (op == "create" || op == "validate" || op == "apply" ||
        op == "mesh.set" || op == "load") {
      O candidate = req["model"].toObject();
      int next = revision + 1;
      if (op == "apply" || op == "mesh.set") {
        if (model.empty())
          fail("EMPTY", "/op", "Create or load first");
        if (req["expectedRevision"].toInt(-1) != revision)
          fail("STALE", "/expectedRevision", "Inspect current revision");
        if (op == "mesh.set") {
          candidate = model;
          candidate["sides"] = req["sides"];
        } else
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
        motion = {};
        model = candidate;
        revision = next;
      }
      return result;
    }
    if (model.empty())
      fail("EMPTY", "/op", "Create or load first");
    if (op == "feet.plant" || op == "feet.read") {
      bool write = op == "feet.plant";
      if (write && req["expectedRevision"].toInt(-1) != revision)
        fail("STALE", "/expectedRevision", "Inspect current revision");
      double floor = req.value("floor").toDouble(20000);
      if (std::abs(floor) > 10000)
        fail("RANGE", "/floor", "Expected floor Y in -10000..10000");
      auto c = compileModel(model);
      Body body;
      body.build(c.project);
      auto feet = footContacts(c, body, floor);
      if (feet.empty())
        fail("FEET", "/floor", "No foot bones");
      float shift = 0;
      if (write) {
        float minimum = 1e9f;
        for (auto k : feet.keys())
          minimum = std::min(minimum,
                             float(feet[k].toObject()["clearance"].toDouble()));
        shift = -minimum;
        auto offset = c.project.bones.front().offset + Vec(0, shift, 0);
        auto candidate = poseEdit(
            model,
            {{"op", "pose.set"}, {"offset", xyz(offset)}, {"rotations", O{}}});
        auto moved = compileModel(candidate);
        body.build(moved.project);
        feet = footContacts(moved, body, floor);
        model = candidate;
        motion = {};
        revision++;
      }
      return {{"feet", feet}, {"shiftY", shift}, {"floor", floor}};
    }
    if (op == "hands.set") {
      if (req["expectedRevision"].toInt(-1) != revision)
        fail("STALE", "/expectedRevision", "Inspect current revision");
      O candidate = model;
      if (req["hands"].isNull())
        candidate.remove("hands");
      else {
        if (!req["hands"].isObject())
          fail("HANDS", "/hands", "Expected hand controls");
        auto update = req["hands"].toObject(),
             params = model.value("hands").toObject();
        fields(update, "/hands", handChannels(), false);
        for (auto k : update.keys()) {
          if (update[k].isNull())
            params.remove(k);
          else
            params[k] = update[k];
        }
        candidate["hands"] = params;
      }
      auto result = describe(compileModel(candidate));
      model = candidate;
      motion = {};
      revision++;
      return result;
    }
    if (op == "face.set") {
      if (req["expectedRevision"].toInt(-1) != revision)
        fail("STALE", "/expectedRevision", "Inspect current revision");
      O candidate = model;
      if (req["face"].isNull())
        candidate.remove("face");
      else {
        validateFace(req["face"], "/face");
        O face = model.value("face").toObject(),
          update = req["face"].toObject();
        for (auto k : update.keys())
          face[k] = update[k];
        candidate["face"] = face;
      }
      auto result = describe(compileModel(candidate));
      motion = {};
      model = candidate;
      revision++;
      return result;
    }
    if (op == "motion.atlas")
      return atlas(req);
    if (op == "motion.bake")
      return motion.bake();
    if (op == "motion.create" || op == "motion.sample") {
      if (req["expectedRevision"].toInt(-1) != revision)
        fail("STALE", "/expectedRevision", "Inspect current revision");
      if (op == "motion.create") {
        motion = Motion(model, req["clip"].toObject());
        revision++;
        return {{"frames", motion.frames},
                {"fps", motion.fps},
                {"loop", motion.loop}};
      }
      double seconds = req["time"].toDouble(-1);
      if (seconds < 0 || seconds > 86400)
        fail("RANGE", "/time", "Expected 0..86400 seconds");
      auto frame = motion.sample(seconds);
      auto result = describe(compileModel(frame.model));
      result["constraints"] = frame.reports;
      if (!frame.transition.empty())
        result["transition"] = frame.transition;
      if (!frame.gait.empty())
        result["gait"] = frame.gait;
      model = frame.model;
      revision++;
      return result;
    }
    if (rig) {
      if (req["expectedRevision"].toInt(-1) != revision)
        fail("STALE", "/expectedRevision", "Inspect current revision");
      A constraints = req["constraints"].toArray();
      if (op == "ik.solve") {
        O one{
            {"type", "ik"}, {"chain", req["chain"]}, {"target", req["target"]}};
        if (req.contains("pole"))
          one["pole"] = req["pole"];
        constraints = A{one};
      }
      auto solution = solveRig(model, constraints);
      auto report = describe(compileModel(solution.model));
      report["constraints"] = solution.reports;
      motion = {};
      model = solution.model;
      revision++;
      return report;
    }
    if (editPose) {
      if (req["expectedRevision"].toInt(-1) != revision)
        fail("STALE", "/expectedRevision", "Inspect current revision");
      auto candidate = poseEdit(model, req);
      auto result = describe(compileModel(candidate));
      motion = {};
      model = candidate;
      revision++;
      return result;
    }
    auto c = compileModel(model);
    if (readPose || op == "probe.read")
      return samplePose(c, req);
    if (op == "skin.inspect") {
      Body body;
      body.build(c.project);
      auto &mesh = binding.pose(c.project, body, smooth);
      auto report = curvature(mesh, c.order);
      report["smooth"] = smooth;
      report["sides"] = c.project.sides;
      report["vertices"] = int(mesh.points.size());
      return report;
    }
    if (op == "diagnose")
      return describe(c);
    if (op == "inspect") {
      auto result = describe(c);
      result["model"] = model;
      return result;
    }
    S name = filename(req["file"], op);
    QByteArray data;
    O output;
    Surface portrait;
    auto fuse = [&](Body &body) -> const Surface * {
      if (!fused)
        return nullptr;
      if (bound) {
        auto &base = binding.pose(c.project, body, smooth);
        output["smooth"] = smooth;
        bool useFace = req.contains("face") || model.contains("face");
        bool useHands = model.contains("hands");
        if (useFace || useHands)
          portrait = base;
        if (useFace) {
          O params = model.value("face").toObject(),
            overrides = req.value("face").toObject();
          for (auto k : overrides.keys())
            params[k] = overrides[k];
          sculptFace(portrait, body, c, params);
          output["detailTriangles"] =
              int(portrait.faces.size() - base.faces.size());
        }
        if (useHands) {
          handRig(c, body, &portrait);
          output["detailTriangles"] =
              int(portrait.faces.size() - base.faces.size());
        }
        auto &mesh = (useFace || useHands) ? portrait : base;
        output["vertices"] = int(mesh.points.size());
        output["triangles"] = int(mesh.faces.size());
        output["vertexColors"] = true;
        return &mesh;
      }
      body = fusedSkin(body);
      output["vertices"] = int(body.points.size());
      output["triangles"] = int(body.skin.size());
      return nullptr;
    };
    if (op == "render") {
      if (req.contains("options") && !req["options"].isObject())
        fail("TYPE", "/options", "Expected object");
      O opts = req["options"].toObject();
      fields(opts, "/options",
             {"width", "height", "view", "yaw", "pitch", "fov", "light",
              "background", "orthoHeight", "focus", "toon", "outline", "ink"},
             false);
      auto get = [&](S key, int def, int lo, int hi) {
        return opts.contains(key) ? number(opts[key], "/options/" + key, lo, hi)
                                  : def;
      };
      Camera camera;
      if (opts.contains("toon") && !opts["toon"].isBool())
        fail("TYPE", "/options/toon", "Expected boolean");
      camera.toon = opts.value("toon").toBool();
      camera.outline = get("outline", 0, 0, 4);
      if (opts.contains("ink")) {
        S ink = opts["ink"].toString();
        if (ink.size() != 7 || !ink.startsWith('#') || !QColor(ink).isValid())
          fail("COLOR", "/options/ink", "Expected #RRGGBB");
        camera.ink = QColor(ink);
      }
      O records;
      if (bound) {
        for (const auto &bone : c.project.bones)
          if (!bone.textureFile.isEmpty())
            records[bone.boneId] =
                O{{"file", bone.textureFile}, {"opacity", bone.textureOpacity}};
      }
      if (req.contains("textures")) {
        auto overrides = req.value("textures").toObject();
        if (overrides.empty() || overrides.size() > 64)
          fail("TEXTURE", "/textures", "Expected 1..64 bone mappings");
        for (auto id : overrides.keys()) {
          if (!c.order.contains(id))
            fail("TEXTURE", "/textures/" + id, "Unknown bone");
          if (overrides[id].isNull())
            records.remove(id);
          else
            records[id] = overrides[id];
        }
      }
      if (!records.empty()) {
        camera.textures.resize(c.order.size());
        QMap<S, QImage> images;
        qint64 pixels = 0;
        for (auto id : records.keys()) {
          S path = "/textures/" + id;
          int index = c.order.indexOf(id);
          if (index < 0)
            fail("TEXTURE", path, "Unknown bone");
          auto item = records[id].toObject();
          fields(item, path, {"file", "opacity"}, false);
          S file = filename(item["file"], "render");
          auto &slot = camera.textures[index];
          if (item.contains("opacity"))
            slot.opacity =
                number(item["opacity"], path + "/opacity", 0, 100) * .01f;
          if (!images.contains(file)) {
            QFileInfo info(file);
            if (!info.isFile() || info.size() > 16777216)
              fail("TEXTURE", path, "Expected local PNG up to 16 MiB");
            QImageReader reader(file, "png");
            reader.setAutoDetectImageFormat(false);
            auto size = reader.size();
            if (size.isEmpty() || size.width() > 2048 || size.height() > 2048 ||
                (pixels += size.width() * size.height()) > 8388608)
              fail("TEXTURE", path, "Invalid PNG or texture budget exceeded");
            auto im = reader.read();
            if (im.isNull())
              fail("TEXTURE", path, "PNG decode failed");
            images[file] =
                im.convertToFormat(QImage::Format_ARGB32_Premultiplied);
          }
          slot.image = images[file];
        }
        output["texturedBones"] = records.size();
      }

      if (opts.contains("orthoHeight") || opts.contains("focus")) {
        camera.orthoHeight = opts["orthoHeight"].toDouble();
        if (camera.orthoHeight < .1 || camera.orthoHeight > 10000 ||
            opts.value("view") == "perspective")
          fail("CAMERA", "/options/orthoHeight",
               "Expected orthographic height 0.1..10000");
        if (opts.contains("focus"))
          camera.focus = vector3(opts["focus"], "/options/focus");
      }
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
      auto mesh = fuse(body);
      QImage img = mesh ? render(*mesh, camera)
                        : render(snapshot(c.project, body), camera);
      if (capture) {
        *capture = img;
        return output;
      }
      QBuffer buffer(&data);
      buffer.open(QIODevice::WriteOnly);
      if (!img.save(&buffer, "PNG"))
        fail("PNG", "/file", "Image encoding failed");
    } else if (op == "save")
      data =
          QJsonDocument(
              O{{"format", "BFS4"}, {"revision", revision}, {"model", model}})
              .toJson();
    else if (name.endsWith(".obj")) {
      Body b;
      b.build(c.project);
      auto mesh = fuse(b);
      data = mesh ? binding.obj(*mesh, req.value("uv").toBool()) : b.obj();
    } else
      data = c.project.encode();
    if (QFileInfo::exists(name))
      fail("EXISTS", "/file", "Choose an unused filename");
    QSaveFile f(name);
    if (!f.open(QIODevice::WriteOnly) || f.write(data) != data.size() ||
        !f.commit())
      fail("WRITE", "/file", "Save failed");
    output["file"] = name;
    output["bytes"] = data.size();
    return output;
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
