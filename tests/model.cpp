#include "compile.h"
#include <QFile>
#include <cmath>
#include <iostream>
#include <map>
using namespace bfs;
#define CHECK(condition)                                                       \
  if (!(condition)) {                                                          \
    std::cerr << "failed line " << __LINE__;                                   \
    return 1;                                                                  \
  }
int main(int argc, char **argv) {
  Project doc;
  QFile file(argv[1]);
  CHECK(argc == 2 && file.open(QIODevice::ReadOnly))
  CHECK(doc.decode(file.readAll()))
  auto bytes = doc.encode();
  Project other;
  CHECK(other.decode(bytes) && other.encode() == bytes)
  CHECK(!other.decode(R"({"bfs":1,"bones":[[0,30,5,0,0,50,30,"red"]]})"))
  CHECK(!other.decode("broken") && other.encode() == bytes)
  Body body;
  body.build(doc);
  CHECK(body.cells.size() == 4 * 288 && body.skin.size() == 4 * 216 - 24 &&
        body.welded == 1)
  std::map<std::pair<int, int>, int> uses;
  for (auto f : body.skin) {
    int ids[] = {f.a, f.b, f.c, f.a};
    for (int j = 0; j < 3; j++)
      uses[std::minmax(ids[j], ids[j + 1])]++;
  }
  for (auto entry : uses)
    CHECK(entry.second == 2)
  Project chain;
  Body mesh;
  mesh.build(chain);
  CHECK(mesh.welded == 1 && mesh.points.size() == 221)
  auto model = migrate(chain);
  CHECK(!model.contains("sides") && compileModel(model).project.sides == 12)
  for (J bad : A{0, 11, 18, 24.5, 48, "24", true, J::Null}) {
    model["sides"] = bad;
    try {
      compileModel(model);
      CHECK(false)
    } catch (const O &error) {
      CHECK(error["path"] == "/model/sides")
    }
  }
  for (int sides : {12, 24, 36}) {
    model["sides"] = sides;
    auto dense = compileModel(model).project;
    CHECK(compileModel(migrate(dense)).project.sides == sides)
    auto &parent = dense.bones[0];
    parent.sculpt.push_back({50, 30, 30, 60, 15});
    Bundle unit;
    unit.id = "flexor";
    unit.gain = 20;
    unit.tone = 70;
    parent.bundles.push_back(unit);
    Body posed;
    posed.build(dense);
    CHECK(posed.welded == 1 && posed.points.size() == 17u * (sides + 1))
    CHECK(posed.cells.size() == 48u * sides && posed.skin.size() == 34u * sides)
    CHECK(posed.obj().count("\nf ") == int(posed.skin.size()))
    CHECK(posed.muscles[0].peakScale > 1.1f && !posed.muscles[0].limited)
    CHECK(posed.sculptStats[0].affected > 0)
    CHECK(posed.anchors == mesh.anchors && posed.tips == mesh.tips)
    for (const auto &cell : posed.cells) {
      const auto [a, b, c, d] = cell.ids;
      auto &p = posed.points;
      auto vol = Vec::dotProduct(p[b] - p[a],
                                 Vec::crossProduct(p[c] - p[a], p[d] - p[a]));
      CHECK(vol * cell.volume > 0)
    }
  }
  chain.bones[1].bend = 179;
  mesh.build(chain);
  CHECK(mesh.welded == 0)
  CHECK(body.anchors[2] == body.tips[0])
  for (auto &t : body.cells)
    CHECK(std::abs(t.volume) > 1e-6)
  int i = 56;
  for (int n = 0; n < 240; n++)
    body.step(doc);
  Vec start = body.points[i];
  for (int n = 0; n < 50; n++)
    body.step(doc, i, start + Vec(0, .22, 0));
  CHECK((body.points[i] - start).length() > .07)
  for (int n = 0; n < 300; n++)
    body.step(doc);
  CHECK((body.points[i] - start).length() < .05)
  for (int j = 0; j < int(body.points.size()); j++) {
    CHECK(std::isfinite(body.points[j].length()))
    if (!body.weight[j])
      CHECK(body.points[j] == body.rest[j])
  }
  CHECK(body.obj().count("\nf ") == int(body.skin.size()))
}
