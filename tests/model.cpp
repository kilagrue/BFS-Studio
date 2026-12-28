#include "model.h"
#include <QFile>
#include <cmath>
#include <iostream>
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
  CHECK(body.cells.size() == 4 * 288 && body.skin.size() == 4 * 216)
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
