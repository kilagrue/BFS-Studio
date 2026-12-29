#include "model.h"
#include <cstdio>
#include <cstdlib>
using namespace bfs;
#define CHECK(x)                                                               \
  do {                                                                         \
    if (!(x)) {                                                                \
      fprintf(stderr, "Failed line %d: %s\n", __LINE__, #x);                   \
      return 1;                                                                \
    }                                                                          \
  } while (0)
int main() {
  Project p;
  p.bones = {{-1, 30, 6, 0, 0, 20}, {0, 10, 2, 90}, {1, 30, 6, 90, 0, 80}};
  Body body;
  body.build(p);
  auto anchors = body.anchors, tips = body.tips, rest = body.rest;
  auto rotations = body.rotations;
  CHECK(!body.addContact(p, 0, 1));
  CHECK(body.addContact(p, 2, 0));
  CHECK(!body.addContact(p, 0, 2));
  auto &pair = body.contacts.front();
  pair.project(body.points, body.weight);
  pair.measure(body.points);
  CHECK(pair.intrusion > .19 && pair.correctionA > pair.correctionB &&
        pair.correctionB > 0);
  CHECK(pair.residual < 1e-5);
  printf("overlap %.5f soft %.5f firm %.5f residual %.6f\n", pair.intrusion,
         pair.correctionA, pair.correctionB, pair.residual);
  body.points = rest;
  Body alternate;
  auto q = p;
  q.bones[0].color = "#ff0000";
  q.bones[2].textureOpacity = 0;
  alternate.build(q);
  alternate.skin.clear(); // Physics must not depend on render topology.
  CHECK(alternate.addContact(q, 0, 2));
  for (int i = 0; i < 120; ++i) {
    body.step(p);
    alternate.step(q);
    CHECK(body.points == alternate.points);
    CHECK(body.anchors == anchors && body.tips == tips &&
          body.rotations == rotations && body.rest == rest);
    CHECK(pair.residual < 1e-5);
    for (int j = 0; j < int(body.points.size()); ++j) {
      CHECK((body.points[j] - rest[j]).length() < .6);
      if (!body.weight[j])
        CHECK(body.points[j] == rest[j]);
    }
  }
  auto distance = [&]() {
    float total = 0;
    for (int i = 0; i < int(rest.size()); ++i)
      total += (rest[i] - body.points[i]).lengthSquared();
    return total;
  };
  float pressed = distance();
  body.contacts.clear();
  for (int i = 0; i < 240; ++i)
    body.step(p);
  CHECK(distance() < pressed);
  p.bones[0].pins = p.bones[2].pins = 31;
  body.build(p);
  CHECK(body.addContact(p, 0, 2));
  body.step(p);
  CHECK(body.contacts[0].residual > .19);
  p.bones[1].length = 25;
  body.build(p);
  CHECK(body.addContact(p, 0, 2));
  body.step(p);
  CHECK(body.contacts[0].intrusion == 0);
}
