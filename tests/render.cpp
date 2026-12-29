#include "render.h"
#include <iostream>
using namespace bfs;
#define CHECK(x)                                                               \
  if (!(x)) {                                                                  \
    std::cerr << __LINE__;                                                     \
    return 1;                                                                  \
  }
int main() {
  Surface s{{{-1, -1, 1},
             {1, -1, -1},
             {0, 1, 0},
             {-1, -1, -1},
             {1, -1, 1},
             {0, 1, 0}},
            {{0, 1, 2, 0, false}, {3, 4, 5, 1, false}},
            {Qt::red, Qt::blue}};
  Camera c;
  c.width = 256;
  c.height = 256;
  auto first = render(s, c);
  CHECK(first.size() == QSize(256, 256))
  CHECK(first.pixelColor(0, 0).alpha() == 0)
  CHECK(first.pixelColor(90, 155).red() > first.pixelColor(90, 155).blue())
  CHECK(first.pixelColor(166, 155).red() < first.pixelColor(166, 155).blue())
  std::swap(s.faces[0], s.faces[1]);
  CHECK(first == render(s, c))
  bool partial = false;
  for (int y = 0; y < 256; y++)
    for (int x = 0; x < 256; x++) {
      int alpha = first.pixelColor(x, y).alpha();
      partial |= alpha > 0 && alpha < 255;
    }
  CHECK(partial)
  c.toon = true;
  auto flat = render(s, c);
  CHECK(flat != first)
  c.outline = 2;
  c.ink = QColor("#197c35");
  auto inked = render(s, c);
  int ink = 0;
  for (int y = 0; y < 256; y++)
    for (int x = 0; x < 256; x++) {
      if (inked.pixelColor(x, y) == c.ink)
        ink++;
      if (qAlpha(flat.pixel(x, y)) == 255)
        CHECK(inked.pixel(x, y) == flat.pixel(x, y))
    }
  CHECK(ink > 200)
  CHECK(qAlpha(inked.pixel(0, 0)) == 0)
  c.background = QColor("#102030");
  c.perspective = true;
  auto view = render(s, c);
  CHECK(view.pixelColor(0, 0) == c.background)
  CHECK(view.pixelColor(128, 128) != c.background)
  CHECK(view == render(s, c))
}
