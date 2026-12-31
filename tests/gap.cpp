#include "../units/gap.h"
#include <iostream>
using namespace bfs::units::gap;
Hull cube(double x, double y, double z) {
  Hull points;
  for (int i = 0; i < 8; ++i)
    points.push_back({x + (i & 1), y + ((i >> 1) & 1), z + (i >> 2)});
  return points;
}
int main() {
  auto check = [](Hull a, Hull b, double expected) {
    for (double d : {distance(a, b), distance(b, a)})
      if (!std::isfinite(d) || std::abs(d - expected) > 1e-10) {
        std::cerr << d << " expected " << expected << "\n";
        std::exit(1);
      }
  };
  auto a = cube(0, 0, 0);
  check(a, cube(1, 0, 0), 0);
  check(a, cube(.75, 0, 0), -.25);
  check(a, cube(4, 5, .3), 5);
  check(a, cube(3, 4, 7), 7);
  check(a, cube(1.00001, 0, 0), .00001);
  check(a, a, -1);
  Hull tet = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  check(tet, cube(1, 1, 1), 2 / std::sqrt(3.));
  check(tet, cube(.25, .25, .25), -.25 / std::sqrt(3.));
}
