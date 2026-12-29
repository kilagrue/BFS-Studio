#pragma once
#include "rig.h"
namespace bfs {
struct Motion {
  O base, clip;
  int frames = 0, fps = 0;
  bool loop = false;
  Motion() = default;
  Motion(O model, O definition);
  RigSolution sample(double seconds) const;
  O bake() const;

private:
  std::vector<Motion> parts;
  std::vector<int> starts;
  std::vector<float> shifts;
  std::vector<std::vector<float>> travel;
  void arrange();
  QMap<S, std::vector<Vec>> corrections;
  void planContacts();
  void correctContacts(Compiled &, double, O &) const;
  RigSolution sequence(double frame) const;
  RigSolution atPhase(double u, double cycles = 0) const;
};
} // namespace bfs
