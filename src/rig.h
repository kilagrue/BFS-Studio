#pragma once
#include "pose.h"
namespace bfs {
struct RigSolution {
  O model;
  A reports;
  O gait;
  O transition;
};
RigSolution solveRig(const O &model, const A &constraints);
} // namespace bfs
