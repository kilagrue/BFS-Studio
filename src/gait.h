#pragma once
#include "rig.h"
namespace bfs {
O gaitPose(Compiled &c, O settings, double phase, double cycles);
void measureGait(RigSolution &solution, O plan);
Vec massCenter(const Body &body);
} // namespace bfs
