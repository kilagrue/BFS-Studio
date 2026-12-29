#pragma once
#include "compile.h"
#include "render.h"
namespace bfs {
void validateFace(J value, S path);
O faceRig(O params);
QStringList expressionChannels();
void sculptFace(Surface &, const Body &, const Compiled &, O);
} // namespace bfs
