#pragma once
#include "compile.h"
namespace bfs {
QQuaternion quaternion(J value, S path);
A xyzw(QQuaternion q);
Vec vector3(J value, S path);
A xyz(Vec v);
O humanoid(J shape);
O poseEdit(O model, O request);
O samplePose(const Compiled &c, O request);
} // namespace bfs
