#pragma once
#include "compile.h"
#include "render.h"
#include <QStringList>

namespace bfs {
// Measure unsigned angles between adjacent oriented triangle normals.
// A cross-bone edge counts once globally and once in each incident bone.
O curvature(const Surface &mesh, const QStringList &order);
} // namespace bfs
