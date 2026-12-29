#pragma once

#include <QJsonArray>
#include <QJsonObject>
#include <QVector3D>
#include <cmath>
#include <numbers>
#include <optional>

namespace bfs {
// World-space pivot distances are in metres. The two directed segments
// point distally, so a straight limb measures zero degrees of flexion.
inline QJsonObject atlasProbe(const QJsonObject &controls) {
  QJsonObject flexion, lengths;
  auto pivot = [&](const QString &key) -> std::optional<QVector3D> {
    auto point = controls.value(key).toObject().value("pivot").toArray();
    if (point.size() != 3)
      return {};
    QVector3D p;
    for (int i = 0; i < 3; ++i) {
      if (!point.at(i).isDouble())
        return {};
      p[i] = float(point.at(i).toDouble());
      if (!std::isfinite(p[i]))
        return {};
    }
    return p;
  };
  auto measure = [&](QString first, QString middle, QString last,
                     QString joint) {
    auto a = pivot(first), b = pivot(middle), c = pivot(last);
    if (!b)
      return;
    if (a)
      lengths[first] = (*b - *a).length();
    if (c)
      lengths[middle] = (*c - *b).length();
    if (!a || !c)
      return;
    auto u = *b - *a, v = *c - *b;
    if (u.isNull() || v.isNull())
      return;
    flexion[joint] = std::atan2(double(QVector3D::crossProduct(u, v).length()),
                                double(QVector3D::dotProduct(u, v))) *
                     180. / std::numbers::pi;
  };
  for (const auto &side : {QString("_L"), QString("_R")}) {
    measure("upperArm" + side, "forearm" + side, "hand" + side, "elbow" + side);
    measure("thigh" + side, "shin" + side, "foot" + side, "knee" + side);
  }
  return {{"flexionDeg", flexion}, {"lengthsM", lengths}};
}
} // namespace bfs
