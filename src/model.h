#include <QQuaternion>
#pragma once
#include "contact.h"
#include <QJsonDocument>
#include <QVector3D>
#include <array>
#include <vector>
namespace bfs {
using Vec = QVector3D;
struct Bundle {
  QString id, child;
  int gain = 0, peak = 50, tone = 0, direction = 0, bias = 100, origin = 20,
      insertion = 30;
};
struct Stroke {
  int at, angle, width, arc, amount;
};
struct Bone {
  int parent = -1, length = 30, radius = 6, bend = 0, twist = 0, stiffness = 60,
      damping = 30;
  QString color = "#ab9bfa";
  QString boneId, fleshId, skinId;
  std::array<int, 5> profile{100, 100, 100, 100, 100};
  int pins = 0;
  std::array<std::array<int, 2>, 9> contour{};
  QQuaternion pose;
  Vec offset;
  QString textureFile;
  int textureOpacity = 100;
  int muscleGain = -1, musclePeak = 50, muscleTone = 0;
  int muscleDirection = 0, muscleBias = 0;
  std::vector<Bundle> bundles;
  std::vector<Stroke> sculpt;
  QQuaternion local() const {
    return (QQuaternion::fromEulerAngles(0, twist, bend) * pose).normalized();
  }
};
struct Project {
  std::vector<Bone> bones{{}, {0, 26, 5, 38}};
  QString modelId = "legacy";
  QJsonValue face{QJsonValue::Undefined};
  QJsonValue hands{QJsonValue::Undefined};
  int sides = 12;
  QByteArray encode() const;
  bool decode(QByteArray data);
};
struct Face {
  int a, b, c, bone;
  bool dark;
};
struct Body {
  struct BundleProbe {
    Vec start, end;
    float activation = 0, shortening = 0;
  };
  struct Muscle {
    std::vector<BundleProbe> probes;
    float responseScale = 1;
    float activation = 0, centerScale = 1;
    float peakScale = 1;
    bool limited = false;
  };
  std::vector<Muscle> muscles;
  struct SculptStats {
    float minScale = 1, maxScale = 1;
    int affected = 0, limited = 0;
  };
  std::vector<SculptStats> sculptStats;
  std::vector<QQuaternion> rotations;
  int welded = 0;
  struct Edge {
    int i, j;
    float length, lambda;
  };
  struct Tet {
    std::array<int, 4> ids;
    float volume, lambda;
  };
  std::vector<Vec> points, rest, velocity, anchors, tips;
  std::vector<int> owner, section;
  std::vector<float> weight;
  std::vector<Edge> edges;
  std::vector<Tet> cells;
  std::vector<Face> skin;
  std::vector<FleshContact> contacts;
  bool addContact(const Project &, int a, int b);
  void build(const Project &);
  void step(const Project &, int grabbed = -1, Vec goal = {});
  QByteArray obj() const;
};
} // namespace bfs
