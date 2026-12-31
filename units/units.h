#pragma once
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QVector3D>
#include <map>
namespace bfs::units {
std::vector<QStringList> boundary(const QStringList &v);
using O = QJsonObject;
using A = QJsonArray;
using S = QString;
using J = QJsonValue;
using Vec = QVector3D;
enum class Kind {
  Link,
  Slider,
  Hinge,
  Ball,
  RigidTet,
  RigidHex,
  SoftTet,
  SoftHex,
  Triangle,
  Quad,
  Strand,
  Shell
};
struct Cell {
  Kind kind;
  QStringList points;
  S host;
  double volume = 0, mass = 0;
  O source;
};
O catalog();
struct Motion {
  struct Reaction {
    Vec impulseNs, momentNms;
  };
  bool collectReactions = false;
  std::map<S, Reaction> reactions;
  struct Sample {
    Vec x, v, goal;
  };
  std::map<S, Sample> samples;
  O controls, activation;
  double time = 0;
  S driven;
  std::map<S, double> rates;
  double angularSpeed = 0;
};
struct Model {
  std::map<S, Vec> points;
  std::map<S, Cell> cells;
  O source;
  static Model compile(O input);
  O probe(S id = {}) const;
  O pose(const O &controls) const;
  O driveBall(const O &req, Motion &state) const;
  O rigidImpulse(const O &req) const;
  O massProperties(const Cell &cell) const;
  A rigidContacts(const O &world) const;
  O driveChain(const O &req, Motion &state) const;
  O balance(const O &request, Motion *motion = nullptr) const;
  O attachments() const;
  O grow(const O &req, O &report) const;
  O deform(const O &controls, Motion *state = nullptr, double dt = 0,
           double omega = 0, double damping = 0,
           const O &activation = {}, double contactToleranceMM = 0,
           Motion *initial = nullptr) const;
  O step(Motion &state, const O &request) const;
};
} // namespace bfs::units
