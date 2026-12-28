#pragma once
#include "model.h"
#include <QJsonArray>
#include <QJsonObject>
namespace bfs {
using O = QJsonObject;
using A = QJsonArray;
using S = QString;
using J = QJsonValue;
const QStringList layers = {"bones", "flesh", "skins"};
struct Compiled {
  Project project;
  QStringList order;
};

[[noreturn]] void fail(S, S, S);
void fields(O, S, QStringList, bool required = true);
S ident(J, S);
int number(J, S, int, int, int scale = 1);
Compiled compileModel(O);
} // namespace bfs

namespace bfs {
O migrate(Project);
O patch(O, A);
} // namespace bfs
