#pragma once
#include "pose.h"
#include "render.h"
namespace bfs {
QStringList handChannels();
void validateHands(J, const QStringList &);
O handRig(const Compiled &, const Body &, Surface *mesh = nullptr);
O footContacts(const Compiled &, const Body &, float floor);
} // namespace bfs
