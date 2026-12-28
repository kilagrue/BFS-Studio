#pragma once
#include "model.h"
namespace bfs {
// Build a separate display mesh. Keep the simulation and bind topology intact.
Body fusedSkin(const Body &source);
} // namespace bfs
