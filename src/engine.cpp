#include "bfs_api.h"
#include "compile.h"
#include "render.h"
#include "rig.h"
#include <QBuffer>
#include <cstring>
#include <memory>
#include <mutex>
#include <unordered_map>
using namespace bfs;
namespace {
struct Engine {
  std::mutex mutex;
  O model;
  int revision = 0;
  Body body;
  Project project;
  int replace(O value, int rev) {
    auto compiled = compileModel(value);
    Body fresh;
    fresh.build(compiled.project);
    project = std::move(compiled.project);
    body = std::move(fresh);
    model = std::move(value);
    return revision = rev;
  }
};
std::mutex registry;
std::unordered_map<bfs_handle, std::shared_ptr<Engine>> live;
bfs_handle nextId = 1;
thread_local char last[1024];
int error(const char *msg) {
  std::snprintf(last, sizeof last, "%s", msg);
  return -1;
}
template <class F>
int call(bfs_handle id, F fn, bool loading = false) noexcept {
  try {
    std::shared_ptr<Engine> ptr;
    {
      std::lock_guard lock(registry);
      auto it = live.find(id);
      if (it == live.end())
        return error("Invalid or closed handle");
      ptr = it->second;
    }
    std::lock_guard lock(ptr->mutex);
    if (!loading && !ptr->revision)
      return error("Load a model first");
    return fn(*ptr);
  } catch (const O &e) {
    try {
      return error(QJsonDocument(e).toJson(QJsonDocument::Compact).constData());
    } catch (...) {
      return error("Invalid model");
    }
  } catch (...) {
    return error("Native operation failed");
  }
}
QJsonDocument parse(const char *data, int size) {
  if (!data || size <= 0 || size > 262144)
    fail("SIZE", "", "Expected 1..262144 bytes");
  auto doc = QJsonDocument::fromJson(QByteArray(data, size));
  if (doc.isNull())
    fail("JSON", "", "Invalid JSON");
  return doc;
}
int copyBytes(const QByteArray &data, bfs_bytes *out) {
  if (!out)
    return error("Missing output");
  auto bytes = new unsigned char[data.size()];
  memcpy(bytes, data.constData(), data.size());
  *out = {bytes, int(data.size())};
  return 0;
}
} // namespace
int bfs_version() { return 1; }
const char *bfs_error() { return last; }
bfs_handle bfs_create() {
  try {
    std::lock_guard lock(registry);
    auto id = nextId++;
    live.emplace(id, std::make_shared<Engine>());
    return id;
  } catch (...) {
    error("Allocation failed");
    return 0;
  }
}
int bfs_destroy(bfs_handle id) {
  try {
    std::lock_guard lock(registry);
    return live.erase(id) ? 0 : error("Invalid or closed handle");
  } catch (...) {
    return error("Destroy failed");
  }
}
int bfs_load(bfs_handle id, const char *data, int size) {
  return call(
      id,
      [&](Engine &e) {
        auto root = parse(data, size).object();
        int rev = e.revision + 1;
        if (root["format"] == "BFS4")
          return e.replace(root["model"].toObject(),
                           std::max(rev, number(root["revision"], "/revision",
                                                1, 2000000000)));
        if (root["op"] == "create" && root["apiVersion"].toInt() == 1)
          return e.replace(root["model"].toObject(), rev);
        Project p;
        if (!p.decode(QByteArray(data, size)))
          return error("Expected BFS, BFS4 or create request");
        return e.replace(migrate(p), rev);
      },
      true);
}
int bfs_apply(bfs_handle id, const char *data, int size, int expected) {
  return call(id, [&](Engine &e) {
    if (expected != e.revision)
      return error("STALE revision");
    return e.replace(patch(e.model, parse(data, size).array()), expected + 1);
  });
}
int bfs_step(bfs_handle id, int ticks) {
  return call(id, [&](Engine &e) {
    if (ticks < 1 || ticks > 1200)
      return error("Expected 1..1200 simulation steps");
    for (int i = 0; i < ticks; i++)
      e.body.step(e.project);
    return 0;
  });
}
int bfs_reset(bfs_handle id) {
  return call(id, [](Engine &e) {
    Body b;
    b.build(e.project);
    e.body = std::move(b);
    return 0;
  });
}
int bfs_mesh(bfs_handle id, void *dst, int capacity) {
  return call(id, [&](Engine &e) {
    auto &b = e.body;
    int n = b.points.size(), m = b.skin.size(), bytes = 8 + 12 * (n + m);
    if (!dst && capacity == 0)
      return bytes;
    if (!dst || capacity < bytes)
      return error("Insufficient mesh buffer");
    auto cursor = static_cast<unsigned char *>(dst);
    auto put = [&](auto value) {
      static_assert(sizeof(value) == 4);
      memcpy(cursor, &value, 4);
      cursor += 4;
    };
    put(n);
    put(m);
    for (auto v : b.points) {
      put(v.x());
      put(v.y());
      put(v.z());
    }
    for (auto f : b.skin) {
      put(f.a);
      put(f.b);
      put(f.c);
    }
    return bytes;
  });
}
int bfs_save(bfs_handle id, bfs_bytes *out) {
  return call(id, [&](Engine &e) {
    return copyBytes(
        QJsonDocument(
            O{{"format", "BFS4"}, {"revision", e.revision}, {"model", e.model}})
            .toJson(),
        out);
  });
}
int bfs_png(bfs_handle id, int width, int height, int yaw, int pitch,
            int perspective, bfs_bytes *out) {
  return call(id, [&](Engine &e) {
    if (width < 32 || height < 32 || width > 2048 || height > 2048 ||
        yaw < -180 || yaw > 180 || pitch < -90 || pitch > 90)
      return error("Invalid camera");
    Camera c;
    c.width = width;
    c.height = height;
    c.yaw = yaw;
    c.pitch = pitch;
    c.perspective = perspective;
    auto image = render(snapshot(e.project, e.body), c);
    QByteArray data;
    QBuffer buf(&data);
    buf.open(QIODevice::WriteOnly);
    if (!image.save(&buf, "PNG"))
      return error("PNG failed");
    return copyBytes(data, out);
  });
}
void bfs_free(bfs_bytes bytes) { delete[] bytes.data; }
int bfs_solve(bfs_handle id, const char *data, int size, int expected,
              bfs_bytes *out) {
  return call(id, [&](Engine &e) {
    if (!out)
      return error("Missing output");
    if (expected != e.revision)
      return error("STALE revision");
    auto result = solveRig(e.model, parse(data, size).array());
    auto bytes = QJsonDocument(O{{"revision", expected + 1},
                                 {"constraints", result.reports}})
                     .toJson(QJsonDocument::Compact);
    auto ptr = std::make_unique<unsigned char[]>(bytes.size());
    std::memcpy(ptr.get(), bytes.constData(), bytes.size());
    int revision = e.replace(result.model, expected + 1);
    *out = {ptr.release(), int(bytes.size())};
    return revision;
  });
}
