#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef uint64_t bfs_handle;
typedef struct {
  unsigned char *data;
  int size;
} bfs_bytes;
int bfs_version(void);
const char *bfs_error(void);
bfs_handle bfs_create(void);
int bfs_destroy(bfs_handle handle);
int bfs_load(bfs_handle handle, const char *json, int size);
int bfs_apply(bfs_handle handle, const char *changes, int size, int expected);
int bfs_solve(bfs_handle handle, const char *constraints, int size,
              int expected, bfs_bytes *out);
int bfs_set_contacts(bfs_handle handle, const char *pairs, int size);
int bfs_contacts(bfs_handle handle, bfs_bytes *out);
int bfs_step(bfs_handle handle, int ticks);
int bfs_reset(bfs_handle handle);
int bfs_mesh(bfs_handle handle, void *dst, int capacity);
int bfs_save(bfs_handle handle, bfs_bytes *out);
int bfs_png(bfs_handle handle, int width, int height, int yaw, int pitch,
            int perspective, bfs_bytes *out);
void bfs_free(bfs_bytes bytes);
#ifdef __cplusplus
}
#endif
