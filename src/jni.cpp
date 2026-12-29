#include "bfs_Engine.h"
#include "bfs_api.h"
#include <climits>
static void raise(JNIEnv *env, const char *msg) {
  auto type = env->FindClass("java/lang/IllegalStateException");
  if (type)
    env->ThrowNew(type, msg);
}
jint Java_bfs_Engine_version(JNIEnv *, jclass) { return bfs_version(); }
jlong Java_bfs_Engine_create(JNIEnv *env, jclass) {
  auto id = bfs_create();
  if (!id)
    raise(env, bfs_error());
  return id;
}
void Java_bfs_Engine_destroy(JNIEnv *env, jclass, jlong id) {
  if (bfs_destroy(id) < 0)
    raise(env, bfs_error());
}
jint Java_bfs_Engine_input(JNIEnv *env, jclass, jlong id, jbyteArray arr,
                           jint expected) {
  if (!arr) {
    raise(env, "Missing input");
    return -1;
  }
  int n = env->GetArrayLength(arr);
  if (n < 1 || n > 262144) {
    raise(env, "Invalid input length");
    return -1;
  }
  auto ptr = env->GetByteArrayElements(arr, nullptr);
  if (!ptr)
    return -1;
  auto data = reinterpret_cast<const char *>(ptr);
  int result =
      expected == -1 ? bfs_load(id, data, n) : bfs_apply(id, data, n, expected);
  env->ReleaseByteArrayElements(arr, ptr, JNI_ABORT);
  if (result < 0)
    raise(env, bfs_error());
  return result;
}
void Java_bfs_Engine_simulate(JNIEnv *env, jclass, jlong id, jint ticks) {
  if ((ticks ? bfs_step(id, ticks) : bfs_reset(id)) < 0)
    raise(env, bfs_error());
}
jint Java_bfs_Engine_meshData(JNIEnv *env, jclass, jlong id, jobject dst) {
  void *p = dst ? env->GetDirectBufferAddress(dst) : nullptr;
  auto capacity = dst ? env->GetDirectBufferCapacity(dst) : 0;
  if (dst && (!p || capacity <= 0 || capacity > INT_MAX)) {
    raise(env, "Invalid direct buffer");
    return -1;
  }
  int n = bfs_mesh(id, p, int(capacity));
  if (n < 0)
    raise(env, bfs_error());
  return n;
}
jbyteArray Java_bfs_Engine_output(JNIEnv *env, jclass, jlong id, jboolean save,
                                  jint w, jint h, jint yaw, jint pitch,
                                  jboolean perspective) {
  bfs_bytes out{};
  int result = save ? bfs_save(id, &out)
                    : bfs_png(id, w, h, yaw, pitch, perspective, &out);
  if (result < 0) {
    raise(env, bfs_error());
    return nullptr;
  }
  auto arr = env->NewByteArray(out.size);
  if (arr)
    env->SetByteArrayRegion(arr, 0, out.size,
                            reinterpret_cast<const jbyte *>(out.data));
  bfs_free(out);
  return arr;
}
jbyteArray Java_bfs_Engine_solveBytes(JNIEnv *env, jclass, jlong id,
                                      jbyteArray input, jint expected) {
  int n = input ? env->GetArrayLength(input) : 0;
  if (n < 1 || n > 262144) {
    raise(env, "Invalid input length");
    return nullptr;
  }
  auto src = env->GetByteArrayElements(input, nullptr);
  if (!src)
    return nullptr;
  bfs_bytes out{};
  int rev =
      bfs_solve(id, reinterpret_cast<const char *>(src), n, expected, &out);
  env->ReleaseByteArrayElements(input, src, JNI_ABORT);
  if (rev < 0) {
    raise(env, bfs_error());
    return nullptr;
  }
  auto result = env->NewByteArray(out.size);
  if (result)
    env->SetByteArrayRegion(result, 0, out.size,
                            reinterpret_cast<const jbyte *>(out.data));
  bfs_free(out);
  return result;
}

void Java_bfs_Engine_setPairs(JNIEnv *env, jclass, jlong id, jbyteArray input) {
  int n = input ? env->GetArrayLength(input) : 0;
  if (n < 1 || n > 262144)
    return raise(env, "Invalid input length");
  auto ptr = env->GetByteArrayElements(input, nullptr);
  if (!ptr)
    return;
  int result = bfs_set_contacts(id, reinterpret_cast<const char *>(ptr), n);
  env->ReleaseByteArrayElements(input, ptr, JNI_ABORT);
  if (result < 0)
    raise(env, bfs_error());
}
jbyteArray Java_bfs_Engine_contactBytes(JNIEnv *env, jclass, jlong id) {
  bfs_bytes out{};
  if (bfs_contacts(id, &out) < 0) {
    raise(env, bfs_error());
    return nullptr;
  }
  auto arr = env->NewByteArray(out.size);
  if (arr)
    env->SetByteArrayRegion(arr, 0, out.size,
                            reinterpret_cast<const jbyte *>(out.data));
  bfs_free(out);
  return arr;
}
