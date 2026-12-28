# BFS Engine 0.7 · 桌面 JVM

Linux x86-64 包在 Debian 13、OpenJDK 21、Qt 6.8.2 上验证。JAR 的目标为 Java 17。用完整 JDK 17+ 执行源码示例。运行时需 Qt 6 Core 和 Gui，无需桌面或显示器。Android 尚未适配。

## 运行
解压后在包根目录执行。示例需要 pose.png 和 pose.bfs4 不存在。

```sh
java -Djava.library.path=. -cp bfs.jar examples/Demo.java
java -Xcheck:jni -Djava.library.path=. -cp bfs.jar tests/EngineTest.java examples
```

应用将 bfs.jar 加入 classpath，启动 JVM 时把 libbfs_jni.so 所在目录加入 java.library.path。用 try-with-resources 或 Kotlin use 释放每个实例。下列 Kotlin/JVM 代码展示调用方式。

```kotlin
bfs.Engine().use { engine ->
    engine.load(java.io.File("examples/arm.bfs4").readBytes())
    engine.step(60)
    val png = engine.render(800, 600, 30, 20, true)
    java.io.File("frame.png").writeBytes(png)
}
```

## 方法与状态

- load(byte[]) 接受 UTF-8 的旧版 .bfs、.bfs4 或单个 create 请求。返回当前版本号。加载已有工程时取文件版本与实例上次版本加一的较大值。
- apply(int, String) 接受当前版本和 API.md 中的 changes 数组 JSON。整批成功后重建静止网格、清空速度并返回新版本。校验失败时保持旧状态。JNI 直接调用不提供 CLI 请求 ID 缓存。
- step(int) 推进 1 至 1200 步，每步 1/120 秒。reset() 恢复当前模型的静止形状。二者均不改变参数版本。
- meshSize() 返回所需字节数。mesh() 分配 Java 直接缓冲区。meshInto(buffer) 可重复利用可写直接缓冲区，从头写入，position 置零，limit 为实际字节数。拓扑改变后先查询容量。使用本机字节序，前两个 int32 是节点数 N 和三角形数 M，随后为 N 组 float32 XYZ 和 M 组 int32 三角形零基索引。共 8 + 12 × (N + M) 字节。节点包含内部节点，三角形仅为皮表面。快照是副本，close 后仍有效，复用同一缓冲区会覆盖原内容。
- render(width,height,yaw,pitch,perspective) 返回当前形变状态的透明 PNG 字节。宽高 32–2048，水平角 ±180，俯仰角 ±90，角度均为整数度。save() 仅保存参数和版本为 BFS4 字节，不保存瞬时形变。
- 同步调用，同一实例串行，不同实例可并行。耗时方法请在工作线程执行。close() 可重复调用。无效操作抛出 IllegalStateException 或 IllegalArgumentException。

## C ABI 1
头文件 src/bfs_api.h。句柄为 uint64_t，创建失败返回 0，其他带状态的函数负值表示失败，立即读取线程本地 bfs_error()。load/apply 返回版本，mesh 传 NULL 和 0 查询字节数，实际写入时返回字节数。save/png 成功时返回 0，调用者须把输出的 bfs_bytes 交给 bfs_free 恰好一次。销毁句柄后新调用失败，已经取得实例的调用允许结束。不同线程不得并发写同一输出缓冲区。

## 源码构建
设置 JAVA_HOME 指向完整的 JDK 17+，安装 Qt 6.4+ 开发库、CMake 3.20+、C++20 编译器及 Python 3。可追加 -DBFS_EDITOR=ON -DBFS_VIEWER=ON 运行全部七组测试。

```sh
cmake -S . -B build -DBFS_JNI=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
java -Djava.library.path=build -cp build/bfs.jar examples/Demo.java
```

0.10 增加 [Engine.solve 和 bfs_solve](RIG.md)。
