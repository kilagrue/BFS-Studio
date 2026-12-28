# BFS 0.4 · AI 建模接口 v1

bfs-cli 是供宿主调用的本地工具。无需显示器、模型密钥或网络。宿主将 AI 生成的参数按 request.schema.json 校验后，送入常驻进程的标准输入。每行一个 UTF-8 JSON 对象，每行返回一个 JSON 结果并刷新。最大请求 262144 字节。examples/ai-create.json 为易读格式，传入前需压缩成一行。

## Linux x86-64 快速验证
预编译包在 Debian 13 和 Qt 6.8.2 上构建，需要 libqt6gui6 及其依赖。解压后在一个全新的输出目录运行以下命令。

```sh
mkdir run && cd run
../bfs-cli < ../examples/session.jsonl > replies.jsonl
cat replies.jsonl
```

应得到六条成功响应以及 arm.bfs4、arm.obj、arm.bfs。包内 demo 目录提供参考结果。每条响应都要检查 ok，进程退出码不代表业务成功。

## 源码构建
需要 C++20、CMake 3.20+、Qt 6.4+ Core 和 Gui 开发库。Python 3 用于协议集成测试。可选 -DBFS_EDITOR=ON 同时构建 0.3 桌面编辑器，需要 Qt Widgets。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## 会话语义
一进程只持有一个活动模型。每条请求包含 apiVersion=1、requestId、op。标识符以英文字母开头，可含字母、数字、下划线和短横线，最长 64 字符。最近 128 个有效请求 ID 在进程内缓存，包括操作失败的响应。重试相同输入返回原始响应，修改请求必须换 ID。读取最新状态也需新 ID。失败时返回 error.code、path 和 message。revision 从 0 开始。

|op|输入和行为|
|---|---|
|capabilities|查询能力和限制。范围数组为最小、最大、步长。|
|validate|传 model，执行引用校验和网格生成，不改状态。|
|create|传 model，成功后替换当前模型并递增版本。|
|inspect|返回完整 model、关节端点、包围盒、网格数量及独立封口警告。|
|apply|传 expectedRevision 及 changes，按顺序覆盖指定 id 的 set 字段，最终统一校验。整批成功只递增一次。不能更改 ID、增删对象。|
|save|传 file，保存含 ID 和版本的 .bfs4。|
|load|传 file，载入 .bfs4 或旧 .bfs，替换当前模型。版本取文件版本和当前版本加一的较大者，旧版分配新 ID。|
|export|传 file，导出静态几何 .obj 或桌面兼容 .bfs，二者均不保留稳定 ID。|

启动进程时由宿主指定专用工作目录。文件名主体仅允许英文字母、数字、下划线和短横线，最长 80 字符。写入请用新文件名。进程退出、create 或 load 会丢弃未保存状态。

## 建模约束
单根树，最多 64 根骨，父骨可写在子骨之后。三层对象共用唯一 ID 空间。每骨恰好一肉，每肉恰好一皮。length 和 radius 使用场景单位，分别为 1–6 和 0.2–1.2，程序强制步长 0.1。初始方向为局部 +X，bendDeg 绕 Z，yawDeg 绕 Y，整数度 ±180。刚度和阻尼为 0–100 整数。皮色为 #RRGGBB。连接受限时保留独立封口，仍可能互穿。Schema 校验结构，跨对象关系、步长和修改后的完整模型由程序校验。当前为静态建模接口，尚无渲染或模拟步进命令。
