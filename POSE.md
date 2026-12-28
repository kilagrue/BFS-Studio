# BFS 0.9 · 姿态矩阵与探针

在 Linux 发布包根目录执行下列命令。使用新目录避免覆盖同名输出。demo 含参考输出和完整响应。

```sh
mkdir motion && cd motion
../bfs-cli < ../examples/pose.jsonl > results.jsonl
../bfs-viewer wave.bfs4
```

## API v1 扩展
继续使用 API.md 中的 JSON Lines 会话、唯一 requestId 和事务规则。写操作会推进 revision，读取不会。以下四条可以在空会话中按顺序运行。

```json
{"apiVersion":1,"requestId":"a","op":"skeleton.create"}
{"apiVersion":1,"requestId":"b","op":"pose.set","expectedRevision":1,"rotations":{"upperArm_L":[0,0,66],"forearm_L":[0,0,80],"hand_L":[0,0,20]}}
{"apiVersion":1,"requestId":"c","op":"pose.matrix","ids":["hand_L"]}
{"apiVersion":1,"requestId":"d","op":"probe.read","probes":[{"bone":"hand_L","type":"end"},{"bone":"hand_L","type":"distance","other":"head"}]}
```

- skeleton.create 替换当前模型，生成 21 骨人型模板。骨盆为根，+Y 向上，+Z 朝前，正视时角色左侧在屏幕右方。_L 和 _R 按角色自身左右命名。模板用于测试动作，单位为场景单位。
- pose.set 以骨 ID 为键，仅替换列出的相对旋转。三元组是 [X,Y,Z] 角度，分量 ±360°，按 Ry Rx Rz 合成。四元组是 [x,y,z,w] 单位四元数，长度误差容许 0.001。可选 offset 为根的世界坐标，每轴 ±10000，单独平移时 rotations 传空对象。pose.reset 只需 expectedRevision，清空所有姿态并把根移回原点。
- pose.get 读取局部姿态四元数、世界四元数、起止点和根偏移。pose.matrix 返回 local 和 world。均可选 ids 数组，省略即全部。矩阵按行输出，采用列向量，末列为平移。骨沿自身 +X，局部矩阵为 T × Ry(yawDeg) × Rz(bendDeg) × Rpose，非根平移为父骨长度沿父骨 +X。世界矩阵为父世界矩阵乘局部矩阵。
- probe.read 批量读取 1–256 个即时探针，结果顺序与输入相同。start、end、direction、lengthError 分别返回世界起点、终点、单位轴向、骨长绝对误差。distance 和 angle 需指定 other，分别返回两骨末端距离和正向轴夹角（0–180 度），并非解剖关节角。
- diagnose 返回当前骨架与网格概况。maxLengthError 为最大骨长误差，invalidCells 为相对静止网格翻转或塌陷的四面体数。SEPARATE_CAPS 指未焊接的关节数。未检查碰撞、滑步、关节限位或面部遮挡。

## 跨端
BFS4 的 bone 对象新增可选 pose 四元组和根专用 offset。CLI 与 JNI apply 可用 set 写入这两个字段。新姿态命令仅直接暴露于 CLI。编辑器、渲染器、JNI 可加载保存的姿态。拖动三轴手柄会将该骨的姿态旋转清零并重新设定静止方向。旧 .bfs 不保存姿态。静止拓扑保持不变，已焊接的截面使用相邻骨旋转差值的中间旋转。极端弯折可能翻转，诊断只报告，不自动纠正。

当前命令按单个姿态采样。没有时间轴、自动 IK、连续动力学状态传递和固定序列构图。每张示例图分别自动取景。
