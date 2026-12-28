# BFS 0.10 · 关节协调与反向运动学

从 Linux 运行包根目录执行。用新目录防止输出重名，demo 内有参考结果。构建选项沿用 README.md 和 JNI.md。

```sh
mkdir trial && cd trial
../bfs-cli < ../examples/rig.jsonl > results.jsonl
../bfs-viewer reach.bfs4
```

## 指定世界目标

以下两行可在新会话中直接执行。骨链从近端到远端列出，每一项必须是上一项的直接子骨。目标是最后一根骨的末端。人型模板中 forearm_L 末端为左腕，hand_L 末端为左手尖。坐标和左右约定见 POSE.md。

```json
{"apiVersion":1,"requestId":"init","op":"skeleton.create"}
{"apiVersion":1,"requestId":"wrist","op":"ik.solve","expectedRevision":1,"chain":["upperArm_L","forearm_L"],"target":[5.7,7.15,0.6],"pole":[6,2,0]}
```

双骨链用解析解。pole 是用来选择关节弯曲方向的世界点，未指定时优先使用当前关节位置。共线时选取稳定的垂直方向。三至 64 骨使用 FABRIK，最多迭代 96 次，pole 引导初始弯曲平面。根部固定，骨长不变。不可达目标仍返回并提交近似姿态。

## 组合求解

rig.solve 需要 expectedRevision 和 constraints 数组，1–64 条。每条规则只执行一次，按顺序读写临时姿态。最后统一提交，非法字段、无效引用或版本冲突均不会修改模型。每次调用成功只递增一次版本。把限位放在所有写入该关节的规则之后。保存 BFS4 会保留姿态，规则保存在调用者的 JSON 中，下一帧需再次提交。

|type|参数及语义|
|---|---|
|ik|与 ik.solve 的 chain、target 和可选 pole 相同|
|aim|bone、target、可选 axis。将骨骼的局部正轴指向世界点，默认 x。模板头部朝向请用 z。只旋转该骨，不驱动眼球。|
|driver|source、sourceAxis、bone、axis，以及 ratio 或 curve 二选一。取源姿态相对静止状态的指定轴有符号扭转角，乘比例或按输入升序的 2–64 个角度对分段线性插值。曲线两端保持端点值。输出覆盖目标骨的局部姿态。|
|mirror|source、bone、axis。对源局部姿态做镜像，axis 是反射平面的法线。模板左右肢体在局部 XY 平面内的弯曲可用 y 反转 Z 旋转。静止骨架和根平移不变。|
|limit|bone、axis、min、max。投影为单轴铰链，再限制有符号角度，其他轴旋转被清除。范围为 −180 至 180 度。|

轴仅接受 x、y、z。示例见 examples/rig.jsonl。此版本不自动推断人体关节限位，不进行全身多目标最优化或自碰撞修正。

## 诊断与判定

CLI 返回 result.constraints。ik 的 actual、residual 根据整个批次完成后的末端位置计算。inReach 只考虑几何长度范围，converged 判断最终误差是否小于 0.001 场景单位。aim 的 angleErrorDeg 是最终方向误差，小于 0.01 度视为收敛。driver 和 limit 的角度是该规则执行时的值。ok 为真仅表示指令被执行，仍需检查 converged、invalidCells 和 warnings。若不满意，使用之前保存的工程或姿态恢复。

## JNI / C

Java 调用 engine.solve(revision, constraintsJson)，第二个参数为规则数组的 JSON 字符串。返回 UTF-8 解码后的 JSON 字符串，含 revision 和 constraints。求解会重建当前模拟并清零速度。原有 ABI 版本保持 1，使用新版 JAR 时请配套新版共享库。

```java
String rules = """
    [{"type":"ik","chain":["upperArm_L","forearm_L"],
      "target":[5.7,7.15,0.6],"pole":[6,2,0]}]
    """;
String report = engine.solve(revision, rules);
```

C 调用 bfs_solve(handle, constraints, size, expected, &out)。成功返回新版本，输出需用 bfs_free 释放一次。失败返回负数，按 JNI.md 读取错误。
