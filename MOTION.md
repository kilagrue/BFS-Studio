# 用动作函数生成序列帧

在 Linux 运行包根目录执行以下命令。源码构建时将 ./bfs-cli 换成构建目录里的可执行文件。输出目录必须尚未创建。

```sh
python3 examples/render_motion.py ./bfs-cli frames
```

[挥手示例](examples/wave-motion.json) 以 24 fps 输出 48 张透明 PNG 、动作数据 motion.json 和逐帧诊断 tissue.json。修改示例中手腕目标的 amplitude 可改变挥手幅度。修改后检查每帧的 invalidCells，极端姿态可能造成网格翻转或塌陷。

## AI 调用顺序

在同一个 [CLI 会话](API.md) 中先创建或载入角色，再依次调用以下操作。

1. motion.create 传入 clip 和 expectedRevision，捕获当前模型作为采样基准。
2. motion.bake 只读返回 ids 和 frames。每帧的 rotations 按 ids 排列，另含 time 和根位移 offset。用 failedGoals 和 maxIKResidual 检查求解结果。循环动作的 seam 比较未回绕的终点与起点，报告 maxRotationDeg 和 rootDistance。
3. motion.sample 传入 time（秒）和最新 expectedRevision，应用指定姿态并递增版本。可任意跳帧，每次均从基准姿态求解。用 pose.get 读矩阵，再调用 render。正交相机的 options.orthoHeight 固定可视高度，focus 指定取景中心，默认原点。

修改模型、重设姿态或单独求解骨架后需重新创建动作。请另存 clip 和基准模型，.bfs4 只保存当前模型状态。动作采样不累计上一帧的物理状态。

## clip 参数

frames 为 2 至 600，fps 为 1 至 120。loop 为真时相位取 time × fps / frames 的小数部分，末帧不重复首帧。非循环时相位为 time × fps / (frames − 1)，到终点后保持。

layers 按顺序混合，每层指定 bone、mode（replace 或 add）、weight（0 至 1）及以下一项。

- euler 为 Qt 的 XYZ 欧拉角三元组，单位为度。
- offset 是根骨位移三元组。
- keys 为按相位严格递增的 [相位, [x,y,z,w]] 数组，四元数之间用球面线性插值，范围外保持端点。

constraints 沿用[骨架约束](RIG.md)。target、pole、euler 和 offset 的各分量可填常数、三次贝塞尔控制值或周期函数，例如 `{"bezier":[0,0,1,1]}` 和 `{"wave":"sin","base":0,"amplitude":10,"cycles":2,"phase":0}`。wave 也支持 cos，phase 单位为度，cycles 表示整个动作内的周期数。
