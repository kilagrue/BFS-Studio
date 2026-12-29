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

## 步态

在 Linux 运行包目录执行以下命令，两个输出目录须尚未存在。

```sh
python3 examples/gait.py ./bfs-cli walking walk
python3 examples/gait.py ./bfs-cli running run
```

[行走](examples/walk.json)和[跑步](examples/run.json)示例使用同一套标准人型。每个目录含 actor.bfs4、clip.json、motion.json 和一周期透明序列帧。相机沿 Z 跟随角色，实际世界位移保留在动作数据中。以行走为例，CLI 请求顺序如下。

```json
{"apiVersion":1,"requestId":"actor","op":"skeleton.create","shape":{"footWidth":100}}
{"apiVersion":1,"requestId":"cycle","op":"motion.create","expectedRevision":1,"clip":{"fps":30,"frames":36,"loop":true,"gait":{"mode":"walk","stride":6},"layers":[],"constraints":[]}}
{"apiVersion":1,"requestId":"bake","op":"motion.bake"}
{"apiVersion":1,"requestId":"step","op":"motion.sample","expectedRevision":2,"time":0.3}
```

一个周期包含左右各一步。clip.gait 的 mode 必填，其他参数可选。世界 Y 轴向上，沿正 Z 前进。

| 参数 | 范围或含义 | walk 默认 | run 默认 |
|---|---|---|---|
| stride | 每周期位移 0.1 至 16 | 6 | 11 |
| lift | 摆动脚最大抬升 0.05 至 3 | 0.68 | 1.7 |
| floor | 水平地面高度 −1000 至 1000 | 0 | 0 |
| sway | 骨盆侧摆幅度 0 至 1 | 0.38 | 0.17 |
| swing | 上臂摆幅 0 至 55 度 | 21 | 32 |
| travel | 是否累加世界位移 | true | true |

步态先建立标准下肢姿态并调整根骨高度，再求解两条腿的 IK，抵消小腿转动以保持脚掌方向，最后叠加 layers 和 constraints。覆盖根骨或下肢会影响锁脚，最终探针反映叠加后的结果。行走和跑步的单脚支撑时间分别占周期的 61% 和 37%。仅支持平地标准骨架，不含地形适配或动态平衡求解。行进距离超过 9000 时应重新定位角色或使用原地模式。

motion.sample 及烘焙帧的 gait 包含累计距离 distance、实际前进量 travelZ、骨盆额外下调量 pelvisDrop、重心估算 centerOfMass 和左右脚 feet。每只脚记录支撑状态 stance、目标与实测脚踝位置 target 和 ankle、误差 error 以及肉体网格的足底测点 sole。重心按绑定姿态四面体体积加权，假定密度均匀，未计入附加表面或装备。

motion.bake 的 gaitStats 汇总双脚腾空帧数 airFrames、支撑区间相对首帧的脚踝最大水平漂移 maxStanceDrift、支撑脚最大高度误差 maxStanceHeightError 和最大穿地深度 maxPenetration。原地模式测漂移时会还原虚拟前进量。循环接缝 seam.rootDistance 扣除了计划前进量。平滑渲染表面与肉体测点可能存在偏差。
