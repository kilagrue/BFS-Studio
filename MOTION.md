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

## 动作序列与图集

运行 `python3 examples/atlas.py build/bfs-cli demo22`，输出目录须尚未创建。示例从站立过渡到走、跑、跳、停，生成 actor.bfs4、clip.json、motion.json、atlas.png 和 atlas.json。重放时先 load 角色，再把 clip.json 作为 motion.create 的 clip，附当前 expectedRevision。

序列 clip 包含 fps（1–120）、可选地面高度 floor 和 segments（1–32 段）。每段包含普通 clip 和输出帧数 frames（2–600），禁止嵌套。speed（0.05–8，默认 1）改变源时间采样速度，不改变段长。非循环片段到末尾后保持。blend 指与前段重叠的帧数，默认 0，首段须为 0，必须小于本段长度且不能产生三段重叠。总帧数等于各段长度之和减去重叠帧数，最多 600。

可指定普通 overlay 片段和不重复的 bones 列表，按 weight（默认 1）混入所选骨骼的局部旋转。叠加与主片段共享局部时间。段间使用平滑权重和四元数球面插值，沿 Z 轴累加混合位移，重叠区的子帧按相邻帧线性插值。motion.sample 及 motion.bake 的每帧 transition 提供从 0 开始的 segment、局部秒数 localTime、入段权重 weight，启用 floor 后还提供向上修正量 floorCorrection。默认只修正脚底穿地，可启用下方的过渡锁脚功能。序列不返回源片段的 IK 汇总。

创建动作后可调用只读导出操作，文件名须未使用。

```json
{"apiVersion":1,"requestId":"sheet","op":"motion.atlas","file":"atlas.png","width":160,"height":208,"columns":10,"yaws":[-60,0,90],"focus":[0,9,0],"orthoHeight":21,"followZ":true}
```

每格宽高 32–512 像素，按 yaws 顺序分区，每区逐行排列。视角数 1–8，角度为 −180 到 180 的整数。columns 不超过动作帧数。followZ 默认开启，将根骨 Z 加到 focus 的 Z。每次最多 600 个有效画格，图集单边最多 8192 像素，总面积最多 16777216 像素。返回清单的 edgeCells 和 emptyCells 分别列出触边和全透明画格，每项为 [视角索引, 帧索引]，均从 0 开始。视角 j 第 i 帧左上角像素为 `(i % columns * cellWidth, (j * rowsPerView + floor(i / columns)) * cellHeight)`。

## 过渡锁脚

在序列 clip 中设置 `"floor": 0, "lockFeet": true` 即可启用，示例见 examples/atlas.py。省略 lockFeet 时保持原动作。指定此字段需要 floor，开启后左右腿均须具备 thigh、shin、foot 父子链和对应的 _L、_R 后缀。

创建序列时，系统先按输出帧率采样原动作。脚底离地不超过 0.045 模型单位视为近地。与混合区间相交且连续至少两帧的近地段，以首帧脚踝的世界 XZ 位置为目标。水平修正最多 0.95 模型单位，腿长不足时再缩小修正。离地后最多用三帧释放修正。子帧线性插值修正量，重新求解腿部 IK，并保持脚部世界朝向。滑行、原地跑等有意让脚相对地面移动的动作建议关闭此选项。

带 floor 的序列在 motion.sample 和 motion.bake 的 transition.feet 下按 L、R 返回 ankle、clearance、near。应用修正时还会出现 ankleOffsets 和 legIK，腿长受限时标记 limited_L 或 limited_R。烘焙时连续近地的脚会附带 horizontalStep，表示该脚与上一帧之间的水平位移。

motion.bake 的 contactStats 汇总左右脚近地帧对数 intervals、累计水平距离 horizontalDistance、最大单步位移 maxStep、对应的结束帧 peakFrame（从 0 开始）和 peakSide，以及求解未收敛次数 failedLocks。没有正位移时峰值帧为 -1。比较时使用相同帧率和动作，先核对 intervals，再比较距离。这个指标也会计入脚掌滚动带来的踝部位移。
