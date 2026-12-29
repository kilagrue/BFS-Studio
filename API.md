# BFS 0.5 · AI 建模接口 v1

bfs-cli 是供宿主调用的本地工具。无需显示器、模型密钥或网络。宿主将 AI 生成的参数按 request.schema.json 校验后，送入常驻进程的标准输入。每行一个 UTF-8 JSON 对象，每行返回一个 JSON 结果并刷新。最大请求 262144 字节。examples/ai-create.json 为易读格式，传入前需压缩成一行。

## Linux x86-64 快速验证
预编译包在 Debian 13 和 Qt 6.8.2 上构建，需要 libqt6gui6 及其依赖。解压后在一个全新的输出目录运行以下命令。

```sh
mkdir run && cd run
../bfs-cli < ../examples/session.jsonl > replies.jsonl
cat replies.jsonl
```

应得到六条成功响应以及 arm.bfs4、arm.obj、arm.bfs。包内 demo 目录提供渲染参考图。每条响应都要检查 ok，进程退出码不代表业务成功。

## 源码构建
需要 C++20、CMake 3.20+、Qt 6.4+ Core 和 Gui 开发库。Python 3 用于协议集成测试。可选 -DBFS_EDITOR=ON 同时构建 0.8 桌面编辑器，需要 Qt Widgets。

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
单根树，最多 64 根骨，父骨可写在子骨之后。三层对象共用唯一 ID 空间。每骨恰好一肉，每肉恰好一皮。length 和 radius 使用场景单位，分别为 1–6 和 0.2–1.2，程序强制步长 0.1。初始方向为局部 +X，bendDeg 绕 Z，yawDeg 绕 Y，整数度 ±180。刚度和阻尼为 0–100 整数。皮色为 #RRGGBB。连接受限时保留独立封口，仍可能互穿。Schema 校验结构，跨对象关系、步长和修改后的完整模型由程序校验。支持静态模型渲染，尚无模拟步进命令。

## render · 静态 PNG
在创建或载入模型后发送一条请求。也可在全新目录中执行 ../bfs-cli < ../examples/render.jsonl 一次生成四个视角。

```json
{"apiVersion":1,"requestId":"shot1","op":"render","file":"shot.png","options":{"view":"perspective","width":960,"height":720,"yaw":30,"pitch":20,"light":100,"background":"transparent"}}
```

file 必须为未使用的 .png 本地文件名。options 可省略。返回 result.file 和 result.bytes，不改变 revision。宿主按文件名读取图片后可将其传给视觉模型，再发送 apply 和带新文件名及请求 ID 的 render。

|设置|范围与默认值|
|---|---|
|width、height|各 32–2048 像素，默认 960 × 720|
|view|front 默认正视、side 侧视、top 顶视均为正交。perspective 为透视|
|yaw、pitch|覆盖视角预设，分别为 −180 至 180、−90 至 90 度。正、侧、顶、透视预设依次为 (0,0)、(90,0)、(0,90)、(30,20)|
|fov|透视垂直视场角 15–100 度，默认 40|
|light|主光强度 0–200，默认 100。保留环境光|
|background|默认 transparent 或 #RRGGBB|

数值选项均为整数。CPU 渲染器只显示皮肤，按当前模型自动取景，相机距离保证全部顶点在相机前方。模型变动后构图可能变化。使用深度缓冲、平滑法线和每像素四个采样点。当前无自由相机位置、投影阴影、纹理或透明材质。

## 0.8 肉层可选字段

profile 是沿骨长 25%、37.5%、50%、62.5%、75% 五个位置的半径百分比，必须一次给出五个 50–150 范围的整数，默认均为 100。pins 是 0–31 的整数掩码，最低位控制第一圈，依次类推，默认 0。固定仅作用于指定圈，中心轴始终固定。下面的示例适用于新进程打开 examples/arm.bfs4 后的版本 2。运行中请使用实际返回的 revision。

```json
{"apiVersion":1,"requestId":"shape1","op":"apply","expectedRevision":2,"changes":[{"id":"lowerVolume","set":{"profile":[100,100,130,100,100],"pins":4}}]}
```

## 0.9
见 [姿态、矩阵、探针和诊断](POSE.md)。

## 0.10
[ik.solve 和 rig.solve](RIG.md) 支持双骨 IK、多骨链 FABRIK、驱动、镜像、朝向和单轴限位。

动作接口 motion.create、motion.sample、motion.bake 见 [动作指南](MOTION.md)。

## 肢体形变

在 skeleton.create 后发送以下 JSON 行。第一条写入需要以当前版本为准。

```json
{"apiVersion":1,"requestId":"flex","op":"pose.set","expectedRevision":1,"rotations":{"forearm_L":[0,0,80],"shin_R":[0,0,80]}}
{"apiVersion":1,"requestId":"check","op":"diagnose"}
```

pose.set、motion.sample 和 diagnose 的结果含 tissue 数组，按 bone 定位。标准左右 upperArm → forearm 和 thigh → shin 单子骨链根据子骨局部 X 轴偏转角 θ 计算 activation = min(1, 1 − cos θ)。绕自身长轴扭转不会触发。五个内部截面重新分配半径，保持骨轴和接缝位置不变。centerScale 表示中间截面的半径倍率。

volumeRatio 为各骨段当前四面体绝对体积之和除以绑定体积之和。minCellRatio 为最小带符号体积比，接近零时需要留意塌陷。invalidCells 为翻转或塌陷数，非零时应先调整姿态。求解器在 0.85 至 1.15 倍范围内搜索体积补偿，发现异常或目标不可达时保留原姿态网格。该方法只约束激活骨段的总体积，不模拟独立肌束或肌肉碰撞。

## 参数化人型

```json
{"apiVersion":1,"requestId":"body","op":"skeleton.create","shape":{"shoulders":118,"chest":118,"waist":89,"hips":100,"arms":105,"legs":110,"depth":110}}
```

省略 shape 保持旧版外形。空对象启用新轮廓。各项为 80 至 120 的整数百分比，默认 100。shoulders 控制锁骨长度和胸廓上缘，chest 控制胸廓宽度，waist 控制腰宽，hips 控制骨盆宽度与髋骨长度，depth 调整躯干与头部前后厚度。arms、legs、torso 分别调整双臂、双腿和脊柱与胸段长度，按 0.1 单位取整，手脚尺寸不变。inspect 和 .bfs4 保存生成后的骨长及截面，原始参数请另外保存。

可在 flesh 上通过 apply 设置 contour。沿骨轴从起点到终点依次给出九对整数，每对为截面局部两个半轴相对于 radius 的百分比，允许 10 至 200。中间五环再叠加 profile。焊接处共用父骨末环，分叉处仍独立封口。编辑后用 diagnose 检查 invalidCells。

在运行包目录执行以下命令，输出目录应尚未创建。

```sh
python3 examples/render_motion.py ./bfs-cli frames athletic
```

[三种预设](examples/shapes.json) 可选 compact、standard、athletic。脚本根据左肩和臂长换算挥手目标及肘部参考点，输出 body.bfs4、clip.json、motion.json、tissue.json 和 48 张透明 PNG。其他动作需单独设置目标。

## 连续体表

在 render 或 export 请求的顶层添加 `"surface":"fused"`，可生成 PNG 或 OBJ。省略该字段沿用分段表面。见 [对比示例](examples/surface.jsonl)。在运行包根目录执行以下命令，输出文件和 frames 目录须尚未创建。

```sh
./bfs-cli < examples/surface.jsonl
python3 examples/render_motion.py ./bfs-cli frames standard fused
```

算法对当前肉体四面体的并集采样，细网格间距为 0.05，合并采样并平滑后用行进四面体提取等值面。PNG 使用共享顶点法线及根骨对应的皮肤颜色。OBJ 仅含顶点与三角面。返回的 vertices 和 triangles 为融合后的数量。模型、物理网格、版本号和 .bfs4 均不受影响。

每帧重新生成，顶点编号不跨帧保持。不支持分区贴图，细小结构可能丢失，靠得过近的肢体可能粘连。INVALID_CELLS 表示原网格异常，可用 diagnose 定位。SURFACE_EMPTY 表示没有提取到表面。SURFACE_LIMIT 表示超过网格、运算量或顶点预算，建议缩小模型范围或使用默认模式。

## 绑定皮肤

在 render 和 export 的顶层使用 `"surface":"bound"`。此模式只用于 CLI 的 PNG 与 OBJ 输出，默认模式与 fused 保持兼容。运行包示例需要未使用的输出文件名和目录。

```sh
./bfs-cli < examples/bound.jsonl
python3 examples/render_motion.py ./bfs-cli frames standard bound
```

[完整请求](examples/bound.jsonl) 创建人型并导出弯肘前后的两个网格。在绑定姿态下生成一次连续表面，每个顶点记录附近 32 个肉体表面节点的权重和骨骼局部偏移。姿态改变时根据节点位置和骨骼旋转更新顶点，平滑关节过渡。按绑定权重混合各部位 skins.color，渲染时插值顶点色。通过 apply 修改对应皮肤的 color 后，下一次渲染会重建绑定。

同一模型只改变姿态时，顶点顺序、面索引、顶点色保持一致。临时接触的手臂和躯干不会新增连接。绑定时已重叠的部位可能连在一起，运动中仍有穿插或拉伸的可能。INVALID_CELLS 仅检查肉体四面体，不检查外表面自交。

返回 vertices、triangles 和 vertexColors。OBJ 采用 v x y z r g b 扩展，颜色范围为 0 至 1，部分查看器会忽略颜色。默认不包含 UV，可按下节启用。绑定缓存属于当前会话，保存的 .bfs4 仍是可编辑模型。

## 皮肤贴图

运行包根目录下执行以下命令，使用空的输出位置。第一条会生成或覆盖 pattern.png，第二条输出 patterned.png 和 mapped.obj，第三条导出带贴图的挥手动作。

```sh
python3 examples/pattern.py
./bfs-cli < examples/texture.jsonl
python3 examples/render_motion.py ./bfs-cli frames standard bound pattern
```

[请求示例](examples/texture.jsonl) 中的 render 在顶层指定 `"surface":"bound"` 和 `"textures":{"chest":{"file":"pattern.png","opacity":90}}`。键是骨骼 ID。opacity 为 0 至 100 的整数，默认 100，与 PNG 的 Alpha 相乘后覆盖顶点色，再计算光照。透明部分显示原肤色。render 中的映射只用于本次请求，长期引用可写入 skins，.bfs4 不嵌入图片。

每张 PNG 限 16 MiB、2048 × 2048，单次最多 64 个部位，不同文件合计最多 8388608 像素。只读工作目录中的普通文件，文件名主体限 1 至 80 个英文字母、数字、下划线或短横线，扩展名为 .png。

每个三角面按绑定权重选择主骨，在骨骼局部空间做圆柱投影。U 环绕局部 X 轴，局部正 Z 对应图像横向中心，接缝处允许 U 超出 0 至 1，采样时水平重复。V 从骨根到骨尖由 0 增至 1，图像顶部对应骨尖。各部位独立使用整张图，端面和关节处可能出现拉伸或断纹。

export 请求指定 `"surface":"bound","uv":true` 可输出 OBJ 的 vt、面角索引和按主骨命名的 g 分组。没有 MTL 文件，在外部工具中需按分组指定图片并启用水平重复。

## 保存和打包贴图

在模型的 skins 项中设置 texture，或用 apply 按皮肤 ID 编辑。示例使用创建人型后取得的版本 1。

```json
{"apiVersion":1,"requestId":"dress","op":"apply","expectedRevision":1,"changes":[{"id":"chest_skin","set":{"texture":{"file":"pattern.png","opacity":90}}}]}
```

使用 save 保存为 .bfs4。再次 load 后，CLI 的 bound 渲染会按模型引用从当前工作目录读取图片。加载模型时只检查字段，缺图时渲染返回 TEXTURE。render 中的 textures 按骨骼 ID 临时替换整个贴图配置，传入 `"textures":{"chest":null}` 可单次关闭胸部贴图。apply 中对皮肤设置 `"texture":null` 可永久解除引用，随后保存到新文件。

在运行包根目录执行以下命令。请使用新目录，第一条会写入 pattern.png。

```sh
python3 examples/pattern.py
./bfs-cli < examples/material.jsonl
python3 examples/pack_model.py character.bfs4 character.zip
```

打包脚本读取模型同目录的 PNG，按文件名去重。它只检查文件名、大小及图片头，完整解码由渲染器完成。解压后在模型目录运行 CLI。ZIP 包含模型及贴图，动作 clip.json 另存。旧版本可能拒绝带 texture 字段的新模型。

## 参数化头部

使用带 head 骨的标准人型。CLI 的 render 和 OBJ export 在顶层指定 `"surface":"bound"` 和 `"face":{}` 即可生成五官。省略 face 时使用模型中已有的设置。详见[多视角示例](examples/face.jsonl)。以下命令在运行包根目录执行，输出目录及图片文件应尚未存在。

```sh
./bfs-cli < examples/face.jsonl
python3 examples/portrait.py ./bfs-cli portrait
```

[动画示例](examples/portrait.py) 固定相机，使用 pose.set 旋转头骨，再逐帧传入表情。portrait.jsonl 记录完整请求，可在空目录重放。直接传给 render 或 export 的参数只覆盖本次输出。

| face 字段 | 整数范围 | 默认值 |
|---|---|---|
| jaw 下颌宽度、eyeSize 眼睛大小 | 80 至 120 | 100 |
| nose 鼻梁与鼻尖突出程度 | 50 至 150 | 100 |
| eyeSpacing 眼距 | 85 至 115 | 100 |
| ears 耳朵大小 | 70 至 130 | 100 |
| smile 嘴角、gaze 水平视线、brow 眉高 | −100 至 100 | 0 |
| blink 闭眼、open 张嘴 | 0 至 100 | 0 |

hair 可选十六进制颜色字符串，如 `"#633752"`，启用短发。鼻部、脸颊和下颌在绑定皮肤上变形，眼睛、嘴唇、眉毛、耳朵与头发为附加曲面。返回 detailTriangles 表示附加面数。使用 uv 导出时 face_details 分组采用顶点色，不含 UV。整体不保证封闭。没有独立眼球、口腔或下颌骨。自定义头型可能产生穿插，超出投影表面时返回 FACE。诊断中的 invalidCells 仅针对肉体单元。

## 面部控制与表情曲线

在运行包根目录执行 `python3 examples/expression.py ./bfs-cli frames`，输出目录须尚未存在。[脚本](examples/expression.py) 先保存并重新加载 actor.bfs4，再用[动作定义](examples/expression.json)同时驱动头骨和表情，输出 clip.json、motion.json 和 60 张透明 PNG。

```json
{"apiVersion":1,"requestId":"body","op":"skeleton.create","shape":{},"face":{"hair":"#623753","jaw":94}}
{"apiVersion":1,"requestId":"wink","op":"face.set","expectedRevision":1,"face":{"blinkL":100,"smile":75}}
{"apiVersion":1,"requestId":"preview","op":"render","surface":"bound","file":"wink.png"}
```

模型顶层 face 随 .bfs4 保存，需要 head 骨。face.set 合并指定字段，传 null 删除整个面部配置。写入成功会增加 revision 并清除当前动作。render 和 OBJ export 使用 bound 表面时可临时覆盖指定字段。文件保存当前状态，动作定义需另存。

clip.expression 可控制 smile、brow、gaze、gazeY（−100 至 100）和 blink、blinkL、blinkR、open、pucker（0 至 100）。gazeY 正值向上，pucker 控制噘嘴。左右以角色自身为准，各眼闭合度取双眼通道与对应单眼通道的较大值。每条曲线可填常数、[动作函数](MOTION.md)或 1 至 128 个按相位严格递增的 [相位,数值] 关键帧。相位范围 0 至 1，区间内线性插值，两端保持。函数输出限制到通道范围，再四舍五入。未指定通道沿用创建动作时的值。

motion.sample 和 diagnose 在启用面部时返回 face 和 faceRig。jawRotation 与 eyeRotation 为头部局部坐标下的 [x,y,z,w] 四元数，坐标轴依次指向正视图右侧、上方、面部前方。lidL、lidR 为 0 至 1。虚拟下颌铰链最大旋转 10°，双眼共享视线旋转，水平范围 ±22°，垂直范围 ±16°。这些控制不改变身体骨骼数量。motion.bake 的每帧包含 face，循环的 seam.maxExpressionDelta 表示回绕前后各表情参数的最大绝对差。

## 手势和脚底接触

在 Linux 运行包根目录执行 `python3 examples/gestures.py ./bfs-cli frames`。输出目录应尚未创建。[示例脚本](examples/gestures.py) 使用[手势曲线](examples/gestures.json)，输出模型、动作、全身预览、72 张 PNG 和包含左手指节及初始足底测点的 probes.json。

```json
{"apiVersion":1,"requestId":"body","op":"skeleton.create","shape":{"footWidth":100},"hands":{}}
{"apiVersion":1,"requestId":"stand","op":"feet.plant","expectedRevision":1,"floor":0}
{"apiVersion":1,"requestId":"sign","op":"hands.set","expectedRevision":2,"hands":{"gripL":100,"indexL":0,"middleL":0,"spreadL":60}}
{"apiVersion":1,"requestId":"preview","op":"render","surface":"bound","file":"sign.png"}
{"apiVersion":1,"requestId":"contacts","op":"feet.read","floor":0}
```

### 手部

顶层 hands 启用左右手，模型需要 hand_L 和 hand_R。使用 bound 渲染或导出 OBJ。每只手的五个手指各有三段刚性指节，由手腕局部坐标计算，不增加身体骨架的骨数。手指表面使用手部顶点色，独立于肉体四面体，无独立 UV、碰撞或物体抓取求解，极端姿态可能穿插。

所有通道为 0 至 100 的整数，以角色自身的 L 或 R 作后缀。grip 控制整体弯曲，默认 0。spread 控制张开角度，默认 25。thumb、index、middle、ring、little 分别覆盖拇指至小指的弯曲值。hands.set 合并指定通道，单项传 null 恢复默认或随握力联动，整个 hands 传 null 关闭。更新会清除当前动作。当前手势随 .bfs4 保存。

clip.hands 支持常量、函数和 [相位,值] 关键帧，采样规则同表情。motion.bake 返回每帧 hands 和循环接缝 maxHandDelta。diagnose、motion.sample 和 hands.set 的 handRig 按 L/R 和手指名索引，每指包含四个世界坐标 joints、末端 tip 与实际弯曲值 curl。

### 足部

shape.footWidth 为可选整数百分比 80 至 120，启用带足弓的九截面脚形。feet.read 读取相对水平地面 floor 的接触信息。feet.plant 一次性沿世界 Y 轴平移根骨，把最低脚底对齐到该高度，返回 shiftY 并清除动作。请在创建动作前调用。它不会逐帧锁脚或调整膝关节。

每侧返回后跟 heel、足弓 arch、前掌 forefoot 和最低点 lowest 的世界坐标。clearance 是最低点的有符号离地高度，绝对值小于 0.001 时 contact 为真，penetration 为穿地深度。测量基于肉体网格，平滑后的可见表面可能略有偏差。

## 局部肌肉

运行 `python3 examples/muscle.py build/bfs-cli flex-demo` 可生成固定骨架的上臂收缩特写、透明图集和逐帧探针。目录需尚未创建。特写会裁切躯干，edgeCells 提示属于预期结果。

在新建人型后，可以用以下请求配置左上臂并创建循环动作。

```json
{"apiVersion":1,"requestId":"arm","op":"apply","expectedRevision":1,"changes":[{"id":"upperArm_L_volume","set":{"muscle":{"gain":32,"peak":50,"tone":0}}}]}
{"apiVersion":1,"requestId":"flex","op":"motion.create","expectedRevision":2,"clip":{"frames":32,"fps":24,"loop":true,"layers":[],"constraints":[],"muscleTone":{"upperArm_L":{"wave":"cos","base":50,"amplitude":-50,"cycles":1,"phase":0}}}}
```

apply 指向肉体 ID，muscleTone 以骨骼 ID 为键。muscle 三项均为整数，作为整体设置。传 null 恢复该部位的默认规则。保存用 BFS4，旧版 BFS 1 无法保存这些字段。

- gain 为隆起幅度（0–35%），0 禁用。实际倍率受体积补偿影响。
- peak 为峰值位置（38–62，50 居中）。数值越大越靠近骨末端，相邻截面之间插值。
- tone 为基础激活百分比（0–100）。恰有一个子骨时，激活度从基础值随子骨摆动增加至 1。末端和分叉部位只使用基础值。原有 stiffness、damping 仍控制动力学响应。

普通动作的 muscleTone 支持常数、正弦、余弦及三次贝塞尔曲线。只可控制已配置 muscle 的骨段，采样值限制在 0–100 后取整。序列过渡混合张力，overlay 只覆盖旋转。烘焙帧返回 muscleTone，循环接缝返回 maxToneDelta。

tissue 中 peakScale 表示五个内部截面中的最大半径倍率，muscleLimited 表示体积补偿失败并保留原网格。compression 与 stretch 分别是该段参与约束的网格边相对绑定长度的最大缩短和伸长比例，0.2 表示 20%。这些读数包含关节弯曲的影响。它们不代表真实组织应力，也不能检测所有表面自交。

## 定向肌肉与卡通渲染

在标准人型上运行以下请求。使用当前模型的 expectedRevision 和未占用的文件名。

```json
{"apiVersion":1,"requestId":"sculpt","op":"apply","expectedRevision":1,"changes":[{"id":"upperArm_L_volume","set":{"muscle":{"gain":32,"peak":50,"tone":100,"direction":0,"bias":85}}}]}
{"apiVersion":1,"requestId":"preview","op":"render","surface":"bound","file":"preview.png","options":{"toon":true,"outline":2,"ink":"#211d35"}}
```

muscle 的可选整数 direction 取 −180 至 180 度，绕骨骼局部 X 轴旋转，从 +Y 朝 +Z 为正。bias 取 0 至 100，默认 0 保留对称形变。每个径向节点的形变量按 1 + bias/100 × cos(与目标方向夹角) 加权，再进行体积补偿。该权重同时影响隆起与两端收缩。centerScale 是中部未计方向权重的参考倍率，peakScale 是实际节点最大径向倍率。局部方向随骨骼转动。每根骨仍对应一块肉体。

render.options 和 motion.atlas 顶层均支持以下可选参数。

- toon 默认 false。开启后将光照分为四档，保留材质颜色和贴图。
- outline 为 0 至 4 的整数，按输出像素指定外轮廓宽度，默认 0。只在几何体外侧着色，支持透明背景，不生成内部遮挡线。
- ink 为描边色，格式为 #RRGGBB，默认 #211d35。

运行 `python3 examples/muscle.py build/bfs-cli arm25 --toon` 输出定向收缩特写、逐帧探针和同姿态的两种着色对照。运行 `python3 examples/gait.py build/bfs-cli walk25 walk --toon` 输出全身透明图集和索引。两个输出目录均需尚未创建。

## 多肌束与跨关节驱动

运行 `python3 examples/muscle.py build/bfs-cli curl --bundles --toon` 可在新目录 curl 中生成 32 帧屈肘特写、BFS4 模型、动作与探针数据。该特写会裁切躯干。

在 skeleton.create 创建标准人型后，可用下面的 apply 请求给左上臂配置两组肌束。expectedRevision 应使用当前版本号。

```json
{"apiVersion":1,"requestId":"arm","op":"apply","expectedRevision":1,"changes":[{"id":"upperArm_L_volume","set":{"bundles":[{"id":"flexor","gain":30,"peak":50,"tone":0,"direction":0,"bias":95,"attachment":{"child":"forearm_L","origin":18,"insertion":32}},{"id":"extensor","gain":18,"peak":44,"tone":0,"direction":180,"bias":95}]}}]}
```

每块 flesh 可设置 1–8 个 bundles，组内 id 唯一。每组必须指定 gain、peak、tone、direction 和 bias，范围与单肌肉配置相同。整个数组一次替换，设为 null 可移除。与原 muscle 字段互斥，从已有单肌肉配置切换时须在同一 set 中将 muscle 设为 null。未设置 bundles 的模型沿用原规则。

可选 attachment 指向直接子骨。origin 是沿当前骨长的百分比（整数 0–90），insertion 是沿子骨长度的百分比（整数 10–100）。两端按各自局部方向偏移一个标称半径。shortening 为 1 减去当前直线距离与绑定距离之比，正值表示缩短。自动激活量为 shortening 的三倍，限制在 0–1，用于从基础张力向完全激活插值。无 attachment 时只由张力驱动。附着点用于估算收缩，未模拟肌腱绕骨路径。

普通动作的 muscleTone 以 `骨ID.肌束ID` 为键，支持常数及原有函数曲线。下例让伸肌张力在一个循环内变化。

```json
{"apiVersion":1,"requestId":"cycle","op":"motion.create","expectedRevision":2,"clip":{"fps":24,"frames":32,"loop":true,"constraints":[],"layers":[],"muscleTone":{"upperArm_L.extensor":{"wave":"cos","base":30,"amplitude":30,"cycles":1,"phase":0}}}}
```

diagnose 和 motion.sample 在 tissue 条目下返回 bundles，包含各组的 tone、activation 和可选的世界坐标 start、end 及 shortening。responseScale 小于 1 表示叠加的径向变化超过 70%，所有组按相同比例缩小后再进行体积补偿。muscleLimited 表示补偿失败。所有肌束共享该骨段的肉体网格和皮肤，体积按骨段计算，未实现独立肉块之间的碰撞。motion.bake 输出逐帧张力和循环接缝的 maxToneDelta。

### 按 ID 编辑单组肌束

已有 bundles 后，可在 apply 的每条 change 上用 bundle 指定肌束，id 仍是 flesh ID。只更新 set 里的字段，未提及的组与字段保持原值。attachment 整体替换，传 null 可取消跨关节驱动。多条变更按顺序处理，校验失败时请求不写入模型。修改模型后需重新创建动作。

```json
{"apiVersion":1,"requestId":"adjust","op":"apply","expectedRevision":2,"changes":[{"id":"upperArm_L_volume","bundle":"flexor","set":{"tone":20,"peak":52}},{"id":"upperArm_L_volume","bundle":"extensor","set":{"attachment":null}}]}
```

motion.bake 的 bundleStats 按骨与肌束的组合键返回峰值激活量 maxActivation、首次达到峰值的帧 peakFrame（从 0 开始），以及有附着点时的最小和最大缩短率 minShortening、maxShortening。scaledFrames 和 fallbackFrames 分别统计所在骨段的叠加强度缩放帧数与体积补偿失败帧数。同一骨段的各组共享这两个计数，不应重复相加。

## 局部雕刻与镜像

先创建标准人型，再用 apply 指定肉体 ID。以下请求在左右大腿外侧增加体积。expectedRevision 应改为当前版本号。

```json
{"apiVersion":1,"requestId":"shape","op":"apply","expectedRevision":1,"changes":[{"id":"thigh_L_volume","mirror":true,"set":{"sculpt":[{"at":34,"angle":25,"width":48,"arc":110,"amount":24}]}}]}
```

sculpt 数组整体替换原笔触，传 null 清除。每段最多 32 笔，镜像展开后也须满足上限。参数均为整数。

| 字段 | 范围 | 含义 |
|---|---|---|
| at | 10–90 | 中心距骨起点的百分比 |
| angle | −180–180 | 沿截面环的角度，标准躯干 0° 朝世界 −X，90° 朝 +Z |
| width | 13–100 | 纵向影响半径，占骨长的百分比 |
| arc | 20–180 | 环向影响半角，单位为度 |
| amount | −45–55 | 中心径向变化百分比，负数凹陷，正数隆起 |

每个方向独立平滑衰减，笔触相加后径向倍率限制在 0.55–1.55。雕刻作用于绑定网格，改变静止体积。每段采样七个内部截面，每圈十二个方向，保留骨轴和两端截面。小笔触可能无法达到标称中心强度。动作中的体积补偿以雕刻后的形状为基准。保存请用 BFS4。

mirror 默认为 false。开启时 set 仅允许 sculpt。标准 _L 和 _R 骨段之间自动复制镜像，覆盖配对段原有笔触，清除时也会清除两侧。pelvis、spine、chest、neck、head 在自身截面内镜像，正负 90° 的笔触只写一次。此操作按截面角度映射，不会修复原本不对称的自定义骨架。

diagnose 的 tissue 条目中，sculpt.affected 为实际改动的节点数，limited 为达到幅度限制且被截断的节点数，minScale 与 maxScale 为包含固定端点的径向倍率范围。建议同时检查 invalidCells 和实际动作序列。

运行 `python3 examples/gait.py build/bfs-cli demo27 walk --toon --sculpt`。新目录中包括前后对照、雕刻参数、模型、诊断报告和行走图集。

## 网格采样与折角探针

下例从空会话开始，创建人型、调整采样、诊断表面并输出平滑后的透明图。

```json
{"apiVersion":1,"requestId":"actor","op":"skeleton.create","sides":24,"shape":{}}
{"apiVersion":1,"requestId":"quality","op":"mesh.set","expectedRevision":1,"sides":36}
{"apiVersion":1,"requestId":"check","op":"skin.inspect","smooth":3}
{"apiVersion":1,"requestId":"png","op":"render","surface":"bound","smooth":3,"file":"figure.png","options":{"toon":true,"outline":2}}
```

模型顶层 sides 控制每个肉体截面的环向采样，支持 12、24、36，默认 12。沿骨轴仍为九个截面。skeleton.create 接受同名参数。mesh.set 需要当前 expectedRevision，成功后保留当前姿态、递增版本并清除已创建的动作。建议在创建动作之前选定精度。BFS4 保存精度，旧版 BFS 1 仅支持默认值。提高采样会增加计算和内存用量，改变网格索引与皮肤绑定。贴图绑定的影响节点数随密度调整到 32、64、96。不要跨精度复用顶点索引。

smooth 是请求顶层参数，整数 0–4，默认 0。render 和 export 使用该参数时需指定 surface 为 bound，导出格式为 OBJ。motion.atlas 和 skin.inspect 直接接受 smooth。0 保留已有平滑，1–4 在每次姿态求值后追加相应次数的双步滤波。总位移受相邻三角形最小高度限制。相同精度下不改变 UV、三角形连接或顶点颜色。渲染器会重新计算法线。高档数不保证消除已有的折叠或自交。

skin.inspect 是只读操作。检查当前姿态的绑定皮肤主体，不包括后续附加的面部与手指细节。先 motion.sample 再检查即可逐帧定位异常。结果包含全局统计和按骨名索引的 bones。相邻三角形法线夹角以度为单位，0 表示平坦。

- meanDeg、p95Deg、maxDeg 分别表示均值、第 95 百分位和最大折角。sharpEdges 统计达到 60° 的边，属于排查线索。不同网格密度的边数与分布可能不同。
- peak 给出最大折角边的世界坐标中点 midpoint、顶点及相邻三角形的零基索引。没有可测边时为 null。
- degenerateFaces、boundaryEdges、nonManifoldEdges、inconsistentEdges 分别统计退化面、边界边、超过两面共享的边和两侧绕向不一致的边。退化面不参与边统计。跨骨边全局计一次，在两侧分区各计一次。

运行 `python3 examples/quality.py build/bfs-cli demo28`，输出目录需尚未创建。示例用同一跑步动作的第 4 帧（从 0 开始）对比三种设置，并生成 36 档角色、动作、图集、逐帧 scan.json 和三份分区报告。

## 人体骨骼图谱

详见 [数据许可和坐标](anatomy/README.md)。bfs-cli 同目录需要配套 skeleton.glb。以下请求从静止姿态独立计算，无须 create，不改变会话 revision。每帧使用新 requestId。

- anatomy.inspect 返回米制世界包围盒 bounds、顶点及面数、joints 的父节点、世界支点 pivot、世界四元数 worldRotation 和 parts 的解剖信息。root 选控制节点及其后代，默认 pelvis。part 按 FJ 编号进一步筛选网格。
- rotations 按控制节点名指定局部旋转，三元数组为 Qt fromEulerAngles 的 X、Y、Z 角度，各在 ±180° 内。四元数组为单位四元数 [x,y,z,w]。未指定的节点沿用静止局部姿态。
- anatomy.render 接受相同选择与姿态。file 必填，输出未占用的 PNG 文件。highlight 为选区内 FJ 编号。width、height 默认 720、1440，各限 32 到 2048。yaw 和 pitch 默认为零，分别限 ±180° 和 ±90°。每帧根据选区自动取景。

在空输出目录中运行 bfs-cli < examples/anatomy.jsonl 或 python3 examples/elbow.py | bfs-cli（路径按安装位置调整）。后者输出 36 帧左肘屈伸。

### 图谱动作控制

从 0.30 起，anatomy.inspect 和 anatomy.render 支持下列选项。默认保持原有取景和自由旋转。

- limits 默认 off。report 只报告，clamp 将局部四元数投影到 X 轴后限幅，strict 遇到越界或离轴旋转时返回 HINGE 且不写文件。双侧 forearm 允许 −150° 至 0°，shin 允许 0° 至 140°。这些是动画预设，未模拟个体差异、前臂旋前旋后或膝关节滑动。
- 开启限位后 hinges 列出全部四个关节的 angleDeg、offAxisDeg、minDeg、maxDeg、appliedDeg、violation、clamped 和 singular。绕垂直于 X 的轴旋转 180° 时无法唯一分解，clamp 取中立位。
- probe.flexionDeg 用相邻两段世界坐标向量测量肘膝弯曲，伸直为零。图谱初始肢段可能不共线，测量值可与局部旋转角不同。probe.lengthsM 返回支点距离，缺少支点的项目省略。inspect 的 joints 每项含 worldMatrix，按行返回 4×4 矩阵，左乘局部齐次列向量，末列前三项为米制支点。
- ground 为 true 时仅支持全身。将姿态最低顶点平移至 Y=0，groundOffsetM 给出有符号垂直位移。此选项不会锁定水平位置，跳跃时请关闭。
- render 的 fixedFrame 为 true 时使用 2 米高的正交视野，焦点为 (0,0.85,0) 米。超出视野的部分会裁切。

在空目录将 examples/atlas_stride.py 的标准输出传给 bfs-cli，按 30 fps 播放 stride00.png 到 stride35.png 得到 1.2 秒原地步态循环。

### 前臂旋前与掌心方向

anatomy.inspect 与 anatomy.render 可传 `"pronation":{"L":78,"R":78}`。每侧为 0 至 100 的整数度数，省略时为 0，保留掌心朝前的解剖姿态。两侧正值均表示向内旋前。行走示例采用 78° 并轻屈四指。

旋前在肘屈伸之后、腕部局部旋转之前计算。以图谱桡骨近端与尺骨远端各 10 毫米范围内的顶点质心估算转轴，桡骨和手部一起旋转。尺骨不受旋前影响。该轴是动画近似值，未模拟关节面滑动。hand 的 worldMatrix 包含旋前，forearm 的矩阵仍表示尺骨所在的基准坐标系。腕支点会随桡骨移动，探针的肘腕距离可能略有变化。

### 图谱渲染配色

anatomy.render 的 palette 默认为 natural。骨骼为暖白色，肋软骨与椎间盘为灰白色，不透明度为 217/255。渲染器将最前层半透明表面叠加在最近的不透明表面或透明背景上，不模拟多层透光。传入 diagnostic 可恢复原版米黄骨骼和青蓝色软骨。两种模式均保留橙色 highlight，响应中的 palette 表示实际使用的配色。该选项仅影响 BFS 渲染，不改变 GLB 内嵌材质。

```json
{"apiVersion":1,"op":"anatomy.render","requestId":"compare","file":"diagnostic.png","palette":"diagnostic"}
```
