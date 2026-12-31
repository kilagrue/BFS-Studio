# BFS-Units/1 · 四系 AI 建模接口

首版原生 C++ 数据层。独立命令 bfs-units 通过标准输入输出接收 JSON Lines。每轮运行从空文档、revision 0 开始。依赖 C++20 和 Qt 6 Core、Gui。工程根目录执行以下命令。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target bfs-units
cd examples
../build/bfs-units < four.jsonl
```

示例包含 12 类单元各一个。four.jsonl 使用 load、query、export 和 save，重复运行时请改用未占用的保存文件名。单独执行回归测试可在根目录运行 python3 tests/units.py build/bfs-units examples/four.bfsu。

## 会话

| op | 参数 | 行为 |
|---|---|---|
| skinPlan | 无 | 只读检查未贴皮的肉外表面，返回可提交的 patch |
| catalog | 无 | 返回类型、所属系、连接点数、参数及质量归属 |
| create | revision、model | 校验整个文档后替换当前模型 |
| patch | revision、changes | points、units 和 rig 按 ID 整条替换或新增，null 删除，整批校验后提交 |
| pose | controls | 返回世界点、姿态矩阵和刚性误差 |
| deform | controls | 计算骨姿态和柔性体元静态接触，返回收敛诊断 |
| balance | hinge、stiffnessNPerMM、minDeg、maxDeg、springNmPerRad，可选 activation、loadNm | 单转动副静力平衡与肉形变 |
| drive | revision、dt、inertiaKgM2、dampingNmsPerRad 和 balance 参数 | 肌肉驱动单关节连续运动 |
| driveChain | revision、dt、joints、stiffnessNPerMM、activation | 空间转轴的多关节动力学 |
| rigidContacts | controls | 只读检测指定骨姿态的实体骨重叠 |
| driveBall | revision、joint、order、dt、gravityMps2、torqueNm、dampingNmsPerRad | 使用刚性实体质量属性驱动单个双轴球面副 |
| attachments | 无 | 列出拓扑上未占用的刚性体元面及有序点 ID |
| grow | revision、prefix、faces、heightMM、density，可选 profile、material、layers、fill、fiber | 批量生成肉体元，成功后清空动态状态 |
| startPose | revision、controls | 从已求解姿态以零初速度开始新的规定关节运动 |
| step | revision、controls、dt | 推进肉系动态状态 |
| resetMotion | revision | 清空动态状态 |
| query | 可选 id | 查询全部或指定单元，返回定义、质量、体积和分系统计 |
| export | 无 | 返回可直接传给 create 的 model |
| save | file | 新建当前目录的 .bfsu 文件，不覆盖已有文件 |
| load | revision、file | 读取当前目录的 .bfsu 文件，重新检查拓扑 |

可选 requestId 原样返回。修改携带当前 revision，成功递增一次。失败保留原文档及版本号。单元错误包含 id、field 和 message。文件大小上限 16 MiB。点和单元共用唯一 ID 空间。长度用毫米，体积用立方毫米，密度用 kg/m³，质量用 kg。

## 单元约定

填写 type，连接点通过 points 顺序引用。坐标相同的不同 ID 不会自动焊接。

- link 两端不重合。slider 有一个活动点，origin 和 axis 定义固定直线，活动点应在线上。hinge 和 ball 各引用一个固定点，前者保存 rotation，后者分别保存 rotationA 与 rotationB，均为三分量向量，绑定后按下文的轴向约定驱动。
- rigidTet、softTet 的四点需满足正有向体积。rigidHex、softHex 前四点沿底面绕行，后四点为对应顶面点，从顶面朝底面看前四点逆时针。首版要求凸、各面共面且非退化。四类体元均需 density，肉体元通过 bone 引用一个骨单元。直接附着时至少共享一个骨连接点，外层柔性六面体可经 under 间接附着。
- triangle、quad 通过 flesh 引用肉体元，点序必须与完整外表面朝向一致，允许循环移位。共享内面不可贴皮。此版不支持局部细分贴面。
- strand 引用一个固定根点，curve 为随后的折线坐标数组。shell 通过 strand 引用毛线，不重复存点。体积取 π × (outer² − inner²) × 折线长，内外半径以毫米表示，质量由 density 推导。按理想管计算，尚未扣除紧弯时的自交体积。
- 总量取各实体单元之和，假定实体没有空间重叠。会检查相同点集的重复体元和共享面朝向，不进行任意空间布尔求交。无质量单元不接受密度、质量或体积字段。

## 边界

首版历史状态（后续能力见下文各版本）。当时完成数据建模、几何检查及质量统计。已支持树形骨链正向运动学。尚未接入关节限位、闭环求解、柔性体元动态模拟、毛壳碰撞和四系出图。Origin 03 保留独立的模型与渲染路径。

## 骨链正向运动学

在 examples 目录运行 `../build/bfs-units < chain.jsonl`。示例用移动副带动刚性六面体，转动副带动线性骨，球面副带动末端刚性四面体。

可选的顶层 rig 按刚体或线性骨 ID 索引。每项包含 parent 与 joint，分别引用父体和运动副。parent 为 null 表示世界，joint 为 null 表示与父体固连。未列出的刚体固定在世界中。每个运动副只能绑定一次。子体必须包含关节点，转动副和球面副若有父体，还需与父体共享该点。移动副的固定线随父体变换。patch 可按 ID 添加、替换或删除 rig 项。

```json
{"op":"pose","controls":{"slide":{"mm":5},"elbow":{"deg":90},"socket":{"degA":90,"degB":90,"order":"AB"}}}
```

每次从建模姿态出发，未指定的驱动取零。controls 传空对象可回到原姿态。pose 不改写模型或 revision。移动量以毫米计，角度按右手规则。当前试用约定将转动向量归一化为父体初始坐标系中的固定轴。球面副两轴须线性独立，驱动时必须指定 AB 或 BA，AB 表示先绕 A 再绕 B。未引入第三个独立扭转角。

points 仅返回刚体和线性骨的世界坐标。frames 中 matrix 为逐行存储的 4×4 矩阵，左乘初始点列向量 [x,y,z,1] 得到世界点。xyzw 是旋转四元数，translation 为平移量。maxErrorMM 为刚体内点对距离的最大绝对变化。rigidMassKg 只统计刚性体元。共享点位置冲突超过 0.0001 毫米时拒绝该姿态。

## 肉系静态接触

在 examples 下执行 `../build/bfs-units < press.jsonl`。上下两层肉各厚 10 mm，初始间隙 2 mm。上方骨块下移 4 mm 后两层肉应在 z = 9 mm 相接。最后一条命令重算初始姿态。

deform 接受与 pose 相同的 controls。肉需附着于线性骨或刚性体元。与骨共用的点受骨约束，其余点向宿主变换后的初始位置回弹。共享自由点按各单元分摊的质量加权。每轮依次投影体积约束和凸包接触约束。四边面按两种对角线剖分的平均值计算有向体积。皮和毛不参与求解。

- points 合并骨和肉的世界坐标。flesh 按单元报告 massKg、volumeMM3 和相对体积误差 relativeError。
- initialContacts 为第一轮发现的接触对数。penetrationMM 是最终最大残余穿透。converged 要求穿透不超过 0.0001 mm，且相对体积误差不超过 0.0001。调用方应先检查 ok，再检查 converged。
- 检测无共享点的肉体元之间及肉与刚性体元之间的凸包接触。逐对检测适合小模型。尚未处理局部翻折、摩擦和高速穿越。固定回弹系数用于静态近似，未标定材料弹性。每次由初始状态重算，无惯性与跨帧状态。

## 连续动作

在 examples 目录执行 `../build/bfs-units < rebound.jsonl`。41 帧示例依次压下、保持、卸载和自由回弹。

```json
{"op":"step","revision":1,"controls":{"slide":{"mm":1}},"dt":0.016666666666666666,"frequencyHz":6,"dampingRatio":0.45}
{"op":"resetMotion","revision":1}
```

- dt 单位为秒，范围 0.0001 至 0.1。每帧指定完整目标，缺省关节回零。按关节标量线性插值，角度可跨整圈。连续驱动球面副时保持轴序一致。
- 自由点用隐式欧拉法积分相对骨附着目标的弹簧和阻尼，再投影体积与接触约束。每次调用全局 frequencyHz 默认 6，允许 0.1 至 60。dampingRatio 默认 0.45，允许 0 至 4。这两个参数用于控制回弹，不代表组织的实测材料常数。
- timeS 为累计时间。maxSpeedMMs 是最后子步肉节点最大速度，包含固定点。contactSteps 是首次投影检测到接触的子步数，peakResidualMM 为各子步求解后穿透深度的最大值。其余静态诊断对应最后子步。
- 每个子步最长 1/240 秒，每个角度增量最多 5 度。以体积除以最大面面积估算厚度，节点或目标位移超过最小厚度的 20% 时加倍子步重试。最多 256 个子步。仍是离散检测，无法保证完全捕捉高速接触。
- step 成功才推进时间和速度。失败保留前一帧。resetMotion 以及成功的 create、load、patch 清空运动状态。pose 和 deform 不读取或改写运动状态。运动状态仅在当前会话内保存，revision 只反映模型编辑。

## 刚性骨接触与组织材料

在 examples 目录执行 `../build/bfs-units < tissue.jsonl`。两个相邻柔性六面体共用一面，各自固定在刚性基底上。刚性压头只覆盖左侧的一部分。压头初始间隙为 2 mm，下移 3 mm。相邻组织通过共享节点传递形变。

- rigidTet 和 rigidHex 按骨姿态提供不可移动的接触边界。求解只修正肉的自由点。线性骨和运动副没有实体碰撞体。driveChain 可选启用碰撞和肉接触反馈，见后文。
- boneContacts 给出首次体积投影后、接触修正前的骨与肉 ID 和穿入深度。step 返回最后子步的列表，boneContactSteps 统计整帧首次投影检测到骨接触的子步数。最终残余穿透由 penetrationMM 报告。刚性障碍点的位移也计入子步检查。
- softTet 与 softHex 可选填 `"material":{"frequencyHz":5,"dampingRatio":0.55}`。两项一起填写，范围沿用 step。动态求解优先使用单元材料，未填时采用当帧参数。共享点的弹簧和阻尼系数按节点分摊质量加权。静态 deform 沿用统一回弹系数。材料数值是示例设置，未经人体组织实验标定。

## 从骨面批量生成肉

在 examples 目录执行 `../build/bfs-units < grow.jsonl`。示例加载 anchor.bfsu，沿八个骨面建立中间厚、两端薄的组织带，再压入并导出模型。

```json
{"op":"load","revision":0,"file":"anchor.bfsu"}
{"op":"attachments"}
{"op":"grow","revision":1,"prefix":"pad","faces":[{"bone":"base0","face":1}],"heightMM":5,"profile":{"p001":3,"p011":3},"density":1050,"material":{"frequencyHz":7,"dampingRatio":0.55}}
```

从 attachments 的结果提取 bone 和 face 组成 faces。face 从 0 起算，points 按朝外顺序列出轮廓可用的点。每批 1 至 4096 个面，prefix 长度 1 至 128。generated.units 按输入顺序返回新单元，outerPoints 映射四边面底点到新外层点。结果为普通 BFS-Units/1 数据，可直接 patch、save 和求解。

四边面沿外法线延伸为柔性六面体。profile 按原点 ID 覆盖默认厚度，单位为毫米。相邻四边面共用节点，沿该点所有选中四边形单位外法线的归一化和延伸。各新体元必须凸且各面共面。三角面以重心向外延伸 heightMM 构成柔性四面体，独立顶点，不能通过 profile 单独调节。失败整批回滚。仅检查拓扑占用及单元几何，空间相交需另行检查。生成不改变骨，也不会创建皮或毛。

## 弧面多层组织

在 examples 下运行 `../build/bfs-units < layers.jsonl`。arch.bfsu 使用八段刚性六面体组成弧形基底，示例沿外侧生成三层组织。heightMM 和 profile 表示沿共享顶点方向的总长度，各层等分，斜面垂直厚度可能较小。

- grow 可指定整数 layers，默认 1，范围 1 至 32。每批最多 4096 个新体元。默认模式下多层只支持四边面，若方向抵消、向内或产生非平面四边形则整批拒绝。
- generated.byLayer 从内到外给出各层单元 ID，每层按 faces 顺序排列。outerPoints 指向最外层连接点。
- 外层 softHex 用 under 指向同一骨基准下的内邻 softHex，底面与内邻顶面共享四点且点序循环一致。支撑链必须终止在直接附骨的肉单元上。骨提供运动基准，层间节点仍可形变。层间不额外生成骨、皮或毛。
- 接触计数和 boneContacts 仅记录深度超过 0.00001 mm 的接触。penetrationMM 保留求解后的原始残余穿透深度。

## 三角骨面分层填充和被动纤维

在 examples 下运行 `../build/bfs-units < fibers.jsonl`。dome.bfsu 的四片三角骨面组成凸起的基底。示例沿共享顶点方向延伸两层，每层四个三棱柱，合计 24 个柔性四面体。

- grow 指定 `"fill":"tet"` 时仅选择刚性四面体的三角面。heightMM、profile 和 layers 的含义与四边面模式相同。每个面每层生成三个 softTet，按原始顶点 ID 排序确定共享侧面的剖分。每批最多 4096 个体元。只适用于可向外延伸的三角面片，未实现任意闭合体内部网格化或全局自交消除。
- softTet 的 under 引用同骨且共享完整三角面的下级支撑。每组三个体元中后两个以 poolWithUnder=true 与前一个合并体积约束，组间只共享节点。质量仍按单元计算。poolRelativeError 用每组首单元 ID 索引，converged 检查组总体积和穿透残差。flesh 内 relativeError 仍报告每个单元的体积相对变化，组内单元可发生显著体积变化。翻转或塌陷时报错。
- grow 或单个 softTet 可选用 `"fiber":{"axis":[1,0,0],"strength":0.9}`。axis 是建模空间中的非零材料方向，归一化后用四面体初始边基底表示，随单元变形。strength 是 0 至 1 的无量纲投影强度。0 只测量，非零时抑制轴向伸缩。fiberStrain 返回变形后单位材料线长度减一，负值代表压缩。省略 bundle 时只模拟被动纤维。

## 双端附着与主动纤维束

在 examples 下运行 `../build/bfs-units < active.jsonl`。两个柔性四面体共用一面，左右两端分别附在线性骨上。示例沿 Y 方向收缩，骨端沿 X 方向移动，用于区分主动形变和骨骼驱动。

```json
{"op":"deform","controls":{},"activation":{"fan":0.5}}
{"op":"step","revision":1,"dt":0.016666666666666666,"controls":{"slide":{"mm":-2}},"activation":{"fan":1}}
```

- softTet 或 grow 的 fiber 可增加 `"bundle":"fan","maxShortening":0.25`。两项同时提供。束名非空，最大缩短比例为 0 至 0.8，示例值未作生理标定。共享束名的单元使用相同激活量，各自保留方向和最大缩短比例。
- activation 为束名到 0 至 1 数值的映射。未指定的束回到零激活。deform 独立求解，step 从上次成功的激活量在子步内线性插值。失败保留旧状态。resetMotion 同时清零激活量。pose 不接受肌肉激活。
- targetStrain 为每个主动单元的目标应变，等于激活量乘以最大缩短比例再取负数。fiberStrain 为实测应变。目标是软约束，受附着、体积和接触限制。converged 不代表目标应变已达到。不同束仍可能因共享节点而相互影响。
- 直接附骨的 softTet 或 softHex 可指定 secondBone。两个宿主必须是线性骨或刚性实体，各有至少一个独有锚点。共享骨点严格跟随骨姿态，自由点按初始位置到两组最近锚点的距离混合宿主变换后的回弹目标。与 under 不同时使用。deform 和 step 仍由关节控制。单转动副静力反馈使用 balance。

## 单转动副力矩反馈

在 examples 下执行 `../build/bfs-units < elbow.jsonl`。示例是对称的屈伸实验机构，角度以建模姿态为零。连杆、附着点、刚度和限位均为测试值，不能用于人体测量。

```json
{"op":"balance","hinge":"elbow","minDeg":-45,"maxDeg":45,"springNmPerRad":1,"stiffnessNPerMM":{"biceps":2,"triceps":2},"activation":{"biceps":1},"loadNm":-0.5}
```

- 只读操作。除指定转动副外，各运动副保持初始姿态。stiffnessNPerMM 按参与反馈的 softTet ID 填写正刚度，activation 按束名填写。未列入刚度表的单元仍参与形变，不产生反馈力矩。每条受力路径必须跨关节、每端恰有一个附着点，初始纤维平行于两端连线。
- 以初始长度乘以 1 减去激活量与最大缩短比例的乘积得到目标长度。拉力等于刚度乘以 strength 再乘以超过目标长度的部分，松弛时为零。每次试转都重算附着点距离和有符号力臂。净力矩为各肌肉力矩加外载 loadNm，减去关节回正刚度 springNmPerRad 乘以弧度角。正向按转轴右手规则。
- 搜索范围在正负 180 度内且包含零。沿初始净力矩方向每 0.5 度采样，找到首次变号后用二分法求根，否则在限位处计算支撑反力矩。可能漏掉采样点之间的多个平衡点，不保证平衡稳定性。
- balance.controls 可复用于 pose。balance.muscles 逐单元返回长度、张力、力臂和力矩。netNm 未包含限位反力矩 reactionNm。converged 要求力矩平衡和肉系约束均通过。平衡角确定后才执行形变与碰撞，未把接触力、重力或动态惯性自动反馈给关节。

## 肌肉驱动的单关节动力学

运行 `cd examples && ../build/bfs-units < drive.jsonl`。示例使用 240 帧激活值，屈肌和伸肌各用 1.5 秒的正弦平方脉冲，最后放松 1 秒。没有预设关节角度。

```json
{"op":"drive","revision":1,"dt":0.016666666666666666,"hinge":"elbow","inertiaKgM2":0.055,"dampingNmsPerRad":0.52,"springNmPerRad":1,"minDeg":-45,"maxDeg":45,"stiffnessNPerMM":{"biceps":2,"triceps":2},"activation":{"biceps":1}}
```

- 继承 balance 的路径和单位约定。inertiaKgM2 是绕轴的等效转动惯量，需由调用方指定，未给无质量线性骨增加质量。dampingNmsPerRad 是角速度黏性阻尼系数。示例均为实验参数。
- 每帧 dt 为 0.0001 至 0.1 秒。关节子步最长 1/240 秒。子步内插值激活量，按当前角度重算肌肉力矩。角速度按 (惯量 × 旧角速度 + 步长 × 未阻尼净力矩) 除以 (惯量 + 步长 × 阻尼系数) 更新，再积分角度，逐子步调用肉系 step。角增量超过 5 度拒绝整帧，需缩短 dt。此限制不能保证所有高刚度参数均稳定。
- drive.controls 是当前姿态。speedRadS、kineticJ 和 netNm 分别为角速度、转动动能和帧末含阻尼净力矩。限位采用无反弹停止，hitLimit 标记帧内撞限位，limitImpulseNms 记录有符号角冲量总和，未计入 netNm。jointSteps 是关节子步数，外层 substeps 是肉系子步总数。
- 失败不提交任何子步。切换关节或在 step 与 drive 之间切换前使用 resetMotion。仍限单转动副，不自动计入重力、肉组织碰撞反力或多关节耦合。

## 多关节动力学

在 examples 下运行 `../build/bfs-units < arm.jsonl`。arm.bfsu 使用肩、肘、腕三个平行转动副、三对单关节肌肉和一对跨肩肘肌肉。示例为验证机构，肌肉沿 Z 轴错开，尺寸和材料参数未按人体校准。

- driveChain 接受 1 至 16 个转动副。joints 按关节 ID 给出 inertiaKgM2、springNmPerRad、dampingNmsPerRad、minDeg、maxDeg 和可选 loadNm。其他关节固定在初始姿态。dt、activation、stiffnessNPerMM 与 drive 一致。切换驱动方式或关节集合前需 resetMotion。
- 在平行同向转轴且不带负载的特例中，每段等效转动惯量乘以其绝对角速度平方的一半得到该段动能。绝对角速度累加本关节及其上游角速度。因此惯量矩阵的第 i、j 项为两者共同驱动的段惯量之和。空间扩展见下节。
- 每子步重算受力路径跨越的关节及世界力臂。以投影 Gauss-Seidel 迭代求解含黏性阻尼和角度边界的速度方程。限位角冲量在同一方程内传递，单帧失败不提交。肉层随后按求得的角度和激活量推进。
- chain.controls 为帧末关节姿态，chain.joints 报告速度、最后子步使用的肌肉净力矩与整帧限位角冲量，chain.lastStepForces 为最后子步积分前的张力与各关节力矩，chain.kineticJ 为帧末转动动能。回放 arm.html 使用前视投影，拖动进度条可逐帧检查。

## 空间转轴与重力

在 examples 下运行 `../build/bfs-units < spatial.jsonl`。示例为三个不同轴向的转动副，按肩、肘、腕顺序带动手端。打开 spatial.html 可以旋转视角检查求解轨迹。模型和载荷是实验参数。

- driveChain 的 gravityMps2 为可选世界重力向量，默认零。每个关节的 payload 可指定 `{"massKg":0.14,"centerMM":[90,0,0]}`。centerMM 是建模姿态下的世界坐标，随该关节子体一起运动。空的 stiffnessNPerMM 对象允许单独测试重力和外载。
- inertiaKgM2 代表各向同性的等效转动惯量。附加载荷以质点表示，单独贡献平移动能及重力势能。线性骨保持无质量，不自动从骨肉体元推算载荷。若手工指定惯量已含平行轴项，应先扣除该项以免重复计算。
- 每个子步按父级姿态变换转轴。用角速度与质点线速度的雅可比矩阵组装惯量矩阵，加入随速度变化的惯性项。各关节 gravityNm 和 biasNm 对应末次子步积分前的重力矩与惯性偏置，后者从驱动力矩扣除。massMatrixKgM2、kineticJ 和 gravityPotentialJ 对应帧末，势能以世界原点为零。能量不含组织、弹簧或肌肉功。
- 默认等效惯量模式只驱动转动副，实体模式支持混合关节。沿用小步长积分，不保证高刚度模型稳定。

## 实体骨惯量与球面副

在 examples 下执行 `../build/bfs-units < ball.jsonl`。ball.bfsu 使用一个刚性六面体与一个固连的刚性四面体。打开 ball.html 可查看 240 帧的空间轨迹。示例将重力设为世界正 X 方向。

```json
{"op":"query","id":"arm"}
{"op":"driveBall","revision":1,"joint":"socket","order":"AB","dt":0.016666666666666666,"gravityMps2":[9.81,0,0],"torqueNm":[0.08,-0.03],"dampingNmsPerRad":0.014}
```

- rigidTet 和 rigidHex 的 query 结果新增 massProperties。centerMM 是建模坐标系中的质心，tensorKgM2 是通过质心、沿建模 XYZ 轴表示的三行惯量张量。按每个体元密度均匀积分，不要求六面体为长方体。
- driveBall 选择一个绑定的球面副，其他运动副锁在初始位置。将活动分支上所有刚性体元的质心惯量按平行轴定理移到支点并求和。ball.pivotTensorKgM2 在初始物体坐标系下表示，massKg 只统计该分支刚性实体。线性骨和关节不增重。没有刚性实体的分支会拒绝求解。
- order 沿用 pose 的 AB 或 BA，必须明确指定。torqueNm 始终按 A、B 对应的广义力矩排列。重力单位为 m/s²，黏性阻尼对两个广义速度使用相同系数。dt 取 0.0001 至 0.1 秒，最大子步 1/480 秒，单轴子步转角超过 5 度则整帧回滚。
- ball.controls 为帧末姿态，speedRadS 为 A、B 两轴广义速度，gravityNm 和 biasNm 是帧末重力矩和惯性偏置，kineticJ 与 gravityPotentialJ 为活动刚性实体能量，势能零点取球心。改变顺序、关节或求解模式前使用 resetMotion。
- 独立 driveBall 接口使用两个旋转自由度，不引入独立扭转。仅接收外加广义力矩，肉系跟随姿态求解，肌肉、接触和多关节反力尚未回传。实验参数未按人体标定。

## 实体骨混合关节链

在 examples 目录执行 `../build/bfs-units < mixed.jsonl`。打开 mixed.html 可转动视角，对比同一肩部力矩下激活和放松时的肘部角度。示例使用 3 秒、60 FPS 的实验数据，重力为沿 X 轴的 2 m/s²。肌肉通过两根无质量线性骨固定到肩侧和肘侧。

在 driveChain 中加入 `"inertiaMode":"solid"`。joints 的转动副按原格式去掉 inertiaKgM2 和 payload。球面副使用如下结构。

```json
{"socket":{"order":"AB","A":{"minDeg":-60,"maxDeg":60,"springNmPerRad":0.18,"dampingNmsPerRad":0.04,"loadNm":0.05},"B":{"minDeg":-60,"maxDeg":60,"springNmPerRad":0.18,"dampingNmsPerRad":0.04}},"elbow":{"minDeg":0,"maxDeg":70,"springNmPerRad":0.04,"dampingNmsPerRad":0.018}}
```

- 支持 1 至 16 个广义坐标。转动副占一项，球面副占两项。AB 时先绕 A 后绕 B，A 的瞬时轴随 B 旋转。BA 顺序反之。切换模式、关节或顺序前使用 resetMotion。
- 活动分支中每个 rigidTet 和 rigidHex 按自身密度、质心和惯量张量计入一次，包括未驱动的固连后代。无质量骨不贡献惯量。禁止额外指定等效惯量与点载荷。每个坐标必须能带动有质量的实体。
- 以 1/480 秒为最大关节子步，更新世界惯量张量、质心速度、陀螺力矩、重力及肌肉力矩。各轴分别处理限位、阻尼和回正弹簧。chain.controls 保留 pose 格式，chain.joints、massMatrixKgM2 及肌肉力矩按 elbow、socket.A、socket.B 等坐标名索引。
- 肌肉仍按双端直线张力近似。肉体元惯性和接触反力未回传，未实现肌腱绕骨和骨间碰撞。示例是力学检验机构，未按人体解剖结构和生理参数标定。

## 刚性骨碰撞

在 examples 下执行 `../build/bfs-units < rigid.jsonl`。示例中旋转臂受正力矩向挡块运动，第 61 帧开始反向施力。打开 rigid.html 可比较启用及关闭碰撞响应的两组独立求解。

```json
{"op":"rigidContacts","controls":{"socket":{"deg":20}}}
{"op":"driveChain","revision":1,"inertiaMode":"solid","rigidCollision":true,"dt":0.016666666666666666,"joints":{"socket":{"minDeg":-30,"maxDeg":45,"springNmPerRad":0,"dampingNmsPerRad":0.02,"loadNm":0.035}},"stiffnessNPerMM":{}}
```

- rigidContacts 使用与 pose 相同的绝对姿态。遍历刚性四面体和六面体，包括固定实体，使用凸体分离轴检测。线性骨和运动副没有碰撞体。contacts 只列出深度超过 0.0001 mm 的相交对。normal 从 a 指向 b 的分离方向，depthMM 为投影重叠深度。pointMM 为裁剪两实体棱边后得到的交叠区域代表点，并非完整接触面。
- driveChain 实体模式可选 rigidCollision，默认关闭以兼容历史模型。开启后要求初始状态无超容差重叠。每个关节子步按角度变化绝对值之和最多 0.5 度分段采样，发现重叠后用 18 次二分查找触碰边界。法向冲量通过联合惯量矩阵分配，零恢复系数，无摩擦。若余下运动再次受阻，则保留第一次碰撞时的安全姿态。
- rigidEvents 记录时间 timeS、实体对、法向、代表点、法向冲量 normalImpulseNs 和二分探测点的 probeDepthMM。该深度来自未提交的相交侧。持续受压可在同一帧多次产生冲量。求解失败不改变会话。
- 该机制仍为离散采样，薄障碍可能被跨过，多点接触按序处理。未处理摩擦和弹性反弹。全对检测适合小规模实验。

## V17 肉与实体骨的接触反馈

在 driveChain 的 inertiaMode 为 solid 时可设置 `"fleshFeedback":true`，默认关闭。可与 rigidCollision 分别启用。见 examples/pad.jsonl，工作目录为 examples。

每次肉与实体骨接触投影后，取自由点实际修正位移乘节点质量再除以肉求解步长，反向施加给接触骨。按世界原点累计线冲量与角冲量，移到关节枢轴后投影到各祖先转轴。只统计成功的子步。chain.joints 下的 fleshImpulseNms 是该次请求内累计的有符号角冲量，单位 N·m·s，未扣除限位反力。

这是分步近似。当前子步末更新角速度，后续积分更新姿态。没有回传固定锚点约束力、内部弹簧力或摩擦力。高质量比或高速碰撞时需缩短 dt 并检验稳定性。皮和毛不参与本项求解。

## V18 单自由度被动接触

工作目录为 examples 时，可向 bfs-units 输入 hold.jsonl。driveChain 请求在 solid 模式下启用 fleshFeedback 和 `"passiveContact":true`。默认关闭。V18 仅支持一个受驱自由度，V19 可沿联合运动方向求解。示例前 120 帧持续压向软垫，第 121 帧开始反向。

接触冲量阻碍自由运动时，先试算零位移能否支撑。否则在零到自由推进距离之间二分 12 次，用每个候选姿态对应的肉反冲量估算末速度。每次试算从相同的子步初态出发，只提交选定的肉状态。发生刚性碰撞的子步优先执行刚性响应，跳过肉反冲。试算本身不收敛时请求仍可能失败。

- passiveContact.probeCount 为额外的肉求解次数，未计入 substeps。
- passiveContact.removedKineticJ 为本请求中被动接触从关节自由运动中扣除的动能总和，单位 J。它不衡量全系统能量。
- chain.joints 下的 fleshImpulseNms 记录实际施加的角冲量。此模式限制反馈只能减速或停止，无法由组织回弹主动推动骨，不能模拟弹射。未启用时继续使用 V17 分步反馈。

## V19 多关节协同挤压与弹簧势能

在 examples 目录下将 dual_press.jsonl 输入 bfs-units，加载 dual_press.bfsu 并执行 96 帧。前 60 帧施加正力矩，第 61 帧反向，第 85 帧外加力矩归零。dual_press.html 是该次运行的正投影回放。

- driveChain 启用 solid、fleshFeedback 和 passiveContact 时，沿全部受驱关节的联合速度方向求解。用子步初态质量矩阵 M、自由角速度 v 和试算肉反冲量 J，以 1 + (vᵀJ)/(vᵀMv) 为目标推进比例，限制在 0 到 1 之间。实际角冲量为 (比例 − 1) Mv。各轴共享比例，一处受阻可能让无关关节也减速。适用于协同动作，尚不支持独立滑动或主动回弹。
- 动态肉求解返回 fleshSpringJ，单位 J。按末态自由节点累计 ½k‖x−goal‖²，位移换算为米，k 为求解器按节点质量与角频率平方累加的刚度。该值只包含节点恢复弹簧，不含体积约束、肌纤维、摩擦或骨关节势能。

## V20 局部接触减速

在 driveChain 中使用 `"inertiaMode":"solid","fleshFeedback":true,"passiveContact":true,"localContact":true`。省略 localContact 保持 V19 协同减速。examples/local_press.jsonl 在 examples 目录执行，连续 80 帧，第 61 帧开始反向。local_press.html 对比同一组指令开关 localContact 的数据。

- 由自由推进试算的肉反冲量选择各轴。角速度乘该轴反冲量为负的轴共同减速，其余轴沿原速度推进。各次试算均从子步初态重新计算肉形变。该近似允许未受阻轴继续转动，多个受阻轴仍共用比例，不求解独立接触点摩擦。
- 设受阻速度向量为 d，其余为 u，保留比例为 f。用子步初态质量矩阵 M 计算关节动能减少量 (1−f)[(1+f)dᵀMd/2 + uᵀMd]。若完全停止受阻轴会提高动能，回退到协同减速。该判据仅覆盖速度修正。启用 rigidCollision 时重新采样修正后的轨迹，发现刚体冲突则拒绝此次请求。
- chain.joints 的 brakedSteps 是当前请求内该轴被直接减速的子步数。fleshImpulseNms 记录完整质量矩阵对应的广义动量变化，未直接减速的轴因惯性耦合也可能非零。局部模式不改变皮和毛的职责。

## V21 三节手指与皮面面积探针

在 examples 目录下运行 `bfs-units < finger.jsonl`，加载 finger.bfsu 并以 60 Hz 推进 81 帧。finger.py 从参数生成模型和指令，finger.html 为本次运行的斜投影回放。食指样机包含 MCP、PIP、DIP 三个转动副、三块刚性六面体、三块柔性指腹及 15 个附着在肉外表面的四边形。额外刚性六面体是固定挡块。骨段长度 42、25、18 mm 为实验设定，未按个体标定。

动作由 step 按余弦曲线驱动至 15°、25°、15°，保持后伸展。指腹自由点由接触、体积和回弹求解。没有逐帧指定肉或皮的坐标。该实验不使用力矩闭环，挡块固定，未包含手掌、完整包覆皮肤、指甲或摩擦抓持。

含皮的 deform 和动态肉求解输出 skinAreas，按皮单元 ID 返回 areaMM2 及相对初始面积的 areaRatio。三角形使用叉积面积，非共面四边形取两种对角线剖分面积的平均值。skin2_3 为远节指腹外侧皮面。该量只读，不向肉施加约束，也不等于接触斑面积或压力。

## V22 连续指腹与六面体角点探针

在 examples 下运行 `bfs-units < finger_wrap.jsonl`。finger_wrap.py 独立生成模型和 81 帧驱动，保留 V21 的骨、挡块和动作。finger_wrap.html 的黄色虚线是 V21 同帧指腹前表面轮廓，可以关闭。两版静止几何、组织质量和初始皮面面积不同，面积比各自以本版初值为准。

PIP 和 DIP 两处使用共享截面。相邻柔性六面体共用两个骨点、两个自由点，皮面沿同一对自由点连接。删除四张内部皮面，保留 11 张外表面。覆盖范围为掌侧指腹，指背、指甲与掌根尚未建模。step 仍按角度驱动。

deform 和动态求解返回的 flesh 中，每个 softHex 新增两个只读字段。

- minCornerJacobian 为八角点的最小归一化有向三重积。沿底面点序取后邻边和前邻边，第三向量由底面指向对应顶面，三边单位化后计算。正交正向取 1，退化取 0，负值提示角点局部翻转。
- worstCorner 给出该最小值对应的连接点 ID。探针不修正几何，不参与动力学。角点均为正不能排除体元内部翻转或非相邻表面的自交。

## V23 环绕肉层与封闭指尖

在 examples 下运行 `python3 finger_shell.py` 生成模型和指令。三段刚性骨各有掌侧、背侧、近侧、远侧四个柔性六面体，末端再由一个柔性六面体封闭。相邻骨段共享转轴两点，背部骨端分离。外圈共享四个顶点，13 张皮面均附着于肉，只有连接手掌的根部一圈边界开放。弯曲时关节内部仍可能出现空隙。矩形截面与材料参数用于数值实验，未作解剖标定。

在该目录下用 `bfs-units < finger_shell.jsonl > result.jsonl` 运行 41 帧，再用 `node finger_shell.cjs frames < result.jsonl` 导出。需要 Node 22.2+，使用内置 zlib 压缩。skin 和 cutaway 子目录分别得到 1000 × 470 透明背景序列，包含固定挡块，按 60 fps 播放。自研正交光栅化使用深度缓冲、皮面顶点法线插值和刚体平面着色。finger_shell.html 为自包含慢放，允许旋转和隐藏近侧皮面。橙色为接触期间的指尖标识，不代表压力大小。

求解器在肉与刚体分离轴测试中预先检查缓存的刚体面法线。只有发现分离轴才提前退出，其余继续按原顺序求最小穿透轴。角点与残差为离散采样诊断，不能证明连续时间内没有自交。

## V24 分层收窄指尖

在 examples 目录运行下列命令。生成器读取同目录的 V23 模型和动作文件，不修改原文件。最后一条命令需要 Node 22.2 或更高版本。

```sh
python3 finger_taper.py
bfs-units < finger_taper.jsonl > result.jsonl
node finger_shell.cjs frames24 finger_taper.bfsu < result.jsonl
```

末段骨端从 85 mm 移至 82 mm。指尖底层和两层新增柔性六面体依次在 85、88 和 90 mm 处形成宽 14、11.6 和 7 mm 的截面。上层通过 under 与下层共享四个连接点。原末端内部面不再贴皮，新增八张侧面皮和一张端面皮。该模型共 15 个肉单元和 21 张皮面。指根和指节的截面仍为矩形，尺寸用于几何实验。finger_taper.html 可切换 V23 同帧对照、近侧剖视和局部放大。V23 和 V24 的末节骨长、肉层和容差设置均有差异。

step 新增可选参数 contactToleranceMM，取值为 0 到 0.0001 mm，默认 0。深度不超过该值的肉肉或骨肉重叠不做位移修正，不计入接触事件。penetrationMM 与 peakResidualMM 仍记录实际残差。体积收敛阈值与刚体碰撞检测不变。V24 示例使用 0.00002 mm。做零容差对照时从每条 step 指令删除该字段，并从 load 开始重新执行。

## V25 十二点截面与指甲材质

在 examples 目录运行，保留同目录下的 finger_taper.bfsu 和 finger_taper.jsonl。

```sh
python3 finger_oval.py
bfs-units < finger_oval.jsonl > oval-result.jsonl
node finger_shell.cjs frames25 finger_oval.bfsu finger_oval.skin.json < oval-result.jsonl
```

每段指骨四周各有 8 个柔性六面体，每圈外缘由 12 个点组成。末端有 8 个延伸体和 1 个中央封口体。各段沿用 V24 关节角和挡块，指尖端面位于初始 x = 89.3 mm。几何为近似椭圆的多边形，三个骨段的外圈尺寸相同。长轴方向仍是分段直线。模型为数值样机，未按真实指骨扫描标定。

finger_oval.skin.json 为渲染器的独立外观文件。nailUV 的键为四边形皮面 ID，值按该面连接点顺序给出四组二维坐标。渲染器在三角形内部按重心坐标插值，绘制甲床、甲半月及游离缘。指甲没有独立质量、厚度和刚度。rollDeg 控制外皮视图，cutFaces 列举剖视时隐藏的皮面。指甲颜色与剖视标记均不参与接触求解。

finger_oval.html 可离线切换 V24 与 V25、旋转、放大、隐藏指甲或近侧皮面。右上角为共享外圈和中节骨末端在骨局部平面上的投影。橙色是检测到挡块接触时的指尖提示，不能用作压力读数。

## V26 指节轮廓与压缩纹

在 examples 目录执行。生成器依赖同目录的 finger_oval 模型、外观和动作文件。

```sh
python3 finger_contour.py
bfs-units < finger_contour.jsonl > contour-result.jsonl
node finger_shell.cjs frames26 finger_contour.bfsu finger_contour.skin.json < contour-result.jsonl
node ../tests/finger_crease.cjs
```

指根、近侧指间关节、远侧指间关节和指腹最宽处的静止截面相对 V25 分别缩放至 102%、116%、104%、109%。同一截面的骨与肉共同缩放以保持初始六面体侧面共面。这个调整仅在建模时执行。动作期间骨保持刚性。关节位置、驱动曲线和挡块沿用 V25。尺寸为样机设计值，尚未经过个体解剖测量标定。

skinAreas 下的 edgeStrain 按三角或四边形皮面的顶点次序报告每条边相对初长的伸长率。第 i 项连接第 i 个点和循环意义下的下一点，负数表示缩短，正数表示伸长。探针从肉节点坐标读取几何，不增加质量或施加力。

外观文件中的 creases 绑定相邻两张四边形皮面，前一面的顶点 3、2 分别与后一面的 0、1 共用（从 0 计）。渲染器取相邻面对应纵向边缩短率的平均值，7% 时达到最大明暗变化。横向位置由皮面静止坐标 z 与 spanMM 确定，纵向为静止坐标 x 到接缝的距离，适合本例沿 x 轴建模的指节。效果仅改变着色，没有新增物理折叠、自碰撞或皮面位移。

finger_contour.html 包含 V25 和 V26 预计算回放。切换压缩纹可单独查看材质变化。CSV 的三个 strain 列对应三段掌侧中央皮面的第 1 号边，其中 0.01 表示伸长 1%。

### V27 单肌腱驱动三节手指

在 examples 目录执行以下命令，BFS 指向 bfs-units 的绝对路径。

```sh
python3 finger_tendon.py
"$BFS" < finger_tendon.jsonl > tendon.out
node finger_shell.cjs frames finger_contour.bfsu finger_contour.skin.json < tendon.out
```

driveChain 可选输入示例（合入已有请求）

```json
{"tendons":{"flexor":{"pullMM":10.8,"stiffnessNPerMM":0.25,"momentArmsMM":{"MCP":5,"PIP":4,"DIP":3}}}}
```

每条肌腱是施加在骨关节上的驱动关系，不增加实体单元。力臂按关节坐标给出，正负号决定转向。每个子步开始时以弧度角计算行程 Σrθ，伸长量为 max(0, pullMM − 行程)，乘刚度得到张力 N。关节力矩为张力乘有符号力臂再除以 1000，多条肌腱力矩相加。松弛后张力为零。固定力臂近似尚未模拟绕骨路径、滑轮或摩擦。

result.chain.lastStepTendons 按名称返回末子步积分前的行程、伸长、张力、弹性能及各轴力矩。joints 下的 tendonNm 和 muscleNm 分开报告。controls 为积分后姿态。可选 contactToleranceMM 控制接触残差容限（0 至 0.0001 mm）。

示例只改变收紧量，关节回弹与阻尼保持固定。沿用 V26 的肉单元接触反馈与皮面渲染。finger_tendon.html 内嵌预计算回放，可切换到 V26 对照。

### V28 屈伸拮抗

driveChain 的每条肌腱可选 slackMM（0 到 10000 mm，默认 0），表示初始松弛余量。新的伸长量为 max(0, pullMM − slackMM − 行程)。负力臂可用于伸肌，弯曲时也可能因行程为负而被动张紧。松弛余量应结合整个运动范围设定。

result.chain.joints 下的 opposingNm 是该坐标正、负两组肌腱力矩绝对值合计中的较小值，表示每个方向被抵消的力矩。tendonNm 仍为有符号净力矩。两者均取最后一个子步积分前的值。此探针只统计肌腱，不包含弹簧、接触和关节限位。

在 examples 目录运行 python3 finger_pair.py，由 finger_tendon.jsonl 生成同一屈肌输入下的双肌腱对照。使用与 V27 相同的模型与渲染命令，将输入改为 finger_pair.jsonl。伸肌的 4.3 mm 松弛量为该模型的演示参数，未经人体实测标定。

### V29 五指联动实验

driveChain 上限提高到 15 个广义坐标。hand.py 用同一个 grip 标量按各指行程系数驱动五条独立肌腱。四指各三个关节，拇指以三个转动副近似掌腕、掌指和指间关节。五条链共用固定掌架。每段掌骨和指骨附有一个柔性掌侧垫，皮面直接引用肉的顶点。此实验用于检查运动和接触，掌背尚未包皮，掌垫分段，拇指缺少真实对掌自由度。尺寸和力学参数均为原型值。

在 examples 目录中运行

```sh
python3 hand.py
"$BFS" < hand.jsonl > hand.out
python3 hand_view.py < hand.out > hand.csv
```

hand.html 内嵌三维点轨迹，按面平均深度排序，交叉处可能有遮挡误差。判定接触请使用求解器探针。fleshContacts 记录末子步首次约束修正前的肉接触对及其初始重叠量 depthMM，阈值与 initialContacts 相同。contactSteps 统计整帧有接触的子步数（包含刚体与肉）。peakResidualMM 为整帧各子步求解后最大残差。

### V30 拇指双轴对掌实验

driveChain 现支持 16 个广义坐标。opposition.py 从 V29 手模型生成球面副 thumb1。只保留一个共享支点，解除旧铰链另一端的共点约束，同步更新刚体、柔性垫和皮面引用。A 轴沿用屈曲轴，B 轴绕掌架 X 轴，按 AB 顺序组合。第六条肌腱 opponens 驱动 thumb1.B，行程取拇指屈肌行程的 45%。这组参数只用于该原型，尚未模拟真实鞍状关节和肌腱滑动路径。

在 examples 目录运行以下命令生成两组同帧数据和带轨迹对照的 opposition.html。

```sh
python3 opposition.py
"$BFS" < hand.jsonl > hand.out
"$BFS" < opposition.jsonl > opposition.out
python3 hand_view.py hand.out < opposition.out > opposition.csv
```

轨迹使用末节骨远端掌侧边中点。thumbZ、baselineZ 单位为毫米，表示朝掌宽方向的位置。仅凭这一维上的接近不能判断指腹相碰，接触应核对 fleshContacts。

### V31 拇食指侧捏与帧内接触记录

pinch.py 复用双轴拇指和 16 个关节坐标。食指末节增加末端与桡侧两个柔性六面体，皮面直接引用肉节点。六条肌腱按同一时间函数分别收紧、保持和放松。本例接触位置是拇指掌侧垫 thumbPad3 与食指侧垫 indexSide。该实验未标定真人接触压力。

在 examples 目录中执行

```sh
python3 pinch.py
"$BFS" < pinch.jsonl > pinch.out
python3 hand_view.py --pinch < pinch.out > pinch.csv
```

step 和 driveChain 在原有末子步 fleshContacts 之外返回 fleshEvents。每项包含两个肉单元 a、b、修正前重叠深度 depthMM、从 1 开始的帧内 substep、该子步时长 stepSeconds 和相对帧起点的子步结束时间 endOffsetSeconds。自适应重试和未采用的候选状态不进入记录。按 substep 去重后累加 stepSeconds 可估计有肉接触的时间，精度受离散步长影响。不能从重叠深度直接推算压力。

回放中黄色表示该帧内参与接触的皮面，白色刻度标出当前帧。定位按钮跳到接触时间最长的一帧。放大视图固定在捏合区域，伸展时手指可能移出画面。诊断视图仍采用面排序。

### V32 四指掌垫连接与皮面连通性

palm.py 在 V31 上生成四块掌背柔性垫和掌侧、掌背各三块跨掌骨的柔性六面体。连接单元通过 bone 和 secondBone 附着，整面共享节点。只在外露面生成皮。掌侧和掌背各有一个含 23 个四边形的共边连通片。两层尚未沿掌缘闭合，拇指根部与虎口仍独立。

在 examples 下运行 python3 palm.py，然后执行以下命令。

```sh
"$BFS" < palm.jsonl > palm.out
python3 hand_view.py --palm < palm.out > palm.csv
python3 ../tests/palm_pressure.py "$BFS" palm.bfsu palm_pressure.json
```

只读请求 {"op":"skinTopology"} 查询全部皮面，可选 faces 为一组不重复的皮面 ID。components 列出通过完整边连通的面组，boundaryEdges 给出选区仅一面使用的边，nonManifoldEdges 给出超过两面共用的边，edgeCount 为不同边数。计算按节点 ID，单点相接不合并，无法据此排除几何自交。

压力测试在中指掌垫上放入 0.2 mm 的压块干涉，检查局部形变及相邻掌垫位移。该静态测试独立于侧捏回放。位移是原型求解结果，未经真人材料参数标定。

### V33 两侧掌缘与边界环

rim.py 在四指掌部增加两块柔性六面体，分别依附于食指和小指掌骨外侧。食指掌骨桡侧面向腕端逐渐内收 3 mm，指根轴不动。每侧五个四边形皮面共享相邻掌垫和掌背的边。

skinTopology 新增 boundaryLoops 与 irregularBoundaryVertices。前者按相邻顺序列出简单边界环节点，最后一点连接首点。后者列出边界度数不等于二的节点，含这些节点的边界分量不强行拼环。手掌选区含 56 个面，腕端和指根端各留一个 16 边环。探针按节点 ID 判断，不能替代碰撞检测。虎口与拇指根部尚未接入该选区。

在 examples 目录运行以下命令。侧压测试用独立压块向小指侧掌缘压入 0.2 mm。回放中边界线为透视检查用的叠加标记。

```sh
python3 rim.py
"$BFS" < rim.jsonl > rim.out
python3 ../tests/rim.py "$BFS" rim.bfsu rim_probe.json
python3 hand_view.py --rim rim_probe.json < rim.out > rim.csv
```

### V34 虎口双骨附着与边应变

webbing.py 从 V33 生成虎口原型。单个柔性六面体 web 附着到 thumbBone1 和 indexBone0。拇指侧共用 thumbPad1 的一整面并移除内部皮面。食指侧只共用一个骨锚点，尚未与掌缘整面缝合。其余五个外露面直接从肉节点生成四边形皮。动作输入继续使用 V31 侧捏肌腱行程。

flesh 下每个柔性单元的 edgeStrain 报告全部实体边的工程应变极值 min 和 max，以及对应的节点对 minEdge 和 maxEdge。工程应变为当前长度除以静止长度减一，正值表示伸长，负值表示缩短。四面体采样六条边，六面体采样十二条边，不含对角线。皮面 skinAreas 中的逐边数组保持原格式。边应变不能直接解释为应力或人体组织耐受极限。

在 examples 目录运行

```sh
python3 webbing.py
"$BFS" < webbing.jsonl > webbing.out
python3 hand_view.py --web < webbing.out > webbing.csv
```

虎口特写以紫色标出 web 皮面，蓝色、红色叠加线表示当前最小和最大边应变。极值对应的边会随时间切换，逐帧节点对见 CSV。

### V35 虎口共享面和柔性六面体角点约束

commissure.py 从 V34 模型生成两块柔性六面体。web 随拇指骨运动，webPalm 附着于食指掌骨。两块组织通过四个节点共享一整面，各自另一端与拇指垫、食指掌垫共享面。三处内部界面不铺皮。为避开掌侧连接体，固定拇指根部的截面经过调整，关节支点和肌腱指令保持不变。

柔性六面体可在 material 中指定 cornerFloor（0.01 到 0.95），与 frequencyHz 和 dampingRatio 一起使用。未指定时保留原求解路径。每次迭代对八个角的有符号归一化雅可比值进行检查，按逆质量分配位置修正，固定节点保持不动。之后继续求解体积与接触。若最终最低角点值比设定值低超过 0.0001，报告未收敛。本例两块虎口组织均设为 0.18。角点取样不能证明整个六面体内部无翻折，也不限制最大边应变。

在 examples 目录执行

```sh
python3 commissure.py
"$BFS" < commissure.jsonl > commissure.out
python3 hand_view.py --joined < commissure.out > commissure.csv
python3 ../tests/commissure.py "$BFS" commissure.jsonl commissure.out
```

绿色轮廓是两个虎口单元间的共享面投影。红蓝线仅表示拇指侧单元的应变极值。CSV 中 palmQuality、palmMin、palmMax 和 palmVolumeError 对应掌侧单元 webPalm。

### V36 柔性单元边应变限制

softTet 和 softHex 的 material 可选 strainLimit（0.01 至 0.95）。取 0.25 时，边长允许在静止长度的 75% 到 125% 之间变化。该值是演示参数，尚未经过人体组织标定。多个肉单元共用一条边时取最严格的限制，按节点逆质量分配校正量。固定骨锚点不移动。未设置该参数的单元不额外施加限制。

启用时 flesh 中的 strainExcess 是当前最严重的超限量，超过 0.0001 时 converged 为 false。约束仅针对实体棱边，不覆盖对角线或主应变。检查相邻单元的负担变化时，可查看 CSV 的 oldThumb、newThumb、oldIndex、newIndex 列。相邻组织仍可能承受更大的局部应变。

在 examples 目录执行下列命令。两版使用相同模型几何和肌腱行程，只有虎口材料参数不同。

```sh
python3 strain.py
"$BFS" < commissure.jsonl > before.out
"$BFS" < strain.jsonl > after.out
python3 hand_view.py --strain before.out < after.out > strain.csv
python3 ../tests/strain.py "$BFS" strain.jsonl after.out
```

### V37 虎口双侧体积细分

refine.py 将 V36 的 web 和 webPalm 各分成两个柔性六面体。沿指定方向取三条棱上的点确定截面，再用第四条棱与平面的交点完成切分。两侧各用 under 连接内层和外层，所有内部面不铺皮。两个原有骨附着面及中间接缝保留。拇指侧切分比例为 0.35，掌侧为 0.5。材料、密度与肌腱行程均沿用 V36。细分改变了离散节点的质量分配和弹性响应。

在 examples 目录执行

```sh
python3 refine.py
"$BFS" < strain.jsonl > before.out
"$BFS" < refine.jsonl > after.out
python3 hand_view.py --refine before.out < after.out > refine.csv
python3 ../tests/refine.py "$BFS" refine.jsonl after.out
```

应变着色取每块虎口组织的最大绝对边应变。蓝红线标记拇指侧两个单元中的极值边，绿色轮廓显示三处共享截面。横条对比 V36 与 V37 的整体极值。CSV 的 webInner 和 webPalmInner 列分别记录两块新增内层组织。显示色用于诊断，不改变皮面材质。细分后的棱边集合已经改变，跨版本直接对比时应优先选择保留原拓扑的相邻掌垫和拇指垫。

### V38 五指指背包覆与双视角输出

从 refine 模型生成 dorsal。保留关节轴、支点和输入动作，将相邻指骨背侧的边各退让 4 mm，为弯曲留出空间。刚性体的质量和惯量会随几何改变。每指的 3 个柔性六面体通过 2 个跨关节柔性六面体连接。每个连接处共用 4 个节点，内部共享面不铺皮。五片指背共 95 个四边形皮面。骨只驱动锚点，肉承担变形和接触，皮只跟随外表面。未引入动作专用的位移修正。

在工程根目录执行，假设构建目录为 build，已编译 bfs-units。原始输出可用于多次检查和渲染。

```sh
python3 examples/dorsal.py
(cd examples && ../build/bfs-units < dorsal.jsonl) > dorsal-results.jsonl
python3 tests/dorsal.py build/bfs-units examples/dorsal.jsonl dorsal-results.jsonl
python3 examples/hand_view.py --dorsal < dorsal-results.jsonl > dorsal.csv
node examples/finger_shell.cjs hand_frames examples/dorsal.bfsu examples/dorsal.skin.json < dorsal-results.jsonl
```

打开 examples/dorsal.html 查看回放。hand_frames/back 和 palm 是两组 800×840 的透明 PNG。青色标示可见的刚性体，指侧、指根与掌背之间还未完整包覆。CSV 的 dorsalQuality 为 25 个新增肉单元的最低角点雅可比质量，dorsalMin 和 dorsalMax 是边的相对长度变化，dorsalVolumeError 是最大绝对相对体积误差。第 15 帧的短时侧捏只验证这组动作，不能据此推断持续抓握稳定性。

### V39 指侧组织与接触诊断

五指的 15 段指骨各有两块侧垫，沿用 indexSide，新增 29 个柔性六面体与 145 个四边形皮面。以骨侧面的局部法向确定厚度，外圈向面中心收缩 6%。骨与侧垫共用四点，接合面无皮。各段侧垫还未跨关节连成完整皮面。

以下命令从工程根目录运行。lateral.jsonl 使用原动作驱动重新积分，lateral_poses.jsonl 保存 V38 的 31 组控制角，分别调用 deform。固定姿态的接触与动力学子步接触含义不同。

```sh
python3 examples/lateral.py
(cd examples && ../build/bfs-units < lateral.jsonl) > dynamic39.jsonl
python3 examples/hand_view.py --lateral < dynamic39.jsonl > dynamic39.csv
node examples/finger_shell.cjs moving examples/lateral.bfsu examples/dorsal.skin.json < dynamic39.jsonl
(cd examples && ../build/bfs-units < lateral_poses.jsonl) > fixed39.jsonl
python3 tests/lateral.py build/bfs-units examples/lateral_poses.jsonl fixed39.jsonl
node examples/finger_shell.cjs fixed examples/lateral.bfsu examples/dorsal.skin.json < fixed39.jsonl
python3 examples/lateral_view.py fixed inspection < fixed39.jsonl
```

可用 pose_replay.py lateral.bfsu 从标准输入读取其他兼容的 driveChain 输出，生成固定姿态查询。动态回放中“定位最大伸长”会暂停并标出极值边。当前在第 27 帧 indexFlankHigh3 仍有 126.9% 的局部边伸长。体积守恒不保证边长稳定。第 15 帧侧捏接触只持续约 3.13 ms。

### V40 指侧应变限制

reinforced.py 从 V39 读取模型，仅为 30 个指侧肉单元设置 material.strainLimit = 0.25。两端按可动节点的逆质量投影，骨锚点保持固定。短边对惯性位移尤其敏感，单独限制体积不能防止剪切拉长。25% 是此样例的双向工程限值，并非人体组织测量值。求解器允许 0.0001 的应变超限误差。

接触求解中，若某个投影轴已表明重叠不超过容差，可在确定仍会迭代的轮次提前返回。最终轮或可能收敛的轮次仍计算精确残差。此优化不改变模型的接触容差。

在工程根目录运行以下命令。dynamic39.jsonl 沿用上节的输出，CSV 由旧版回放生成。对比图表示同一输入驱动下每帧所有指侧边的最大伸长率，峰值边可能不同。点击“定位旧版峰值”可复查第 27 帧。

```sh
python3 examples/reinforced.py
python3 tests/reinforced.py build/bfs-units
python3 examples/hand_view.py --lateral < dynamic39.jsonl > dynamic39.csv
(cd examples && ../build/bfs-units < reinforced.jsonl) > dynamic40.jsonl
python3 examples/hand_view.py --reinforced dynamic39.csv < dynamic40.jsonl > reinforced.csv
node examples/finger_shell.cjs frames40 examples/reinforced.bfsu examples/dorsal.skin.json < dynamic40.jsonl
```

tests/index_motion.json 取自 V39 的 31 帧食指关节角。快速测试只保留食指骨链和末节单侧组织，以相同的角度输入隔离材料参数对形变的影响。完整手部则通过 driveChain 独立积分，检查指间接触与整体运动。

### V41 三层指尖与压入测试

rounded.py 用五组三层柔性六面体替换原食指的单层末端。每指沿末节局部轴延伸，按指宽缩放，截面缩至基底的 94%、68%、34%。每层共享四个节点，只有外露面铺皮。指尖仍为分段收窄的四边形截面。cap_press.py 从同一模型截取食指末节，压板先走过 0.1 mm 间隙再压入 0.4 mm。回弹指标只测最远端沿轴线的坐标。

工程根目录运行以下命令。rounded_poses.jsonl 来自 V40 动力学角度，各姿态独立求解。另附 rounded.jsonl 供整手动力学重算，固定姿态检查不能替代此项验证。

```sh
python3 examples/rounded.py
python3 examples/cap_press.py
python3 tests/rounded.py build/bfs-units
(cd examples && ../build/bfs-units < cap_press.jsonl) > press41.jsonl
python3 examples/cap_view.py < press41.jsonl > press41.csv
(cd examples && ../build/bfs-units < rounded_poses.jsonl) > poses41.jsonl
node examples/finger_shell.cjs frames41 examples/rounded.bfsu examples/dorsal.skin.json < poses41.jsonl
```

### V42 整手连续动作探针

motion_probe.py 从标准输入读取一次 load 及其后的连续 step 或 driveChain 响应。位置和应变取每帧末状态，接触来自完整的子步事件。分组 JSON 将名称映射到肉单元 ID 数组，可替换为其他模型的分组。rounded.probes.json 对五根手指分别监控三层末端组织。

```sh
(cd examples && ../build/bfs-units < rounded.jsonl) > motion42.jsonl
python3 examples/motion_probe.py examples/rounded.probes.json < motion42.jsonl > probe42.json
python3 -B tests/motion_probe.py build/bfs-units motion42.jsonl
node examples/finger_shell.cjs views42 examples/rounded.bfsu examples/dorsal.skin.json < motion42.jsonl
python3 examples/rounded_view.py views42 probe42.json hand42.html
```

BFS-MotionProbe/1 的 frames 数组从第 1 帧开始编号。groups 下的 strain 为绝对值最大的有符号边应变，edgePoints 为其世界坐标（毫米）。minQuality 对应最低角点雅可比质量，位置由 worstCell 和 worstCorner 标识。volumeError 为最大绝对相对体积误差。strainExcess 只统计模型实际配置的材料限值。peakStrainFrames 给出各组首次达到绝对峰值的帧。failedFrames 列出未收敛帧。未成功执行的命令、回退的时间和冲突的子步时长会终止分析。

contactMS 是全手肉与肉接触的累计子步时长（毫秒），同时接触不重复计时。contacts 逐对单独统计，不宜直接相加。boneSteps 记录肉与骨接触的子步数，rigidEvents 记录刚体事件。残差与求解前的接触深度含义不同。双视角回放限定为上述手部相机与五指分组，遮挡时仍叠加诊断线。

### V43 体积约束与接触候选缓存

每次 deform 在进入迭代前，从所有约束面收集可动节点并去重，保持原有的求和顺序。串行投影在每条约束开始时重置梯度，体积只读查询不计算梯度。并行执行共享节点约束时不能直接共用这块临时存储。

求解器在每个柔性体的轴对齐包围盒外预留 0.25 mm。该值仅用于筛选候选对，不改变接触距离和容差。每轮及每次位置修正后核对实际边界，任一单元越界就重建候选表，并按原有顺序继续。缓存不跨 deform 调用。expanding_contact 测试从距侧壁 0.4 mm 的肉垫开始，检查受压后的横向扩张、贴壁和体积收敛。

同一机器上比较两个 Release 构建，可在工程根目录运行以下命令。两个程序读取同一目录下的模型，交替执行，所有响应须逐字节相同。计时包含进程启动、读取和输出。删除 --frames 3 可测完整序列，完整序列计算较慢。

```sh
python3 tests/solver_compare.py ../old/build/bfs-units build/bfs-units examples/rounded.jsonl --frames 3 --repeat 3
python3 tests/expanding_contact.py build/bfs-units
```

### V43 连续接触探针

motion_probe.py 在原有累计接触时间之外新增 contactRuns 和 longestPairContactMS。每段记录同一对肉单元连续发生接触的求解子步，包含起止时间（秒）、起止帧和子步编号、累计毫秒数。交换两单元次序或同一子步重复报告均不新增区间。相邻帧的区间按绝对时间合并，端点误差容许 1 纳秒。间断后重新接触另起一段。这里衡量的是采样到的接触子步，不能单凭持续时间推断握力。

V42 同一驱动下，第 15 帧的 indexSide 与 thumbPad3 在子步 2–4、8、11–12 接触，累计 3.125 ms，最长一段 1.5625 ms。双视角回放的细横条按实际时间比例标出当前帧内的接触，多个部位同时接触时区间会重叠。

### V44 双指压缩反馈

grip_fixture.py 从 rounded.bfsu 取出食指末节和三层指尖，复制后绕 Z 轴旋转 180° 对置。两侧分别由直线移动副驱动。grip.py 通过标准输入输出逐帧调用自研求解器，两个实验的右侧均后退 0.54 mm 后返回。反馈组只改变左侧移动副下一帧的行程，不修改组织节点。反馈量是两端肉层沿轴线缩短量之和，目标为 0.40 mm，增益 0.7，单帧补偿变化上限 0.06 mm，失去接触时按限速靠拢。松开时逐步消除补偿。该控制器适用于这套双滑台装置，不能由压缩量直接推算握力，也未接入整手关节链。

在工程根目录运行以下命令。open 和 closed 的 JSON 报告附有每帧驱动位置、补偿量、压缩量以及接触时长，JSONL 记录实际发给引擎的控制指令。重放指令只能复现本次轨迹，修改扰动后应重新运行反馈程序。

```sh
python3 examples/grip_fixture.py
python3 -B examples/grip.py build/bfs-units grip-results
python3 examples/grip_view.py grip-results
python3 -B tests/grip.py build/bfs-units
```

### V45 整手关节角侧捏反馈

startPose 以当前模型及指定关节角求解初始形变，保存每个节点的位置和附着目标，清空速度与时间，随后由 step 推进。要求当前 revision 和 controls 对象。若静态形变不收敛或刚体重叠，原运动状态保留。成功会替换已有运动，不修改模型版本。它初始化的是规定关节运动，不能用于恢复动力学速度。

hand_hold.py 采用 V43 第 15 帧的骨骼角度作为 pinch_seed.json，重新求解静态初始状态。两组都使用同一整手模型、同一食指末节微屈轨迹和相同的拇指球面副 B 轴名义角度。保持阶段施加最大 0.70° 的对掌角回退。反馈组读取前一帧 indexSide 和 thumbPad3 相对骨附着目标在食指侧面法线上的位移，按局部压缩估计调整下一帧拇指角，目标 0.105 mm，每帧补偿变化不超过 0.17°。压缩估计不等同于接触力。控制器不写肉或皮的坐标。释放阶段回到初始侧捏预备角，不展开整只手。每个目标姿势检查刚体重叠，未做帧间连续刚体碰撞证明。

工程根目录运行以下命令。重放保存的 commands.jsonl 可复核结果，改变扰动后需重新运行控制器。

```sh
python3 -B examples/hand_hold.py build/bfs-units hold45 open
python3 -B examples/hand_hold.py build/bfs-units hold45 closed
python3 -B tests/hand_hold.py build/bfs-units hold45
node examples/finger_shell.cjs hold45/frames examples/rounded.bfsu examples/dorsal.skin.json < hold45/closed/results.jsonl
python3 examples/rounded_view.py hold45/frames hold45/closed/probe.json hold45/hand.html hold45/open/probe.json
```

报告中 pinchRuns 和 longestPinchMS 只统计指定的拇指与食指接触对。每帧 pinchMS 表示接触子步时间总和，nominalDeg 是相对初始 B 轴的名义角度增量，correctionDeg 是反馈补偿。两组均为 31 帧、60 Hz，不代表从伸直手掌起始的肌腱驱动结果。

### V46 拇指双轴肌腱反馈

从 startPose 开始 driveChain 时，活动关节继承预备角度，初速度为零。碰撞路径采样保留未驱动关节的姿态。实验使用整手模型，只有 thumb1 球面副的两个转轴参与动力学，食指和其他关节保持初始姿势。两组输入使用相同的对掌名义轨迹和 0.70° 等效角度回退。该扰动施加在指令端，未施加外力。

用静态弹簧平衡关系将目标角度换算成两条肌腱的牵引量。设 θ 为弧度，力臂 r = 6 mm，肌腱刚度 k = 10 N/mm，关节弹簧系数 K = 0.10 N·m/rad。牵引量为 θ(r + 1000K/(rk)) mm。引擎据实际角度计算肌腱张力和扭矩，结合实体惯量、阻尼和组织反作用积分。反馈只调节 B 轴的牵引指令。参数用于工程对照，未经人体测量标定。

```sh
python3 -B examples/hand_hold.py build/bfs-units hold46 open --tendon
python3 -B examples/hand_hold.py build/bfs-units hold46 closed --tendon
python3 -B tests/tendon_hold.py build/bfs-units hold46
node examples/finger_shell.cjs hold46/frames examples/rounded.bfsu examples/dorsal.skin.json < hold46/closed/results.jsonl
python3 examples/rounded_view.py hold46/frames hold46/closed/probe.json hold46/hand.html hold46/open/probe.json
```

报告中 correctionDeg 是目标角补偿，actualDeg 是实际 B 轴角度，pullMM 为牵引量，tensionN 记录该帧最后一个动力学子步的肌腱张力，不能用作指尖握力读数。

### V47 拇食指五轴协同侧捏

在 V46 的两个拇指转轴之外，增加食指三个铰链的实体惯量求解。一条屈肌腱以 5、4、3 mm 力臂依次跨过三个铰链。用 9 N 初始预载和预备姿势反算被动扭转弹簧系数，使初始弹簧力矩与肌腱力矩平衡。肌腱刚度为 6 N/mm。以上均为实验设定。

在初始牵引量上，每度名义对掌指令增加 0.04 mm 的食指屈肌腱牵引，每度反馈补偿增加 0.02 mm。两组使用相同的名义指令和回退扰动，反馈组结合上一帧的组织压缩和接触信息共同修正拇指 B 轴和食指牵引量。五轴模式在释放时将卸载补偿变化限制到每帧 0.12°，避免二次触碰。其余关节保留预备姿态。

```sh
python3 -B examples/hand_hold.py build/bfs-units hold47 open --coupled
python3 -B examples/hand_hold.py build/bfs-units hold47 closed --coupled
python3 -B tests/coupled_hold.py build/bfs-units hold47
node examples/finger_shell.cjs hold47/frames examples/rounded.bfsu examples/dorsal.skin.json < hold47/closed/results.jsonl
python3 examples/rounded_view.py hold47/frames hold47/closed/probe.json hold47/hand.html hold47/open/probe.json
```

报告增加 indexDeg（由近到远的三个关节角）、indexPullMM、indexTensionN 和 indexTorqueNm。张力和力矩取每帧末子步，回放将 N·m 换算为 N·mm。该实验从接近接触的姿态开始，验证短程保持与释放，不含外物、摩擦或负载抓取。

### V48 五指关节侧面与体积探针

从 rounded 生成 gusset，保留 35 个骨单元。在五指各两处指间关节的两侧各补一组 4 个柔性四面体，共 20 组。首个四面体跨接相邻骨段，其余通过 under 共享组体积约束。删除接缝处 40 个四边形，新增 100 个依附于肉的三角形。模型合计 186 个肉单元、520 个皮单元。皮面只负责外观，毛系统未改动。

每侧 21 个皮面连为一个带单边界环的开放曲面。此检查只覆盖手指侧面，无法证明整手封闭或没有自交。组体积约束允许组内重新分配体积。gusset_probe 逐帧从顶点计算四面体有向体积与静止体积之比，输出极值、对应单元、非正体积列表、组相对误差及最小皮面面积比。它只检查采样帧，不能排除子步中的翻转。侧捏反馈扣除起始姿态的组织位移，读数为相对压缩估计（毫米），可能为负，不能当作接触力。

在工程根目录执行以下命令。open 关闭反馈，closed 启用反馈，两者使用同一五轴驱动。最后一个回放参数用于透视叠加，包含被遮挡的三角形，颜色表示所依附四面体的体积变化。

```sh
python3 examples/gusset.py
(cd examples && ../build/bfs-units < gusset_poses.jsonl) > poses48.jsonl
python3 -B tests/gusset.py build/bfs-units poses48.jsonl
python3 -B examples/gusset_probe.py < poses48.jsonl > bend48.json
python3 -B examples/hand_hold.py build/bfs-units hold48 open --gusset
python3 -B examples/hand_hold.py build/bfs-units hold48 closed --gusset
python3 -B examples/gusset_probe.py < hold48/closed/results.jsonl > hold48/closed/gusset.json
node examples/finger_shell.cjs hold48/frames examples/gusset.bfsu examples/dorsal.skin.json < hold48/closed/results.jsonl
python3 -B examples/rounded_view.py hold48/frames hold48/closed/probe.json Hand48.html hold48/open/probe.json hold48/closed/results.jsonl
```

### V49 柔性四面体局部体积限制

在 softTet 的 material 中可选填 volumeLimit，范围 0.01 至 0.95。值为 0.45 时，允许单元在初始体积的 55% 至 145% 内重新分配。未设置时保留原行为。独立单元仍约束到初始体积。共享体积组内，求解器按顶点逆质量将超限单元投影到最近边界，再执行组体积和接触投影。固定骨点不参与位移。若约束冲突，最终超限量超过 1e-4 会导致 converged 为 false。该阈值是手模型的工程试验参数，未经过人体组织实验校准。

flesh 中的 volumeLimitExcess 表示超出允许区间的相对量。gusset_probe.py 同时报告 boundedCells 与 maxLimitExcess，并用四个顶点独立复算有向体积。手模型所有 80 个侧面四面体均启用 0.45。原 V48 的命令可用于新模型。对比时可直接重放已保存的 commands.jsonl，这会固定控制输入，不能衡量重新运行反馈控制器后的握持时长。

短片段渲染时，可在 finger_shell.cjs 材质路径之后传入预期帧数（正整数，不计 load 和 startPose）。例如在 examples 目录运行以下命令，使用已有的侧捏命令。

```sh
head -n 9 ../hold48/closed/commands.jsonl | ../build/bfs-units > sample49.jsonl
python3 -B gusset_probe.py < sample49.jsonl > sample49.json
node finger_shell.cjs frames49 gusset.bfsu dorsal.skin.json 7 < sample49.jsonl
```

### V50 接触中断探针

motion_probe.py 在 contactGaps 中逐对列出两次接触间的空档。beforeFrame 和 beforeSubstep 指最后一次接触，resumeFrame 和 resumeSubstep 指重新接触。startS、endS 采用全序列时间轴，durationMS 为中断时长。初次接触前和最终释放后不计为中断。接触事件取自求解器子步，采样间隔以内的物理细节无法判定。中断可能是动作本身的结果。

hand_hold.py 另提供 pinchContinuity（indexSide 与 thumbPad3）和 digitContinuity（名称以 index 和 thumb 开头的两组肉单元之间的事件并集）。两组统计均包含 spans、gaps、contactMS、longestMS、gapMS。不同接触对在同一时间段只累计一次。合并相邻区间的时间容差为 1e-9 秒。当前指组按示例模型命名识别。其他模型可调用 motion_probe.continuity 并传入自行筛选的 contactRuns。

按 V48 的 open、closed 和渲染命令重新生成数据及回放。回放可选固定驱动或反馈控制的接触记录，点击“定位下一次中断”会跳到空档开始的帧，手部画面始终展示反馈控制。可使用以下命令核验完整轨迹。

```sh
python3 -B tests/coupled_hold.py build/bfs-units hold48 --gusset
python3 -B tests/gusset.py build/bfs-units hold48/open/results.jsonl
python3 -B tests/gusset.py build/bfs-units hold48/closed/results.jsonl
```

### V51 逐子步分离请求

step 和 driveChain 新增 correctionEvents。原有 fleshEvents 保留首轮检测及阈值规则，反馈控制仍使用该通道。新通道记录每个已接受子步内、所有迭代中超过接触容差并调用肉间分离求解的单元对。同一子步同一对仅记录一次。firstPass 从 1 开始，passes 是触发分离的轮数，peakDepthMM 为这些轮次中最大的求解前重叠深度。子步号从 1 开始，endOffsetSeconds 相对于当前帧起点。fleshCorrections 仅表示末子步。重试废弃的子步不会记入输出。

motion_probe.py 新增 correctionRuns、correctionGaps、每帧 corrections 与 correctionMS。旧数据缺少该通道时不生成这些字段。hand_hold.py 的 pinchCorrections 汇总指定肉单元对的分离请求。时长按触发请求的子步计算，不能等同于实测接触时间。无请求可能是间隙、恰好贴合或重叠低于阈值。分离请求也不能证明顶点实际位移。该记录不能直接推算接触力。

可重放已有反馈组并复用通过一致性检查的旧帧。audit_replay.py 要求 Python 3.10+，比较新旧求解结果中除两个新增字段外的全部字段，发现差异即停止。以下假设原始记录在 hold50/closed，图片和固定驱动参考组与之配套。

```sh
(cd examples && ../build/bfs-units < ../hold50/closed/commands.jsonl) > replay51.jsonl
python3 -B examples/audit_replay.py hold50/closed < replay51.jsonl > probe51.json
python3 -B examples/rounded_view.py hold50/frames probe51.json Hand51.html hold50/open/probe.json replay51.jsonl
```

### V52 子步末肉单元有符号间距

在 step 或 driveChain 请求中加入 `"gapPair":["indexSide","thumbPad3"]`。指定两个不同的柔性四面体或六面体 ID。返回 gapPair 和 gapSamples。每个已接受的子步只有一个末端样本，其中 substep 从 1 开始，stepSeconds 和 endOffsetSeconds 单位为秒，后者从帧起点计。gapMM 正值为两凸包的欧氏间距，负值绝对值为分离所需的最小平移长度，零为贴合。

计算使用双精度投影，枚举面法线、边对叉积及点边和点点方向。输入仍来自单精度求解坐标。接近数值精度和接触容差时，应结合量级解释。间距只针对所选肉单元的凸包，不能代表整根手指、皮面或整个子步内的连续状态。探针不施加力，不改变碰撞阈值。

使用已有侧捏记录重新求解，核对旧版物理输出，再生成带子步选择器的回放。要求 Python 3.10+。hold50 目录结构参见 V51。切换帧后默认显示首个子步，柱图按当前帧缩放。

```sh
python3 -B examples/gap_replay.py build/bfs-units hold50/closed indexSide thumbPad3 > probe52.json
python3 -B examples/rounded_view.py hold50/frames probe52.json Hand52.html hold50/open/probe.json hold50/closed/results.jsonl
```

### V53 帧内肌腱牵引插值

driveChain 的每条 tendon 可选填 startPullMM（范围与 pullMM 相同，0 至 10000 毫米）。若提供，关节步 k 使用 startPullMM + (pullMM - startPullMM) × k / jointSteps，k 从 1 开始，末步到达目标。chain.pullSamplesMM 按肌腱名列出实际输入。未指定时沿用原来整帧恒定的目标。采样随关节时钟推进，肉求解重试不会重复推进牵引。该输入只影响肌腱张力和力矩，肉和皮的约束保持不变。

ramp_pulls.py 以同名肌腱的上一帧目标为起点，保留显式起点。首次出现或动作重置后第一帧保持原指令。以下示例使用 V52 的侧捏重放输入（每条 driveChain 带 gapPair 选择 indexSide、thumbPad3）以及配套的 probe52.json。两组沿用已记录的补偿量，比较同一组帧末目标的两种驱动方式。未重新运行外层反馈控制器。两组自适应子步数可不同，按时间比较。命令示例假设当前目录为工程根目录。

```sh
mkdir -p ramp53
python3 -B examples/ramp_pulls.py < commands52.jsonl > ramp53/commands.jsonl
(cd examples && ../build/bfs-units < ../ramp53/commands.jsonl) > ramp53/results.jsonl
python3 -B examples/ramp_report.py ramp53 probe52.json > ramp53/probe.json
node examples/finger_shell.cjs ramp53/frames examples/gusset.bfsu examples/dorsal.skin.json < ramp53/results.jsonl
python3 -B examples/rounded_view.py ramp53/frames ramp53/probe.json Hand53.html probe52.json ramp53/results.jsonl
```

### V54 连续牵引下的逐帧反馈

hand_hold.py 的 --linear 用连续肌腱牵引重新运行原控制器。--tracking 只适用于 closed，在保持阶段用当前与下一帧名义角之差抵消计划扰动，再按本帧压缩误差调整下一帧目标。只读取预先给定的动作曲线和已经完成的测量，不读取未来的求解结果。目标压缩量为相对于起始姿态的 0.105 毫米。控制增益为试验值 1.45 度/毫米，每帧最多改变 0.17 度补偿，总补偿限于 −0.35 至 0.95 度。没有检测到接触时使用 0.16 度的恢复量。每条肌腱以上一帧的末端牵引量为下一帧的起点。保持结束后沿用原释放策略。

该控制器只影响手部示例的骨骼驱动输入。模型的接触、体积和弹性求解沿用通用规则。名义角在此例中包含人为施加的已知扰动，未知外力和其他抓握类型需要独立验证。逐帧反馈在离线求解中执行，未测试交互帧率。

以下命令在源代码根目录运行，ramp53/probe.json 为上一版录制补偿回放的报告。将 --tracking 换成 --linear 并改用另一输出目录可复现实验对照。feedback_compare.py 校验每帧补偿与实际测量的一致性，按第 7 至 21 帧统计压缩平均绝对误差，峰值压缩量则覆盖全序列。

```sh
python3 -B examples/hand_hold.py build/bfs-units hold54 closed --tracking
python3 -B examples/feedback_compare.py hold54/closed ramp53/probe.json
python3 -B tests/gusset.py build/bfs-units hold54/closed/results.jsonl
node examples/finger_shell.cjs hold54/frames examples/gusset.bfsu examples/dorsal.skin.json < hold54/closed/results.jsonl
python3 -B examples/rounded_view.py hold54/frames hold54/closed/probe.json Hand54.html ramp53/probe.json hold54/closed/results.jsonl
```

### V55 通用皮面与渲染

向已载入模型的 bfs-units 发送 `{"op":"skinPlan"}`。covered 为已贴皮面数，missing 为建议新增数。若有缺面，可检查 result.patch.changes.units 后将整个 result.patch 作为下一条指令提交。旧 revision 会被拒绝。接口按完整面点 ID 统计骨与肉体元的共同边界，排除内面，保留现有皮面。几何上靠近或重合但 ID 不同的面不会自动焊接。覆盖率不代表水密性。

在工程根目录执行（Node.js 22.2+）。cover.py 只创建新文件。输入模型应经过四系编译器校验。先用四系样例出图，再用受压回弹序列检查相机。

```sh
python3 -B examples/cover.py build/bfs-units examples/four.bfsu covered.bfsu
node units/render.cjs covered.bfsu still examples/oblique.json
python3 -B examples/cover.py build/bfs-units examples/press.bfsu covered-press.bfsu
(cd examples && ../build/bfs-units < rebound.jsonl) > rebound-results.jsonl
node units/render.cjs covered-press.bfsu sequence examples/oblique.json rebound-results.jsonl
node tests/render.cjs
```

参数依次为模型、输出目录、可选配置、可选求解结果 JSONL。请使用新目录，已有同名 PNG 会覆盖。静态模式读取源点。序列使用同一模型的完整 points，跳过初始化，整段共用正交相机。可在原物理模型上仅添皮后复用旧轨迹。size 为正方形边长 32 至 2048，right、up 为观察平面方向，color 为皮面 RGB，level 为 0 至 2。默认 beauty 只渲染皮与毛壳外壁，debug 显示刚性与柔性体元及毛壳。使用自研深度光栅化和每像素四次采样。

Catmull-Clark 细分仅在渲染副本上计算，开边和非双邻接边的顶点固定。细分会改变显示轮廓，不保证细分点位于物理平面上。壳沿折线构管，随根点平移，尚无毛发动力学。未支持 UV、指甲专用贴图、投影阴影、透视相机或自动补肉。无皮的骨面在正式视图中不可见。

### V56 多层肉组织延伸

examples/extend_flesh.py 的 plan(model, spec, revision) 生成标准 patch，供 AI 预览和提交。faces 每项指定有序的四点 points 和承载 bone，可提供 secondBone。四点以外伸方向为正向法线。每层 sections 给出相对于初始截面的 offset（毫米）和可选正比例 scale。新点为 center + (源点 − center) × scale + offset。共享点通过原 ID 复用，第二层起通过 under 连接前一层。density 和可选 material 赋给新体元。

extend 顺序执行多个规格，每轮用独立的引擎会话编译补丁。底面变为内部面时原皮面随补丁移除，skinPlan 为所有未覆盖的肉外面生成皮面。输出文件必须不存在。几何校验不能替代自交检查，输入截面应由建模者或 AI 明确选取。截面可跨骨间空隙，不能把相近但不同 ID 的点视为焊接。改变肉组织后必须重新求解动作。

以下命令从 V55 已补皮的手部重新生成腕部和拇指根部。示例用四组截面规格，未新增腕关节，腕部末端仍是封口。序列由独立静态姿态组成，不能作为连续动力学测试。

```sh
python3 -B examples/cover.py build/bfs-units examples/gusset.bfsu covered55.bfsu
python3 -B examples/extend_flesh.py build/bfs-units covered55.bfsu examples/wrist.json examples/thenar.json examples/thenar_back.json examples/thenar_side.json hand56.bfsu
build/bfs-units < examples/hand56.jsonl > results56.jsonl
node units/render.cjs hand56.bfsu back examples/hand_back.json results56.jsonl
node units/render.cjs hand56.bfsu front examples/hand_front.json results56.jsonl
python3 examples/preview.py Hand56.html 手背=back 掌心=front
```

### V57 整体镜像与成对建模

加载模型后发送 `{"op":"mirrorPlan","axis":"z","planeMM":55,"prefix":"other_"}`。只读计划返回带版本号的 `result.patch`，原样提交即可编译并应用。axis 可选 x、y、z，平面坐标以毫米计。省略 prefix 时原位镜像，指定前缀时保留原件并建立独立 ID 和关节引用。比如 index1 和 other_index1 可以分别控制。移动方向按普通向量反射，关节转轴按轴向量变换，体单元与皮面重排绕序。毛线曲线随模型反射，毛壳保持依附。

```sh
python3 -B examples/mirror.py build/bfs-units hand56.bfsu pair.bfsu --axis z --plane 55 --prefix other_
```

当前处理整个模型，不自动焊接中线或排除重叠。选择平面时需为两侧留足空间。示例逐帧独立求解，不能据此推断连续运动中的接触稳定性。

## V60 刚性骨的冲量响应

只读操作 `rigidImpulse` 接受一个 rigidTet 或 rigidHex 的 ID。用模型初始坐标系指定作用点 pointMM 和冲量 impulseNs。作用点定义冲量作用线，可在体外。引擎从密度、几何求质量、质心与惯量张量，按 Δv = J/m 和 I Δω = (p − c) × J 计算自由刚体的瞬时响应，力臂换算为米。

```json
{"op":"rigidImpulse","id":"cube","pointMM":[100,50,50],"impulseNs":[0,1,0]}
```

结果包含质心 centerMM、质量 massKg、质心速度增量 deltaVelocityMps、角速度增量 deltaOmegaRadS、绕质心的角冲量 angularImpulseNms、从静止起算的动能 kineticFromRestJ。该操作不读写运动状态，不推进时间，不施加关节约束，也不向依附单元传递冲量。

最简验证运行 `build/bfs-units < examples/impulse.jsonl`。边长 100 mm、密度 1000 kg/m³ 的立方体，偏心距 50 mm，沿 +Y 施加 1 N·s，预期质心速度沿 +Y 增加 1 m/s，角速度沿 +Z 增加 30 rad/s，动能 1.25 J。

### 潜在问题（暂未验证）

- 薄长单元的惯量张量可能接近奇异，微小坐标误差可能放大为角速度偏差。
- 大坐标下，模型点的浮点精度可能影响短力臂计算。
- 后续将自由响应接入关节链或肉接触时，直接叠加可能重复计入冲量或破坏约束。运动中的动能变化还需考虑原速度。

## V61 单个刚性骨的自由运动积分

`rigidFlight` 从初始几何和静止状态开始，对指定 rigidTet 或 rigidHex 施加一次偏心冲量，再在均匀重力场中自由运动。每次调用独立计算，不修改模型或运动会话，不处理碰撞、运动副或依附单元。纯自由落体可传零冲量。

```json
{"op":"rigidFlight","id":"cube","pointMM":[100,50,50],"impulseNs":[0,1,0],"dt":0.01,"frames":2,"gravityMps2":[0,0,-10]}
```

dt 为帧间隔（0.000001 至 1 秒），frames 为帧数（1 至 1000），gravityMps2 默认零。冲量与作用点沿用 V60 约定。质心按恒加速度公式计算。转动保持世界角动量固定，按当前朝向和体坐标惯量求角速度，用中点法和轴角旋转更新基向量。子步最长 1/240 秒，旋转增量超过 0.25 弧度时拒绝该步，可缩短帧间隔。

result.frames 从 dt 开始。timeS 为秒，centerMM 和 points 为世界毫米坐标，velocityMps 和 omegaRadS 分别为世界线速度与角速度。axes 依次列出局部 X、Y、Z 轴在世界系中的方向，作为旋转矩阵使用时应按列排列。

最简验证使用 `python3 tests/rigid_flight.py build/bfs-units`。沿用 V60 的立方体，20 毫秒后预期质心为 [50,70,48] mm，绕 Z 轴旋转 0.6 弧度，棱长仍为 100 mm。

### 潜在问题（暂未验证）

- 长时间积分可能累积正交误差，非对称刚体的旋转动能可能漂移。
- 高速自旋时固定子步可能不足，超过增量上限会中止整次请求。
- 多帧同时返回全部连接点会增加内存和传输开销。

## V62 固定支座的运动副冲量约束

`jointImpulse` 对初始静止的单个 rigidTet 或 rigidHex 求瞬时响应。通过 rig 中的 joint 查找运动副，将支座视为固定，忽略其他单元的质量和运动。只读操作，不推进时间。

```json
{"op":"jointImpulse","id":"cube","pointMM":[100,0,0],"impulseNs":[0,1,1]}
```

移动副仅允许沿轴平移，转动副仅允许绕轴旋转，球面副允许绕初始 rotationA、rotationB 两轴的组合旋转。引擎将外冲量投影到允许的运动方向，用质心质量和惯量张量求解速度增量。各量在模型初始坐标系表达。

- joint、pivotMM 给出运动副 ID 与支点位置。
- deltaVelocityMps、deltaOmegaRadS 分别为质心速度和角速度增量，kineticFromRestJ 为冲量后的动能。
- reactionNs 为支座施加给刚体的反冲量。reactionCoupleNms 为折算到支点的附加力偶冲量。刚体对支座的作用取相反数。这些量是冲量，无法单独确定峰值反力。

最简验证执行 `python3 tests/joint_impulse.py build/bfs-units`。质量 1 kg、边长 100 mm 的立方体以角点为支点，绕 Z 轴转动。示例预期角速度 15 rad/s，反冲量为 [-0.75,-0.25,-1] N·s，支点力偶冲量为 [-0.0375,0.0625,0] N·m·s。

### 潜在问题（暂未验证）

- 双轴接近平行时速度解可能对输入误差敏感，病态方程会被拒绝。
- 移动副偏心加载时支点力偶依赖所选参考点，与外部工具对接时需统一参考点。
- 运动中的关节、限位、摩擦及多体传递未纳入。直接把各支座独立结果叠加可能破坏动量平衡。

## V63 固定支座单自由度连续运动

`jointFlight` 以 V62 的约束冲量响应为初值，在均匀重力下推进一个绑定转动副或移动副的刚性体。每次调用从静止开始，支座固定，忽略其他单元。初始冲量只施加一次。球面副暂用 jointImpulse。

```json
{"op":"jointFlight","id":"cube","pointMM":[100,0,0],"impulseNs":[0,1,1],"gravityMps2":[0,0,-10],"dt":0.01,"frames":2}
```

dt 为帧间隔（0.000001 至 1 秒），frames 为 1 至 1000，重力默认零。使用速度 Verlet 法，子步最长 1/240 秒，单步转角超过 0.25 弧度时拒绝。转动副按支点惯量和重力矩积分，移动副沿固定轴积分。根据质心加速度和角动量变化计算支座载荷。

顶层字段沿用 V62，reactionNs 与 reactionCoupleNms 只描述初始冲击。frames 从 dt 开始，各帧返回 timeS、centerMM、pivotMM、points、velocityMps、omegaRadS 和 angleRad 或 travelMM。pivotMM 在移动副上为活动点。reactionN 与 reactionCoupleNm 分别表示支座施加给刚体的瞬时力和关于该帧支点的附加力偶，均用世界坐标表示。

最简验证运行 `python3 tests/joint_flight.py build/bfs-units`。1 kg 立方体绕竖直棱旋转，重力沿负 Z。20 ms 后预期转过 0.3 弧度，支点不动，支座提供向心力和向上 10 N 的支持力。

### 潜在问题（暂未验证）

- 大重力矩和长时间积分可能引入相位误差及能量漂移。
- 移动副未加入行程限位，持续加速可能超出实际导轨。
- 当前模型不计摩擦、碰撞及其他刚体传递的载荷，多体结构中的实际支座反力可能不同。

## V64 双轴球面副连续运动

jointFlight 现支持绑定 ball 的单个刚性体，沿用 V63 的固定支座、初始冲量与可选重力。必须指定 order。AB 表示先施加 A 旋转再施加 B 旋转，BA 相反，与 pose 一致。每个子步按当前姿态重算双轴耦合惯量、陀螺项和移动轴引起的角加速度项，再用半隐式欧拉法推进。子步最长 1/480 秒，每轴单步转角上限 0.25 弧度。

```json
{"op":"jointFlight","id":"cube","pointMM":[100,0,0],"impulseNs":[0,1,1],"order":"AB","dt":0.01,"frames":2}
```

球面副每帧的 angleRad 和 speedRadS 均按 [A,B] 排列，与 order 无关。omegaRadS 是世界角速度向量。reactionCoupleNm 关于固定支点计算，在两个当前允许转轴上的投影应为零。其余输出同 V63。

最简验证运行 `python3 tests/ball_flight.py build/bfs-units`。角点固定的 1 kg 立方体同时绕两轴运动，检查双轴转向、固定支点、棱向量和约束力偶投影。

### 潜在问题（暂未验证）

- BA 顺序和非正交轴的组合可能影响调用方对局部轴方向的解释。
- 接近平行的轴可能放大速度误差，惯量矩阵病态时请求会中止。
- 高速自旋、长时间积分或大重力下可能产生能量漂移。尚未验证多体耦合与碰撞。

## V65 柔性四面体的弹性响应

softTet 的 material 可成对增加 youngPa（杨氏模量，1e-6 至 1e12 Pa）与 poisson（泊松比，-0.999 至 0.4999）。原有 frequencyHz、dampingRatio 仍需提供。只读操作 elasticResponse 使用这对新参数计算各向同性可压缩 Neo-Hookean 弹性响应。当前不改变 deform 或 step 的积分行为，不包含阻尼、主动收缩或接触力。

```json
{"op":"elasticResponse","id":"pad","points":{"a":[0,0,0],"b":[11,0,0],"c":[0,10,0],"d":[0,0,10]}}
```

points 按 ID 提供四个节点的当前绝对坐标（毫米），可直接传入求解结果的完整 points。参考构型取自模型。体积比 J 必须为正。返回按行排列的变形梯度 deformationGradient、Green–Lagrange 应变 greenStrain、当前构型柯西应力 cauchyPa，以及 volumeRatio、储能 energyJ 与各节点内力 internalForcesN。包含骨附着点上的内力，尚未传递给骨。

最简验证运行 `python3 tests/elastic.py build/bfs-units`。直角四面体的三条正交边长均为 10 mm，沿 X 拉长 10%，杨氏模量 10 kPa，泊松比为零。预期轴向应变 0.105、应力约 954.55 Pa、拉伸端恢复力约 −0.01591 N，四点内力合计为零。

### 潜在问题（暂未验证）

- 极薄单元或接近压扁时，逆矩阵计算可能放大误差。
- 泊松比接近 0.5 时体积刚度很高，低阶四面体可能出现体积锁定。负泊松比时该能量模型在大压缩下可能失稳。
- 将恢复力接入积分时需避免与现有形状或体积约束重复计力，并考虑时间步稳定性。

## V66 单个柔性四面体的加载与回弹

`elasticFlight` 从参考形状、零初速开始，复用 V65 的弹性内力。仅处理直接依附骨的单个 softTet。与 bone 或 secondBone 共享的节点固定，四个节点各分配单元质量的四分之一。其余节点按外力、内力和相对固定参考系的速度阻尼运动。该接口独立计算，不写入 step 会话，不执行碰撞处理或多单元装配。

```json
{"op":"elasticFlight","id":"pad","dt":0.001,"frames":100,"loadFrames":5,"forcesN":{"b":[0.005,0,0]}}
```

dt 为帧间隔（0.000001 至 0.1 秒），frames 为 1 至 1000。前 loadFrames 帧对指定自由节点施加恒定世界坐标力（牛顿），之后撤力。loadFrames 可从 0 到 frames。按参考构型最小高度和纵波速度估算子步，单次最多 200000 子步。先更新速度再更新位置，阻尼系数为 4π × frequencyHz × dampingRatio（每秒），速度阻尼隐式处理。

结果含 substepsPerFrame 和 frames。每帧含 timeS、loaded、points（毫米）、velocityMps、volumeRatio、energyJ（弹性储能）、kineticJ。reactionN 为固定骨施加给肉节点的反力，未反向驱动骨。

最简验证运行 `python3 tests/elastic_flight.py build/bfs-units`。对 V65 四面体的 b 点施加 5 mN 拉力 5 ms，随后自由回弹 95 ms。检查附着点、拉伸与反力方向、卸载后速度反向及末帧偏移。

### 潜在问题（暂未验证）

- 参考构型估算的子步可能无法覆盖强压缩时增大的切线刚度。单元翻转或塌陷会中止计算。
- 集中质量与速度阻尼会影响振动频率和衰减速度，尚未标定真实组织参数。
- 固定骨假设限制了反力反馈。后续装配相邻单元时需要统一共享节点的质量和合力。

## V67 八节点柔性六面体

softHex 现可使用 V65 的 youngPa、poisson 与 V66 的加载参数。elasticResponse 接收全部八点的当前绝对坐标。elasticFlight 仅支持直接附着的单元，骨共享节点保持固定。两项操作独立于原有 step 会话。

六面体使用三线性形函数和 2×2×2 高斯积分。每个积分点独立计算变形梯度和 Neo-Hookean 应力，用第一类 Piola 应力和参考形函数梯度累加节点内力。质量按参考体积积分分配给节点。四面体共用该材料计算，使用一个常梯度积分点。

volumeRatio 为总体积比，energyJ 为积分总能量。deformationGradient 和 greenStrain 按参考体积平均，cauchyPa 按当前体积平均。体积平均值不能代表局部峰值。积分点处出现非正雅可比行列式时终止计算。

最简验证运行 `python3 tests/hex_elastic.py build/bfs-units`。同一边长 10 mm 的立方体底面与刚性骨共用四点。静态指定轴向伸长 10%，检查应力与顶面内力。动态从静止开始，顶面四点各施加 5 mN 拉力，5 ms 后撤力，观察至 100 ms。

### 潜在问题（暂未验证）

- 八个积分点可能漏掉靠近角点的局部翻转。
- 接近不可压缩时全积分可能导致体积锁定。扭曲单元的质量分配和稳定步长需要后续评估。
- 多单元共享点尚未装配，不能把单元独立模拟结果直接拼成连续肉层。

## V68 多肉单元联合积分

elasticFlight 可用非空、无重复的 ids 数组代替单个 id。每个 softTet 或 softHex 需要 V65 材料参数。使用 under 时需同时选入完整支撑链。仅所选单元参与装配。单个 id 的输入和返回格式保持不变。

```json
{"op":"elasticFlight","ids":["pad","top"],"dt":0.001,"frames":10,"loadFrames":5,"forcesN":{"m":[0,0,0.005],"n":[0,0,0.005],"o":[0,0,0.005],"p":[0,0,0.005]}}
```

相同点 ID 共用位置和速度，坐标重合的不同 ID 不合并。各单元贡献集中质量和质量加权阻尼，按最严格的子步要求同步计算内力。每个节点只施加一次外力并更新一次。任一入选单元与其骨共享的点保持固定。顶层 nodeMassKg 给出装配后节点质量，每帧 volumeRatios 按单元 ID 返回体积比，energyJ 和 kineticJ 为整体值，reactionN 为固定骨对肉的节点反力。

最简验证运行 `python3 tests/assembly.py build/bfs-units`。两个边长 10 mm 的柔性立方体共用中间四点，底面固定。只拉顶面，检查总质量、共享节点质量、下层伸长和底面反力。

### 潜在问题（暂未验证）

- 四面体和六面体混合装配时，不匹配的面拓扑可能留下未约束的节点。
- 高刚度差及多单元集中连接可能需要更小的联合积分步长。
- 未处理非共享面的碰撞、自接触或对骨的反向驱动。未选入的邻接单元不会贡献质量和内力。

## V69 非共享节点的肉体接触

在 elasticFlight 的 ids 模式下增加可选正数 contactNPerMM（牛顿/毫米），至少选入两个单元。省略时保持 V68 行为。选入的单元中，任意共享节点 ID 的一对跳过接触；其余单元对在每个子步按当前节点凸包检测。仅处理肉与肉，皮不承担碰撞或质量。

```json
{"op":"elasticFlight","ids":["pad","top"],"dt":0.001,"frames":10,"loadFrames":5,"contactNPerMM":2,"forcesN":{"e":[0,0,0.005],"f":[0,0,0.005],"g":[0,0,0.005],"h":[0,0,0.005]}}
```

接触采用无摩擦法向罚力，大小为刚度乘凸包重叠深度。两侧分别将相反的合力均分到各自沿法向最突出的节点。步长估算同时考虑节点质量、刚度和潜在邻居数。该近似允许有限重叠，不保证零穿透。

每帧 contacts 为帧末接触列表，记录单元 a、b、深度 depthMM 和作用在各单元的合力 forceOnAN、forceOnBN。peakDepthMM 是该帧时间区间各子步的最大深度，可捕捉帧末已分离的短暂接触。contactEnergyJ 是帧末罚弹簧储能，独立于材料储能 energyJ。

最简验证运行 `python3 tests/elastic_contact.py build/bfs-units`。两块 10 mm 柔性立方体各自附着在外侧固定骨，初始间隙 0.05 mm。只将下层自由面向上拉，检查接触方向、上下合力、上层压缩及顶部支座反力。

### 潜在问题（暂未验证）

- 高速薄体可能在子步间穿过。刚度过低会增加重叠，过高会提高计算成本并可能产生振荡。
- 扭曲六面体的凹陷可能被凸包覆盖；接触节点切换可能引起抖动。偏心接触时两侧合力作用线可能不重合，导致额外力矩。
- 共享节点对跳过接触可能漏掉折叠自碰撞。逐对检测成本随单元数量呈平方增长。

## V70 肉单元滑动摩擦

在 V69 的 elasticFlight 联合接触请求中加入可选的非负无量纲系数 frictionMu。需同时设置 contactNPerMM。省略 frictionMu 或设为零时仅施加法向力。系数对本次请求中的所有接触对生效。

```json
{"op":"elasticFlight","ids":["pad","top"],"dt":0.001,"frames":10,"loadFrames":5,"forcesN":{"e":[0.002,0,0.005],"f":[0.002,0,0.005],"g":[0.002,0,0.005],"h":[0.002,0,0.005]},"contactNPerMM":2,"frictionMu":0.3}
```

用两侧支撑节点的平均速度求相对切向速度。摩擦力与滑动方向相反，上限为摩擦系数乘法向力。低速时再按单个接触对的有效质量和子步时长限制冲量，避免该对摩擦单独令滑动反向。零滑速时不产生摩擦，当前不求解静摩擦。

每帧 contacts 增加 normal（从 A 指向 B 的分离法向）、slipMps（B 相对 A 的切向速度）、frictionOnBN（B 受到的摩擦力）和 frictionPowerW（瞬时耗散功率）。forceOnAN 与 forceOnBN 包含法向力和摩擦力。功率为帧末采样值，不能直接当作整帧耗散能量。

最简验证运行 `python3 tests/elastic_friction.py build/bfs-units`。仅对下层立方体施加向上和向右的力，检查上层位移、摩擦方向、库仑上限和两侧合力平衡。

### 潜在问题（暂未验证）

- 低速时可能出现微滑或抖动。持续切向载荷下无法保证粘着。
- 多个接触对共享节点时，各对独立限幅可能导致合冲量过大。
- 接触顶点切换可能使切向速度突变。偏心接触的平均速度近似可能引入额外力矩。

## V71 静摩擦与滑动转换

elasticFlight 在 V70 的 contactNPerMM、frictionMu 基础上可选 staticMu，要求静摩擦系数不小于动摩擦系数。省略 staticMu 时沿用 V70 的速度限幅法。

启用后，每个子步先考虑材料内力、已装配的力、外载及阻尼，预测不施加本对摩擦时的切向相对速度。若消除该预测速度所需的力不超过静摩擦上限，就采用该力，否则按动摩擦上限反向施力。卸载时重新计算接触力。该方法不保存永久粘接关系。

contacts 新增 frictionState（stick、slide 或 none）和 trialSlipMps。stick 表示当前支撑节点和法向下预测可以止滑，不保证下一次采样绝对静止。slipMps 为实测相对切向速度。静摩擦模式下 frictionPowerW 是当前速度与预测摩擦力的负点积，可能带符号，不能视为累计耗散。

最简验证运行 `python3 tests/static_friction.py build/bfs-units`。两个独立软块受斜向加载，动摩擦系数 0.3，静摩擦系数 0.65。检查两种状态、力的方向与限幅，以及是否存在非零摩擦力下滑速低于 0.001 mm/s 的粘着帧。此次 11 个帧末接触样本中 7 个判为粘着，4 个判为滑动。粘着帧滑速约 0.0002 至 0.0166 mm/s，未达到绝对静止。

### 潜在问题（暂未验证）

- 法向或支撑节点切换可能使预测止滑与实际滑速存在偏差，长时间承载可能出现累积漂移。
- 多接触对按顺序计算，后续接触力可能影响先前的止滑结果。
- 静动摩擦系数差异较大时，临界载荷附近可能反复切换。
