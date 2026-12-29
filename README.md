# BFS 0.30.2
[四系 AI 建模接口 BFS-Units/1](units/README.md)

[BFS-Units 11 肘关节动力学回放](examples/drive.html)（下载后用浏览器打开）

[四系基本单元与开发计划](ROADMAP.md)

[Origin 03 原生人体建模与自动接触](native/README.md)

[Blender 肌肉附着与形变探针](blender/README.md)

[肘膝限位、姿态探针与贴地步态](API.md#图谱动作控制) · [36 帧步态示例](examples/atlas_stride.py)

[人体骨骼图谱、来源和许可](anatomy/README.md) · [GLB 模型](anatomy/skeleton.glb) · [动作示例](examples/elbow.py)

[网格采样、平滑与折角探针](API.md#网格采样与折角探针)
[局部雕刻与镜像](API.md#局部雕刻与镜像)
[多肌束与跨关节驱动](API.md#多肌束与跨关节驱动)
[定向肌肉与卡通渲染](API.md#定向肌肉与卡通渲染)
[局部肌肉与张力曲线](API.md#局部肌肉)
[动作过渡锁脚与滑步诊断](MOTION.md#过渡锁脚)
[动作拼接与多视角透明图集](MOTION.md#动作序列与图集)
[行走、跑步和支撑脚锁定](MOTION.md#步态)
[手势、指尖探针和脚底接触](API.md#手势和脚底接触)
[面部控制与表情曲线](API.md#面部控制与表情曲线)
[参数化头部和表情](API.md#参数化头部)
[保存和打包贴图](API.md#保存和打包贴图)
[PNG 贴图和 UV 导出](API.md#皮肤贴图)
[绑定皮肤与分区颜色](API.md#绑定皮肤)
[连续体表生成与导出](API.md#连续体表)
[参数化人型与椭圆截面](API.md#参数化人型)
[肢体形变与逐骨诊断](API.md#肢体形变)
[动作函数、循环采样与序列帧导出](MOTION.md) · 示例见 examples/wave-motion.json。
[反向运动学、联动与限位](RIG.md) · 示例见 examples/rig.jsonl。
[人型骨架、姿态矩阵与探针](POSE.md) · 示例见 examples/pose.jsonl。
[桌面 JVM 与 C ABI 接入](JNI.md) · 使用 -DBFS_JNI=ON 构建。
[独立渲染界面使用说明](VIEWER.md) · 构建时添加 -DBFS_VIEWER=ON。
默认构建 [AI 建模接口](API.md)。参见 [路线图](ROADMAP.md)。以下为可选桌面编辑器说明，编译时需加 -DBFS_EDITOR=ON。

# BFS Studio 0.8

C++20 / Qt 6 Widgets。原生桌面开发版。使用 Qt 的 CPU 绘图和正交相机。

## 编译
需要 CMake 3.20+、C++20 编译器、Qt 6.4+ 开发包。Debian 可安装 build-essential cmake qt6-base-dev。自定义 Qt 路径通过 CMAKE_PREFIX_PATH 指定。BFS_QT_HEADERS 仅供有匹配 Qt 运行库和独立头文件的 Linux 构建环境使用。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBFS_EDITOR=ON
cmake --build build --config Release -j
ctest --test-dir build -C Release --output-on-failure
./build/studio examples/edited.bfs4
```

## Linux 二进制包
在 Debian 13 x86-64 安装 libqt6widgets6 qt6-qpa-plugins fonts-noto-cjk 后解压，在图形桌面的终端执行
```sh
./studio examples/edited.bfs4
```

## 工作流
新建后选择父骨，添加子骨，设置局部弯曲和偏航。新增分支请先重新选择父骨，再调整角度以免重叠。尺寸和角度编辑会重新生成全部体积。只有末端骨可删除。左键靠近表面节点拖动，右键旋转，滚轮缩放。骨架默认透视叠加。关闭皮肤并开启肉层网格可检查表面三角形。暂停后导出 OBJ 可保留瞬时几何，不含材质或骨架。Ctrl+Z 撤销，Ctrl+S 选择保存位置。

## 数据与范围
src/model 实现工程、四面体生成、固定中心轴、距离及有向体积 XPBD 约束、表皮和 OBJ。src/main 实现视图与编辑事务。每骨 9 个截面，288 个四面体，独立封口时有 216 个皮面，每个连续关节共用 13 个节点并取消 24 个端面三角形。每次计时器回调推进两个 1/120 秒子步，高负载时仿真会放慢。
.bfs 是版本 1 JSON。bones 按父骨在前排列，行字段依次为父索引（根为 -1）、长度和半径（0.1 单位）、弯曲和偏航（度）、刚度、阻尼、颜色。最多 64 骨。保存参数，不保存视角、历史或瞬时模拟。
仅单子骨且截面间距允许时自动接合。分叉、急弯或粗短骨可能独立封口，出现缝隙或穿透。尚无碰撞、反向力矩、外部贴图、GPU 深度缓冲。遮挡按三角形平均深度排序。参数用于交互实验，未经真实材料标定。

## 视口操作
打开 examples/chain.bfs 查看两个连续关节。关闭骨架透视，打开肉层网格观察接缝。examples/branch.bfs 包含分叉，可用来比较独立封口与共用截面。兼容旧版参数文件，重建后的表面拓扑可能改变。

按住 Ctrl 单击骨干选择。按住 Shift 从骨末端拖出子骨，也可打开工具栏的“拖建骨”模式。拖动需超过 12 像素，方向取当前视图平面，长度约束为 1 至 6。端点重叠时可先切换正、顶、侧或立体视图。用撤销取消新增骨。切换角度会重建静止形状，当前不支持连续播放关节运动。

## 0.8 编辑器与 AI 协作

运行 ./studio examples/edited.bfs4。旧 .bfs 和单条 API v1 create 请求也可打开。Ctrl+S 另存为 .bfs4，保留模型和三层对象 ID。新增骨自动分配 ID，删除末端骨会同时删除其肉与皮。工具栏撤销和重做也推进修订号。用 CLI load 加载保存后的文件，按返回的 revision 调用 apply。

- 在左侧对象树选骨，开启骨架透视并退出拖建骨模式。拖红 X、绿 Y 或蓝 Z 的圆点，松开后沿世界轴调整骨端，连带改变骨长和角度。近似垂直屏幕的轴会隐藏，旋转视角即可操作。这是静止形状编辑，物理模拟中骨仍是刚性的。
- 选肉后用右侧 1–5 号截面调整局部粗细，青色轮廓显示当前位置。固定当前截面会将整圈节点锁在骨上，取消勾选可恢复形变。示例下臂第三截面为 130%，已固定。
- 选皮后点击皮肤颜色。三个树节点共用对应骨段的属性面板。仍是一骨一肉一皮，暂不支持任意网格笔刷、独立增删肉皮或多骨权重。
- 新字段需要 0.8 版的渲染器和模型引擎。导出旧版 .bfs 会丢失稳定 ID、局部粗细和固定设置，OBJ 只保留当前几何。BFS4 不保存瞬时形变。
