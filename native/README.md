# BFS Origin · 人体 02

从 native/blank.json 的空骨、肉、皮列表开始。sculpt.py 读取 BodyParts3D 图谱衍生的关节位置，生成可编辑的 origin.json 和 flex.json。参考人体只观察过既有正面预览。构建脚本不加载导入人体的几何、贴图、权重、绑定或动作文件，也不加载骨骼 GLB。

## 使用

在 BFS Studio 完整工程构建 bfs-origin 后，进入 native 运行以下命令。独立压缩包使用随附的精简 CMake 工程，要求 C++20、Qt 6 Core/Gui、Python 3，生成文件写入 out/Origin。

```sh
cmake -S .. -B ../build -DCMAKE_BUILD_TYPE=Release
cmake --build ../build --target bfs-origin
python3 sculpt.py
../build/bfs-origin ../out/Origin/origin.json ../out/Origin/
mkdir -p ../out/Origin/flex
../build/bfs-origin ../out/Origin/flex.json ../out/Origin/flex/
python3 verify.py
python3 portable.py
python3 test.py ../build/bfs-origin
```

骨是带 parent 和 pivot 的刚体，每个部件在绑定空间生成一次三角网格，再进行刚体变换。pose 提供相对父节点的 XYZ 欧拉角，单位为度，采用 Qt 的 QQuaternion::fromEulerAngles 顺序。不提供姿态时使用绑定姿态。flex 示例左前臂绕 Z 旋转 89 度，头绕 Y 旋转 12 度。130 是刚性部件数量，部分骨合并或简化，非医学模型。

肉的每个体积基元以 bone 标识附着点。a 和 b 是绑定空间的起止位置，radius 是三轴半径，end 为末端比例，blend 决定融合宽度，cut 为减材。单位毫米。引擎在绑定姿态构建隐式体积，提取对偶表面，再根据体积基元的贡献更新肉层节点。皮只引用 body 的表面并提供颜色。flesh.png 是肉体积的调试色。前后视图采用自研 src/render.cpp 计算投影、三角形光栅化、深度和光照，Qt 提供数学、图像缓冲、缩放和 PNG 编码。

## 自动接触

从 native 目录执行以下命令，输出路径需以斜线结尾。可编辑 Contact/pose.json 中的 pose，保持骨骼和肉层定义不变。添加 --probe 可仅输出 contacts.json，无需皮层。静态 GLB 不携带求解器。

```sh
../build/bfs-origin ../out/Origin/Contact/pose.json ../out/Origin/Contact/
python3 portable.py ../out/Origin/Contact
python3 contact_test.py ../build/bfs-origin
```

肉层通过基准表面分区包围盒搜索接触，使用随根骨转动的绑定间距方向进行投影，按 1/(1+stiffness) 分担位移，再沿局部邻域扩散。无需指定身体部位、动作名称、帧号或接触列表。独立检测器统计无共享顶点的三角面横向穿插对数。crossingsBefore 与 crossingsAfter 是接触求解前后计数，剩余采样重叠为零仍可能有穿插。peakMovementMM 是各附着区边界节点相对接触前的最大位移。

当前是单姿态边界近似，不含动态阻尼、体积守恒、骨肉碰撞及摩擦。damping 尚未生效。排除同一骨上的基元及绑定间距小于 18 mm 的近邻。搜索半径 64 mm，切向窗口 6 mm，目标采样间距 3.1 mm。深穿透、扭转和高速动作可能漏检。检查器不覆盖共面、相邻三角形或两帧之间的碰撞。静态表面序号在骨骼及肉定义不变时保持一致。当前使用 Origin 专用格式，未接入 BFS4 编辑器。

## 资料署名

BodyParts3D, © The Database Center for Life Science, licensed under [CC Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/). [数据库](https://doi.org/10.18908/lsdba.nbdc00837-000)。关节为 BFS 图谱估计值，按美术比例重新定位。骨形、体形和三角网格由本工程重新构造。
