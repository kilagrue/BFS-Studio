# BFS Studio 0.2
C++20 / Qt 6 Widgets。原生桌面开发版。使用 Qt 的 CPU 绘图和正交相机。

## 编译
需要 CMake 3.20+、C++20 编译器、Qt 6.4+ 开发包。Debian 可安装 build-essential cmake qt6-base-dev。自定义 Qt 路径通过 CMAKE_PREFIX_PATH 指定。BFS_QT_HEADERS 仅供有匹配 Qt 运行库和独立头文件的 Linux 构建环境使用。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release -j
ctest --test-dir build -C Release --output-on-failure
./build/studio examples/branch.bfs
```

## Linux 二进制包
在 Debian 13 x86-64 安装 libqt6widgets6 qt6-qpa-plugins fonts-noto-cjk 后解压，在图形桌面的终端执行
```sh
./studio examples/branch.bfs
```

## 工作流
新建后选择父骨，添加子骨，设置局部弯曲和偏航。新增分支请先重新选择父骨，再调整角度以免重叠。尺寸和角度编辑会重新生成全部体积。只有末端骨可删除。左键靠近表面节点拖动，右键旋转，滚轮缩放。骨架默认透视叠加。关闭皮肤并开启肉层网格可检查表面三角形。暂停后导出 OBJ 可保留瞬时几何，不含材质或骨架。Ctrl+Z 撤销，Ctrl+S 选择保存位置。

## 数据与范围
src/model 实现工程、四面体生成、固定中心轴、距离及有向体积 XPBD 约束、表皮和 OBJ。src/main 实现视图与编辑事务。每骨 9 个截面，288 个四面体，216 个皮面。每次计时器回调推进两个 1/120 秒子步，高负载时仿真会放慢。
.bfs 是版本 1 JSON。bones 按父骨在前排列，行字段依次为父索引（根为 -1）、长度和半径（0.1 单位）、弯曲和偏航（度）、刚度、阻尼、颜色。最多 64 骨。保存参数，不保存视角、历史或瞬时模拟。
当前各骨有独立封闭肉层，关节处可能有缝隙和相互穿透。尚无跨骨连续组织、碰撞、反向力矩、外部贴图、GPU 深度缓冲。遮挡按三角形平均深度排序。参数用于交互实验，未经真实材料标定。
