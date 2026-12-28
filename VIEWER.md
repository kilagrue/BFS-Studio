# BFS Render 0.6

Linux x86-64 包在 Debian 13、Qt 6.8.2 上构建。图形桌面运行需 libqt6widgets6、qt6-qpa-plugins 和中文字体（如 fonts-noto-cjk）。解压后在该目录运行

```sh
./bfs-viewer examples/arm.bfs4
```

不带路径时显示内置示例。Ctrl+O 可打开旧版 .bfs、新版 .bfs4 或含单条 API v1 create 请求的 JSON 文件。多行命令请交给 bfs-cli，先用 save 生成 .bfs4。加载失败保留原模型。

- 左键旋转，右键平移，滚轮缩放。正、侧、顶、透视按钮会恢复居中和 100% 缩放。视场角只对透视投影有效。
- 可调整主光强度，选择纯色或透明背景。棋盘格仅在透明预览时显示。
- 宽高各限 32 至 2048 像素。调整时后台预览长边最多 900 像素，极端宽高比可能因取整有细微构图差异。
- Ctrl+S 选择 PNG 输出位置，按指定尺寸渲染。取消导出会放弃这次写入。导出后显示最终图片。相机设置仅在当前会话生效，不会修改工程。
- 包内另含 bfs-cli 和 0.3 编辑器 studio。后者仅打开 .bfs。渲染界面不读取 OBJ。

## 从源码构建
需要 CMake 3.20+、C++20、Qt 6.4+ Core、Gui、Widgets。Python 3 用于接口测试。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBFS_VIEWER=ON -DBFS_EDITOR=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/bfs-viewer examples/arm.bfs4
```
