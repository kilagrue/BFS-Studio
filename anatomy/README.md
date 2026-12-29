# BFS 0.29 成人男性骨骼

BodyParts3D, © The Database Center for Life Science licensed under CC Attribution 4.0 International

[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) · [署名要求](https://dbarchive.biosciencedbc.jp/en/bodyparts3d/lic.html) · [原始数据库](https://doi.org/10.18908/lsdba.nbdc00837-000) · [论文](https://doi.org/10.1093/nar/gkn613)

本衍生模型使用[官方数据](https://dbarchive.biosciencedbc.jp/en/bodyparts3d/download.html)的 IS-A 4.0 简化网格（官方标注 polygon reduction rate 99%）。图谱基于成年男性 MRI，含人工补全。保留发布版三角面，选取骨性结构、牙齿和部分软骨，转换坐标、添加材质、估算关节中心并建立刚性父子层级。转发衍生作品请保留署名、许可链接与修改说明。

骨架垂直跨度 1.70675 米。源 OBJ 毫米坐标转换为 GLB 米坐标 (x, z − 最低点, −y − 80) / 1000，正方向依次为人体左、上、前。index.json 记录原始 FJ、FMA、英文名、源文件 SHA-256 和绑定关系。

270 个网格含 205 个骨性结构、28 颗牙、23 个椎间盘、14 个肋软骨。胸骨分段，舌骨保留 FJ3201，去掉重复 FJ2772。未单独表示听小骨和尾骨。网格数不能用作人体骨数。共 362909 顶点和 621562 三角面。

GLB 采用刚性节点，Blender 工程使用骨架父子绑定。97 个控制节点含骨盆、脊柱、头、下颌、四肢及指趾。转轴由模型估算，原始 GLB 中尺桡骨一同运动，CLI 可另外控制桡骨旋前，髌骨跟随大腿，胸廓大幅弯曲可能分离。CLI 可选肘膝单轴近似限位，未模拟碰撞或软组织。供美术参考与动画预演，不适用于临床测量。独立于 BFS4 的肌肉、皮肤和 IK 系统。

## 从项目根目录重建

使用 Python 3、NumPy 及 Blender。普通 CLI 构建直接使用已提交的 GLB，无需联网。

```sh
curl -fLO https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/isa_BP3D_4.0_obj_99.zip
python3 anatomy/build.py isa_BP3D_4.0_obj_99.zip
blender -b -t 3 --factory-startup --python-exit-code 1 --python anatomy/studio.py -- output
```
