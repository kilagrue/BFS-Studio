# Blender 肌肉附着模块

在 Blender 4.3 的 Python 中导入 muscle.py。骨架采用米制，物体缩放保持 1。为外层网格预建同名的局部隆起形态键，移除该键上旧的动画曲线。

```python
from muscle import attach, probe
unit, anchors = attach(rig, body, "Flexor", ("upper", (0,0,.1)),
                       ("lower", (0,0,1.4)), .04, .3, (.8,.2,.1))
bpy.context.view_layer.update()
print(probe(unit, anchors))
```

以上为测试骨架示例。起止点采用骨架静止空间坐标，绑定后跟随指定骨骼。驱动器按两点距离 L 和静止距离 L0 计算缩短率 1−L/L0。缩短率除以指定行程比例后截断至 0–1，驱动形态键。单元横向半径按 sqrt(L0/L) 缩放，长度不足静止值的四分之一时限制增粗。volumeRatio 测量梭形单元的体积比，不能代表整个人体的体积。attachmentErrorM 是单元端点与指定附着点的最大距离。该方法没有肌腱绕行、材料力学或碰撞求解。

在项目根目录运行独立测试，无需人体资源。

```sh
blender -b --factory-startup --python-exit-code 1 -P blender/test_muscle.py
```
