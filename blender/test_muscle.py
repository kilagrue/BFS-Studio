"""Run with blender -b --factory-startup --python-exit-code 1 -P blender/test_muscle.py"""
from pathlib import Path
import sys
import bpy
from mathutils import Vector
sys.path.insert(0, str(Path(__file__).resolve().parent))
from muscle import attach, probe

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.object.armature_add(enter_editmode=True)
rig = bpy.context.object
parent = rig.data.edit_bones[0]
parent.name = 'upper'
child = rig.data.edit_bones.new('lower')
child.head, child.tail = (0, 0, 1), (0, 0, 2)
child.parent = parent
bpy.ops.object.mode_set(mode='OBJECT')
bpy.ops.mesh.primitive_cube_add()
body = bpy.context.object
body.shape_key_add(name='Basis')
key = body.shape_key_add(name='curl')
key.data[0].co.x += .1
unit, anchors = attach(rig, body, 'curl', ('upper', Vector((0,0,.1))),
                       ('lower', Vector((0,0,1.4))), .04, .3, (.8,.2,.1))
for angle in [0, .6, 1.2, 1.8, 0]:
    bone = rig.pose.bones['lower']
    bone.rotation_mode = 'XYZ'
    bone.rotation_euler.x = angle
    rig.location.x += .2
    bpy.context.view_layer.update()
    sample = probe(unit, anchors)
    assert abs(sample['volumeRatio']-1) < 1e-5
    assert sample['attachmentErrorM'] < 1e-5
    assert abs(key.value-min(1,max(0,sample['shortening']/.3))) < 1e-5
    if angle > 1:
        assert key.value > .4 and sample['radiusM'] > .04
    elif not angle:
        assert key.value < 1e-5
print('Muscle attachment, contraction, volume and recovery passed')
