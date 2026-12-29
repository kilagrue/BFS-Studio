"""blender -b -t 3 --factory-startup --python anatomy/studio.py -- OUTPUT_DIR"""
import bpy
from mathutils import Vector
import sys,json,math
from pathlib import Path

root=Path(__file__).resolve().parent
out=Path(sys.argv[sys.argv.index('--')+1]).resolve()
out.mkdir(exist_ok=True)
data=json.loads((root/'index.json').read_text())
bpy.ops.wm.read_factory_settings(use_empty=True)
scene=bpy.context.scene
bpy.ops.import_scene.gltf(filepath=str(root/'skeleton.glb'))
joints=data['joints']
obj=bpy.data.objects
geo=[o for o in obj if o.type=='MESH']
assert len(geo)==270
model=bpy.data.collections.new('BodyParts3D 4.0')
scene.collection.children.link(model)
arm=bpy.data.armatures.new('BFS | anatomical controls')
rig=obj.new('BFS | Skeleton',arm)
model.objects.link(rig)
rig.show_in_front=False
arm.display_type='STICK'
bpy.context.view_layer.objects.active=rig
rig.select_set(True)
bpy.ops.object.mode_set(mode='EDIT')
for name,joint in joints.items():
    b=arm.edit_bones.new(name)
    b.head=obj[name].matrix_world.translation
    targets=[obj[k].matrix_world.translation for k,v in joints.items() if v['parent']==name]
    b.tail=targets[0] if len(targets)==1 else b.head+Vector((0,0,.025))
    if joint['parent']:
        b.parent=arm.edit_bones[joint['parent']]
    b.use_deform=False
bpy.ops.object.mode_set(mode='OBJECT')
bpy.context.view_layer.update()
before={}
for o in geo:
    before[o.name]=o.matrix_world.copy()
    key=o.parent.name
    o.parent=rig
    o.parent_type='BONE'
    o.parent_bone=key
    for c in list(o.users_collection):
        c.objects.unlink(o)
    model.objects.link(o)
    for f in o.data.polygons:
        f.use_smooth=True
bpy.context.view_layer.update()
for o in geo:
    o.matrix_world=before[o.name]
for key in joints:
    obj.remove(obj[key],do_unlink=True)
bpy.context.view_layer.update()
assert max((o.matrix_world.translation-before[o.name].translation).length for o in geo)<1e-5
assert max(abs(o.matrix_world[i][j]-before[o.name][i][j]) for o in geo for i in range(3) for j in range(3))<1e-5
rig['credit']=data['asset']['copyright']
bpy.data.texts.new('SOURCE.txt').write(data['asset']['copyright']+'\nhttps://doi.org/10.18908/lsdba.nbdc00837-000\nRigid parenting, estimated pivot centres. Not a clinical rig.')
scene.render.engine='CYCLES'
scene.cycles.samples=16
scene.cycles.max_bounces=3
scene.cycles.use_denoising=False
scene.render.resolution_percentage=100
scene.render.image_settings.file_format='PNG'
scene.render.resolution_x=760
scene.render.resolution_y=1640
scene.world=bpy.data.worlds.new('Midnight')
scene.world.color=(.013,.024,.046)
scene.view_settings.view_transform='AgX'
scene.view_settings.look='AgX - Medium High Contrast'
def point(o,target):
    o.rotation_euler=(Vector(target)-o.location).to_track_quat('-Z','Y').to_euler()
def light(label,loc,watts,color,size):
    d=bpy.data.lights.new(label,'AREA')
    d.energy=watts
    d.color=color
    d.shape='DISK'
    d.size=size
    o=obj.new(label,d)
    scene.collection.objects.link(o)
    o.location=loc
    point(o,(0,0,.95))
    o.hide_set(True)
light('Softbox',(-2,-2.8,3.4),245,(1,.89,.74),2.3)
light('Fill',(2.5,-1.8,1.7),92,(.70,.86,1),2)
light('Rim',(1.3,1.7,2.7),315,(.62,.81,1),1.6)
light('Lower bounce',(-1,-1,.1),32,(1,.9,.78),1.5)
cam=obj.new('Atlas camera',bpy.data.cameras.new('Orthographic'))
scene.collection.objects.link(cam)
scene.camera=cam
cam.data.type='ORTHO'
cam.location=(0,-5,.855)
point(cam,(0,0,.855))
cam.data.ortho_scale=1.84
cam.hide_set(True)
bpy.ops.object.select_all(action='DESELECT')
rig.select_set(True)
for area in bpy.context.screen.areas:
    if area.type=='VIEW_3D':
        view=area.spaces.active.region_3d
        view.view_location=(0,0,.85)
        view.view_distance=2.3
        view.view_rotation=(.707107,.707107,0,0)
        view.view_perspective='ORTHO'
        area.spaces.active.shading.color_type='MATERIAL'
        area.spaces.active.shading.show_cavity=True
        area.spaces.active.overlay.show_floor=False
scene.render.filepath='//front.png'
bpy.ops.wm.save_as_mainfile(filepath=str(out/'Skeleton.blend'),compress=True)
# Linked instances only for the review plate, outside the delivered .blend.
for x,yaw in [(-.69,0),(.69,180)]:
    o=obj.new('Review',None)
    scene.collection.objects.link(o)
    o.instance_type='COLLECTION'
    o.instance_collection=model
    o.location.x=x
    o.rotation_euler.z=math.radians(yaw)
rig.rotation_euler.z=math.radians(0)
# Move the uninstanced model to the side and use the other transforms relative to it.
rig.rotation_euler.z=math.radians(90)
for o in scene.collection.objects:
    if o.instance_type=='COLLECTION':
        o.rotation_euler.z-=math.radians(90)
scene.render.resolution_x=1740
scene.render.resolution_y=1440
cam.data.ortho_scale=2.22
scene.render.filepath=str(out/'Atlas.png')
bpy.ops.render.render(write_still=True)
