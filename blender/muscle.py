"""Blender 4.3 muscle spindle between two moving bone-local points (metres)."""
import bpy
from mathutils import Vector


def distance_driver(curve, start, end, expression):
    d = curve.driver
    d.type = 'SCRIPTED'
    var = d.variables.new()
    var.name = 'span'
    var.type = 'LOC_DIFF'
    for target, obj in zip(var.targets, (start, end)):
        target.id = obj
        target.transform_space = 'WORLD_SPACE'
    d.expression = expression


def attach(rig, body, name, origin, insertion, radius, excursion, color):
    """Endpoints are (bone name, armature-space rest point). Rig scale is 1."""
    if radius <= 0 or not 0 < excursion < 1:
        raise ValueError('Invalid radius or fractional excursion')
    rest = (Vector(origin[1]) - Vector(insertion[1])).length
    if rest < 1e-5:
        raise ValueError('Coincident muscle endpoints')
    key = body.data.shape_keys.key_blocks[name]
    anchors = []
    for label, (bone, point) in zip(('origin', 'insertion'), (origin, insertion)):
        b = rig.data.bones[bone]
        obj = bpy.data.objects.new(name + '.' + label, None)
        bpy.context.scene.collection.objects.link(obj)
        obj.parent = rig
        obj.parent_type = 'BONE'
        obj.parent_bone = bone
        obj.location = b.matrix_local.inverted() @ Vector(point) - Vector((0, b.length, 0))
        obj.empty_display_size = .004
        obj.hide_set(True)
        anchors.append(obj)
    # Shift the unit sphere so local Y spans [0, 1] with origin at the tendon.
    bpy.ops.mesh.primitive_uv_sphere_add(segments=24, ring_count=16)
    unit = bpy.context.object
    unit.name = 'Muscle.' + name
    for v in unit.data.vertices:
        v.co.y = (v.co.y + 1) / 2
    for p in unit.data.polygons:
        p.use_smooth = True
    material = bpy.data.materials.new(name)
    material.diffuse_color = (*color, 1)
    unit.data.materials.append(material)
    unit.constraints.new('COPY_LOCATION').target = anchors[0]
    track = unit.constraints.new('DAMPED_TRACK')
    track.target = anchors[1]
    track.track_axis = 'TRACK_Y'
    unit['rest_m'] = rest
    unit['radius_m'] = radius
    # Constant volume under axial scaling. Bound collapse at 25% rest length.
    radial = f'{radius}*sqrt({rest}/max(span,{rest*.25}))'
    for axis, expr in enumerate((radial, 'span', radial)):
        distance_driver(unit.driver_add('scale', axis), *anchors, expr)
    distance_driver(key.driver_add('value'), *anchors,
                    f'min(1,max(0,(1-span/{rest})/{excursion}))')
    return unit, anchors


def probe(unit, anchors):
    start, end = [o.matrix_world.translation for o in anchors]
    length = (end - start).length
    tip = unit.matrix_world @ Vector((0, 1, 0))
    reference = unit['rest_m'] * unit['radius_m'] ** 2
    return dict(lengthM=length, radiusM=unit.scale.x,
                shortening=1-length/unit['rest_m'],
                volumeRatio=abs(unit.matrix_world.to_3x3().determinant())/reference,
                attachmentErrorM=max((tip-end).length,
                                     (unit.matrix_world.translation-start).length))
