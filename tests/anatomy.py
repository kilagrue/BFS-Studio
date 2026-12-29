import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

with tempfile.TemporaryDirectory() as folder:
    ids = iter(range(100))
    def call(op='inspect', **kwargs):
        request = dict(apiVersion=1, requestId='atlas'+str(next(ids)), op='anatomy.'+op, **kwargs)
        return json.dumps(request)+'\n'

    png = call('render', width=180, height=320, file='arm.png',
               root='upperArm_L', highlight='FJ3262')
    stream = (call()+call(rotations={'forearm_L': [-85, 0, 0]})+
              call(part='FJ3262')+png+call('render', file='arm.png')+call(root='bad')+
              call(rotations={'missing':[0,0,0]})+
              call('render', file='bad.png', root='head', highlight='FJ3262'))
    rows = list(map(json.loads, subprocess.check_output(
        [str(Path(sys.argv[1]).resolve())], input=stream, text=True, cwd=folder
    ).splitlines()))
    assert [r['ok'] for r in rows] == [True]*4+[False]*4
    assert all(r['revision']==0 for r in rows[:4])
    model = rows[0]['result']
    assert len(model['joints']) == 97 and model['structures']==270
    assert model['vertices']==362909 and model['triangles']==621562
    assert abs(model['bounds'][1][1]-1.70675)<1e-5
    assert rows[2]['result']['parts'][0]['name']=='Left humerus'
    assert rows[2]['result']['structures']==1
    def pivots(key):
        return [r['result']['joints'][key]['pivot'] for r in rows[:2]]
    a,b = pivots('forearm_L')
    c,d = pivots('hand_L')
    assert a==b and math.dist(c,d)>.2
    assert abs(math.dist(a,c)-math.dist(b,d))<1e-6
    assert math.dist(*pivots('hand_R'))==0
    assert (Path(folder)/'arm.png').read_bytes().startswith(b'\x89PNG')
    assert not (Path(folder)/'bad.png').exists()

    # Limits must affect forward kinematics before the mesh and probe are sampled.
    invalid = dict(rotations={'forearm_L': [25, 0, 0], 'shin_R': [165, 0, 0]})
    stream = (call(limits='report', **invalid) + call(limits='clamp', **invalid)
              + call('render', limits='strict', file='strict.png', **invalid)
              + call(limits='strict', rotations={'shin_R': [140, 0, 0]})
              + call(limits='clamp', rotations={'shin_L': [0, 1, 0, 0]})
              + call(limits='clamp', rotations={'forearm_R': [1, 0, 0, 0]})
              + call(limits='clamp', rotations={'forearm_R': [-1, 0, 0, 0]})
              + call(root='upperArm_L') + call(limits='bad')
              + call('render', file='frame.png', fixedFrame=1))
    answers = list(map(json.loads, subprocess.check_output(
        [str(Path(sys.argv[1]).resolve())], input=stream, text=True, cwd=folder
    ).splitlines()))
    assert [r['ok'] for r in answers] == [True, True, False] + [True]*5 + [False]*2
    report, fixed, _, valid, singular, pos, neg, arm, *_ = [
        r.get('result') for r in answers]
    assert answers[2]['error']['code']=='HINGE'
    assert not (Path(folder)/'strict.png').exists()
    assert report['hinges']['forearm_L']['violation']
    assert not report['hinges']['forearm_L']['clamped']
    assert fixed['hinges']['forearm_L']['appliedDeg']==0
    assert fixed['hinges']['shin_R']['appliedDeg']==140
    assert fixed['bounds']==valid['bounds']
    assert singular['hinges']['shin_L']['singular']
    assert pos['bounds']==neg['bounds']
    assert pos['hinges']['forearm_R']['appliedDeg']==-150
    assert list(arm['probe']['flexionDeg'])==['elbow_L']
    assert fixed['probe']['flexionDeg']['knee_R']>125
    for key, length in model['probe']['lengthsM'].items():
        assert abs(length-fixed['probe']['lengthsM'][key])<1e-6
    for joint in fixed['joints'].values():
        matrix = joint['worldMatrix']
        assert [row[3] for row in matrix[:3]]==joint['pivot']
        assert matrix[3]==[0,0,0,1]

    pose = dict(rotations={'thigh_L':[-25,0,0], 'thigh_R':[20,0,0]})
    stream = (call(**pose)+call(ground=True, **pose)+call(root='head', ground=True)
              +call('render', file='fixed.png', fixedFrame=True, ground=True,
                    width=128, height=192, **pose))
    raw, grounded, bad, frame = list(map(json.loads, subprocess.check_output(
        [str(Path(sys.argv[1]).resolve())], input=stream, text=True, cwd=folder
    ).splitlines()))
    assert not bad['ok'] and frame['ok']
    g = grounded['result']
    assert g['bounds']==frame['result']['bounds']
    assert min(p['bounds'][0][1] for p in g['parts'])==0
    dy = g['groundOffsetM']
    assert abs(dy)>1e-4 and dy==-raw['result']['bounds'][0][1]
    for key, j in g['joints'].items():
        assert abs(j['pivot'][1]-raw['result']['joints'][key]['pivot'][1]-dy)<1e-6
        assert j['worldMatrix'][1][3]==j['pivot'][1]

    stream = (call(pronation={'L':78,'R':78},limits='strict')
              +call(pronation={'L':101})+call(pronation={'X':10})
              +call(pronation={'L':78},rotations={'forearm_L':[-90,0,0]}))
    turned, over, unknown, bent = list(map(json.loads, subprocess.check_output(
        [str(Path(sys.argv[1]).resolve())], input=stream, text=True, cwd=folder
    ).splitlines()))
    assert not over['ok'] and not unknown['ok']
    assert bent['result']['joints']['hand_R']==model['joints']['hand_R']
    turned=turned['result']
    for side,sign in [('L',1),('R',-1)]:
        hand=turned['joints']['hand_'+side]
        assert sign*hand['worldMatrix'][0][2]<-.9
        thumb=turned['joints']['thumb_proximal_'+side]['pivot']
        little=turned['joints']['little_finger_proximal_'+side]['pivot']
        assert thumb[2]-little[2]>.05
    old={p['id']:p['bounds'] for p in model['parts']}
    new={p['id']:p['bounds'] for p in turned['parts']}
    for radius,ulna in [('FJ3277','FJ3286'),('FJ3349','FJ3391')]:
        assert old[radius]!=new[radius] and old[ulna]==new[ulna]

    def cartilage(name, **opts):
        return call('render', part='FJ3239', width=128, height=128,
                    file=name+'.png', **opts)

    stream = (cartilage('default') + cartilage('ivory', palette='natural')
              + cartilage('blue', palette='diagnostic')
              + cartilage('invalid', palette='other'))
    default, ivory, blue, bad = list(map(json.loads, subprocess.check_output(
        [str(Path(sys.argv[1]).resolve())], input=stream, text=True, cwd=folder
    ).splitlines()))
    assert default['result']['palette']=='natural'
    assert blue['result']['palette']=='diagnostic'
    assert not bad['ok'] and not (Path(folder)/'invalid.png').exists()
    assert (Path(folder)/'default.png').read_bytes()==(Path(folder)/'ivory.png').read_bytes()
    assert (Path(folder)/'default.png').read_bytes()!=(Path(folder)/'blue.png').read_bytes()
