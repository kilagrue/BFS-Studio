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
