"""Check vertex identity, material persistence and deterministic resampling."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    commands = Path(sys.argv[2]).read_text().splitlines()
    def request(op, **args):
        commands.append(json.dumps(dict(apiVersion=1, requestId='r'+str(len(commands)), op=op, **args)))
    request('pose.reset', expectedRevision=2)
    request('render', surface='bound', file='reset.png', options=json.loads(commands[2])['options'])
    request('apply', expectedRevision=3, changes=[{'id':'head_skin','set':{'color':'#cf3040'}}])
    request('render', surface='bound', file='red.png', options=json.loads(commands[2])['options'])
    request('pose.set', expectedRevision=4, rotations={'forearm_L':[0,0,180]})
    request('export', surface='bound', file='invalid.obj')
    p = subprocess.run([sys.argv[1]], cwd=root, text=True, capture_output=True,
                       input='\n'.join(commands)+'\n', check=True)
    replies = list(map(json.loads, p.stdout.splitlines()))
    assert len(replies)==len(commands)
    for reply in replies[:-1]:
        assert reply['ok'],reply
    assert replies[-1]['error']['code']=='INVALID_CELLS'
    assert not (root/'invalid.obj').exists()
    original=(root/'after.png').read_bytes()
    assert original==(root/'reset.png').read_bytes()
    assert original!=(root/'red.png').read_bytes()
    vertices=moved=0
    with (root/'body.obj').open() as a, (root/'posed.obj').open() as b:
        for left,right in zip(a,b,strict=True):
            if left.startswith('f '):
                assert left==right
            else:
                x,y=left.split(),right.split()
                assert len(x)==7 and x[4:]==y[4:]
                vertices+=1
                moved+=x[1:4]!=y[1:4]
    assert 0<moved<vertices==replies[3]['result']['vertices']
