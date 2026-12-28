"""Verify UV stability, texture validation and the zero-opacity fallback."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

examples = Path(sys.argv[2]).resolve()
with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    subprocess.run([sys.executable, examples/'pattern.py'], cwd=root, check=True)
    requests = [json.loads(row) for row in (examples/'texture.jsonl').read_text().splitlines()]
    render, export = requests[1:]
    requests += [
        dict(render, requestId='zero', file='zero.png',
             textures={'chest':dict(file='pattern.png',opacity=0)}),
        {k:v for k,v in dict(render,requestId='plain',file='plain.png').items() if k!='textures'},
        dict(apiVersion=1, requestId='move', op='pose.set', expectedRevision=1,
             rotations={'forearm_L':[0,0,75]}),
        dict(export, requestId='posed', file='posed.obj')
    ]
    for bone, file, opacity in [('chest','missing.png',100),('bad','pattern.png',100),
                                ('chest','pattern.png',101),('chest','../bad.png',10)]:
        requests.append(dict(render,requestId='err'+str(len(requests)),file='err.png',
                             textures={bone:dict(file=file,opacity=opacity)}))
    result = subprocess.run([sys.argv[1]],cwd=root,check=True,text=True,capture_output=True,
                            input=''.join(json.dumps(r)+'\n' for r in requests))
    replies = list(map(json.loads,result.stdout.splitlines()))
    assert [r['ok'] for r in replies]==[True]*7+[False]*4, replies
    assert not (root/'err.png').exists()
    assert (root/'patterned.png').read_bytes()!=(root/'plain.png').read_bytes()
    assert (root/'zero.png').read_bytes()==(root/'plain.png').read_bytes()
    uv = faces = 0
    groups = set()
    with (root/'mapped.obj').open() as a, (root/'posed.obj').open() as b:
        for left,right in zip(a,b,strict=True):
            if left.startswith('v '):
                continue
            assert left==right
            if left.startswith('vt '):
                uv+=1
                u,v=map(float,left.split()[1:])
                assert -.5<=u<=1.5 and 0<=v<=1
            elif left.startswith('g '):
                groups.add(left.split()[1])
            elif left.startswith('f '):
                for j,corner in enumerate(left.split()[1:]):
                    assert int(corner.split('/')[1])==3*faces+j+1
                faces+=1
    assert uv==3*faces and faces==replies[2]['result']['triangles']
    assert set(render['textures'])<=groups
