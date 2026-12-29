"""Face rendering is a read-only operation on the bound model."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

requests=[json.loads(line) for line in Path(sys.argv[2]).read_text().splitlines()]
front=requests[1]
for index, face in enumerate([None,{'blink':101},{'hair':'bad'},{'unknown':1}]):
    requests.append(dict(front,requestId=f'bad{index}',file='bad.png',face=face))
requests.extend([
    dict(front,requestId='plain',file='plain.png',face={}),
    dict(front,requestId='repeat',file='repeat.png'),
    dict(apiVersion=1,op='export',requestId='obj',surface='bound',
         face=front['face'],uv=True,file='head.obj'),
    dict(apiVersion=1,op='diagnose',requestId='state')])
with tempfile.TemporaryDirectory() as workspace:
    root=Path(workspace)
    proc=subprocess.run([sys.argv[1]],cwd=root,input=''.join(json.dumps(r)+'\n' for r in requests),
                        capture_output=True,text=True,check=True)
    replies=list(map(json.loads,proc.stdout.splitlines()))
    assert [r['ok'] for r in replies]==[True]*4+[False]*4+[True]*4, replies
    assert replies[0]['result']==replies[-1]['result']
    assert all(r['revision']==1 for r in replies)
    assert not (root/'bad.png').exists()
    assert (root/'front.png').read_bytes()==(root/'repeat.png').read_bytes()!=(root/'plain.png').read_bytes()
    info=replies[-2]['result']
    assert info['triangles']==replies[1]['result']['triangles']
    vertices=faces=details=0
    with (root/'head.obj').open() as mesh:
        for line in mesh:
            if line.startswith('v '):
                vertices+=1
            elif line.startswith('f '):
                faces+=1
                if '/' not in line:
                    details+=1
                    assert all(0<int(i)<=vertices for i in line.split()[1:])
    assert vertices==info['vertices'] and faces==info['triangles']
    assert details==info['detailTriangles']>0
