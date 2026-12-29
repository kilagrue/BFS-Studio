"""Round-trip material references through an isolated portable model."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

cli, examples = map(Path, sys.argv[1:3])

def session(directory, requests):
    data = ''.join(json.dumps(dict(apiVersion=1,requestId=f'm{i}',**r))+'\n'
                   for i,r in enumerate(requests))
    proc = subprocess.run([cli], cwd=directory, input=data, text=True,
                          capture_output=True, check=True)
    replies = list(map(json.loads,proc.stdout.splitlines()))
    assert len(replies)==len(requests)
    return replies

with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    subprocess.run([sys.executable,examples/'pattern.py'],cwd=root,check=True)
    demo = (examples/'material.jsonl').read_text()
    proc = subprocess.run([cli],cwd=root,input=demo,text=True,capture_output=True,check=True)
    assert all(json.loads(line)['ok'] for line in proc.stdout.splitlines())
    package = root/'portable.zip'
    subprocess.run([sys.executable,examples/'pack_model.py',root/'character.bfs4',package],check=True)
    moved = root/'moved'
    with zipfile.ZipFile(package) as archive:
        assert archive.namelist()==['character.bfs4','pattern.png']
        archive.extractall(moved)
    load = dict(op='load',file='character.bfs4')
    render = dict(op='render',surface='bound',file='same.png')
    def patch(value):
        return dict(op='apply',expectedRevision=2,
                    changes=[dict(id='chest_skin',set=dict(texture=value))])
    replies = session(moved,[load,render,patch({'file':'../bad.png'}),
        patch({'file':'good.png','opacity':101}),
        dict(render,file='override.png',textures={'chest':None}),
        dict(render,file='again.png'),patch(None),dict(render,file='removed.png'),
        dict(op='inspect')])
    assert [r['ok'] for r in replies]==[True,True,False,False,True,True,True,True,True]
    assert replies[-1]['revision']==3
    assert [replies[i]['result']['texturedBones'] for i in (1,4,5,7)]==[3,2,3,2]
    assert (root/'dressed.png').read_bytes()==(moved/'same.png').read_bytes()==(moved/'again.png').read_bytes()
    assert (moved/'override.png').read_bytes()==(moved/'removed.png').read_bytes()!=(moved/'same.png').read_bytes()
    (moved/'pattern.png').rename(moved/'absent.png')
    errors=session(moved,[load,dict(render,file='missing.png')])
    assert errors[0]['ok'] and errors[1]['error']['code']=='TEXTURE'
