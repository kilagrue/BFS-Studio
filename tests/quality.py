"""Mesh density, binding cache and repeatable smoothing."""
from pathlib import Path
import json
import math
import subprocess
import sys
import tempfile

with tempfile.TemporaryDirectory() as directory:
    p = subprocess.Popen([sys.argv[1]],cwd=directory,text=True,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    serial = revision = 0
    def call(op, ok=True, **args):
        global serial,revision
        serial+=1
        if op in ('apply','motion.create','motion.sample'):
            args['expectedRevision']=revision
        print(json.dumps(dict(apiVersion=1,requestId=f's{serial}',op=op,**args)),file=p.stdin,flush=True)
        reply=json.loads(p.stdout.readline())
        assert reply['ok']==ok,reply
        if not ok:
            assert reply['revision']==revision
            return
        revision=reply['revision']
        return reply['result']
    a=call('skeleton.create',shape={})
    assert a['sides']==12
    for invalid in [0,18,24.5,'24',None]:
        call('mesh.set',False,expectedRevision=revision,sides=invalid)
    call('mesh.set',False,expectedRevision=0,sides=24)
    for n in [24,36]:
        b=call('mesh.set',expectedRevision=revision,sides=n)
        assert b['sides']==n and b['tetrahedra']==a['tetrahedra']*n//12
        assert a['joints']==b['joints'] and b['invalidCells']==0
    call('save',file='dense.bfs4')
    call('skeleton.create',sides=24)
    assert call('load',file='dense.bfs4')['sides']==36
    old=revision
    call('skin.inspect',False,smooth=5)
    call('render',False,file='unbound.png',smooth=1)
    opts=dict(width=240,height=320)
    for label,passes in [('original',0),('filtered',3),('reset',0)]:
        call('render',surface='bound',file=label+'.png',smooth=passes,options=opts)
    root=Path(directory)
    assert (root/'original.png').read_bytes()==(root/'reset.png').read_bytes()
    assert (root/'original.png').read_bytes()!=(root/'filtered.png').read_bytes()
    plain=call('skin.inspect')
    smooth=call('skin.inspect',smooth=3)
    assert revision==old and plain['sides']==36 and smooth['smooth']==3
    assert plain['faces']==smooth['faces'] and smooth['measuredEdges']>0
    assert 'chest' in smooth['bones'] and len(smooth['peak']['midpoint'])==3
    for i in (0,2):
        call('export',file=f'body{i}.obj',surface='bound',uv=True,smooth=i)
    moved=0
    with (root/'body0.obj').open() as f,(root/'body2.obj').open() as g:
        for x,y in zip(f,g,strict=True):
            if x.startswith('v '):
                moved+=x!=y
                assert x.split()[4:]==y.split()[4:]
            else:
                assert x==y
    assert moved
    call('motion.create',clip=dict(frames=2,loop=False,fps=24,layers=[],constraints=[]))
    atlas=call('motion.atlas',smooth=2,file='atlas.png',width=120,height=160,
               yaws=[0],columns=2,focus=[0,0,0],orthoHeight=20)
    assert atlas['smooth']==2 and not atlas['emptyCells']
    assert call('motion.sample',time=0)['sides']==36
    # A fixed count of 32 influences folded the thigh on this dense running pose.
    examples=Path(__file__).resolve().parents[1]/'examples'
    call('skeleton.create',sides=36,shape={'footWidth':100})
    call('apply',changes=json.loads((examples/'sculpt.json').read_text()))
    call('motion.create',clip=json.loads((examples/'run.json').read_text()))
    call('motion.sample',time=4/30)
    report=call('skin.inspect',smooth=4)
    assert report['maxDeg']<90 and report['degenerateFaces']==0
    p.stdin.close()
    assert p.wait()==0
