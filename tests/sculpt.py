"""Sculpt symmetry, clipping, persistence and unchanged joint locations."""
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
    base=call('skeleton.create',shape={})
    def sculpt(name,strokes,ok=True):
        return call('apply',ok,changes=[dict(id=name+'_volume',mirror=True,set=dict(sculpt=strokes))])
    stroke=dict(at=50,width=35,angle=30,arc=65,amount=30)
    for bad in [[],[dict(stroke,at=0)],[dict(stroke,amount=56)],[stroke]*33]:
        sculpt('thigh_L',bad,False)
    def vertices(name):
        call('export',file=name)
        return [tuple(map(float,line.split()[1:]))
                for line in (Path(directory)/name).read_text().splitlines()
                if line.startswith('v ')]
    initial=vertices('initial.obj')
    r=sculpt('thigh_L',[stroke])
    edited=vertices('edited.obj')
    changed=[v for v,u in zip(edited,initial) if math.dist(v,u)>1e-5]
    assert changed
    for x,y,z in changed:
        assert any(math.dist((-x,y,z),v)<3e-5 for v in changed)
    assert r['joints']==base['joints'] and not r['invalidCells']
    t={v['bone']:v for v in r['tissue']}
    left,right=[t['thigh_'+side]['sculpt'] for side in 'LR']
    assert left==right and abs(left['maxScale']-1.30)<1e-5
    def data():
        return {v['bone']:v.get('sculpt') for v in call('inspect')['model']['flesh']}
    assert data()['thigh_R']==[dict(stroke,angle=150)]
    sculpt('spine',[dict(stroke,amount=-20),dict(stroke,angle=90)])
    assert len(data()['spine'])==3
    before=data()
    call('save',file='sculpt.bfs4')
    sculpt('thigh_R',None)
    assert data()['thigh_L'] is None and data()['thigh_R'] is None
    call('load',file='sculpt.bfs4')
    assert data()==before
    call('pose.set',expectedRevision=revision,rotations={'shin_L':[0,0,55]})
    assert data()==before
    r=sculpt('thigh_L',[stroke]*4)
    assert any(t.get('sculpt',{}).get('limited') for t in r['tissue'])
    p.stdin.close()
    assert p.wait()==0
