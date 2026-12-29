"""Muscle authoring, persistence, strain and independent animation."""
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
    call('skeleton.create')
    def set_muscle(m,ok=True):
        return call('apply',ok,changes=[dict(id='upperArm_L_volume',set=dict(muscle=m))])
    def arm(result):
        return next(t for t in result['tissue'] if t['bone']=='upperArm_L')
    m=dict(gain=30,peak=38,tone=0)
    for bad in [dict(m,gain=36),dict(m,tone=-1),dict(m,peak=37),{},False]:
        set_muscle(bad,False)
    assert arm(set_muscle(m))['activation']==0
    call('save',file='arm.bfs4')
    set_muscle(None)
    assert all('muscle' not in f for f in call('inspect')['model']['flesh'])
    call('load',file='arm.bfs4')
    idle=dict(fps=10,frames=5,loop=False,layers=[],constraints=[])
    call('motion.create',False,clip=dict(idle,muscleTone=dict(head=100)))
    contract=dict(idle,muscleTone=dict(upperArm_L={'bezier':[0,0,100,100]}))
    call('motion.create',clip=contract)
    frames=call('motion.bake')['frames']
    assert [f['muscleTone']['upperArm_L'] for f in frames]==[0,16,50,84,100]
    a=call('motion.sample',time=0)
    b=call('motion.sample',time=.4)
    assert a['joints']==b['joints'] and not b['invalidCells']
    t=arm(b)
    assert t['peakScale']>t['centerScale'] and not t['muscleLimited']
    assert abs(t['volumeRatio']-1)<1e-5 and min(t['stretch'],t['compression'])>.05
    assert arm(call('motion.sample',time=0))==arm(a)
    seq=dict(fps=10,segments=[dict(frames=5,clip=idle),
                              dict(frames=5,blend=2,clip=dict(idle,muscleTone=dict(upperArm_L=100)))])
    call('motion.create',clip=seq)
    assert call('motion.bake')['frames'][4]['muscleTone']['upperArm_L']==50
    p.stdin.close()
    assert p.wait()==0
