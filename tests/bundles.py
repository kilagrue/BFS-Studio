"""Cross-joint probes and independent bundle channels."""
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
    def patch(ok=True,**settings):
        return call('apply',ok,changes=[dict(id='upperArm_L_volume',set=settings)])
    def arm(result):
        return next(t for t in result['tissue'] if t['bone']=='upperArm_L')
    a=dict(child='forearm_L',origin=18,insertion=32)
    unit=dict(id='a',gain=30,peak=50,tone=0,direction=0,bias=95,attachment=a)
    pair=[unit,dict(unit,id='b',direction=180)]
    for bad in [[],[unit,unit],[dict(unit,attachment=dict(a,child='head'))],
                [dict(unit,id=f'g{i}') for i in range(9)]]:
        patch(False,bundles=bad)
    patch(False,bundles=pair,muscle=dict(gain=30,peak=50,tone=0))
    neutral=arm(patch(bundles=pair))
    assert all(abs(x['shortening'])<1e-5 for x in neutral['bundles'].values())
    call('save',file='pair.bfs4')
    patch(bundles=None)
    assert 'bundles' not in arm(call('diagnose'))
    assert arm(call('load',file='pair.bfs4'))==neutral
    idle=dict(fps=10,frames=5,loop=False,layers=[],constraints=[])
    call('motion.create',False,clip=dict(idle,muscleTone={'upperArm_L.bad':42}))
    curl=dict(idle,layers=[dict(bone='forearm_L',mode='replace',weight=1,euler=[0,0,90])])
    call('motion.create',clip=curl)
    bent=arm(call('motion.sample',time=0))
    assert bent['bundles']['a']['shortening']>.3
    assert bent['bundles']['b']['shortening']<0
    assert not bent['invalidCells'] and abs(bent['volumeRatio']-1)<1e-5
    call('load',file='pair.bfs4')
    key='upperArm_L.a'
    clip=dict(idle,muscleTone={key:100,'upperArm_L.b':0})
    seq=dict(fps=10,segments=[dict(frames=5,clip=idle),dict(frames=5,clip=clip,blend=2)])
    call('motion.create',clip=seq)
    bake=call('motion.bake')
    frames=bake['frames']
    stats=bake['bundleStats'][key]
    assert stats['peakFrame']==5 and stats['maxActivation']==1
    assert stats['fallbackFrames']==stats['scaledFrames']==0
    assert frames[4]['muscleTone']=={key:50,'upperArm_L.b':0}
    for i in (5,0,4,5):
        probes=arm(call('motion.sample',time=i/10))['bundles']
        assert probes['a']['tone']==frames[i]['muscleTone'][key]
        assert probes['b']['activation']<1e-5
    def change(name,**settings):
        return dict(id='upperArm_L_volume',bundle=name,set=settings)
    original=call('inspect')['model']
    for bad in [change('missing',tone=1),change('a',tone=110),change('b',id='z')]:
        call('apply',False,changes=[change('b',tone=33),bad])
        assert call('inspect')['model']==original
    edited=arm(call('apply',changes=[change('a',tone=75,attachment=None)]))
    assert edited['bundles']['a']['tone']==75
    assert 'shortening' not in edited['bundles']['a']
    assert edited['bundles']['b']['tone']==0
    assert 'shortening' in edited['bundles']['b']
    high=[dict(unit,id=f'u{i}',tone=100) for i in range(8)]
    assert arm(patch(bundles=high))['responseScale']<1
    p.stdin.close()
    assert p.wait()==0
