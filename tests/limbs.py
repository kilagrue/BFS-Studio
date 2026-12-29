import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

clip=json.loads(Path(sys.argv[2]).read_text())
with tempfile.TemporaryDirectory() as root:
    p=subprocess.Popen([sys.argv[1]],cwd=root,text=True,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    revision=serial=0
    def call(op,ok=True,**args):
        global revision,serial
        serial+=1
        if op in ('hands.set','feet.plant','motion.create','motion.sample'):
            args.setdefault('expectedRevision',revision)
        print(json.dumps(dict(apiVersion=1,op=op,requestId=f'l{serial}',**args)),file=p.stdin,flush=True)
        reply=json.loads(p.stdout.readline())
        assert reply['ok']==ok,reply
        if not ok:
            assert reply['revision']==revision
            return
        revision=reply['revision']
        return reply['result']
    def lengths(hand):
        return [math.dist(a,b) for finger in hand.values()
                for a,b in zip(finger['joints'],finger['joints'][1:])]
    state=call('skeleton.create',hands={},shape={'footWidth':110})
    initial=state['handRig']
    assert len(lengths(initial['L']))==15
    for name in initial['L']:
        x,y,z=initial['L'][name]['tip']
        assert math.dist([-x,y,z],initial['R'][name]['tip'])<1e-5
    call('hands.set',False,hands={'gripL':101})
    call('hands.set',False,hands={'gripL':50},expectedRevision=0)
    closed=call('hands.set',hands={'gripL':100,'indexL':0})['handRig']
    assert closed['R']==initial['R']
    assert closed['L']['index']==initial['L']['index']
    assert closed['L']['middle']['curl']==100
    assert math.dist(lengths(initial['L']),lengths(closed['L']))<1e-5
    assert call('hands.set',hands={'indexL':None})['handRig']['L']['index']['curl']==100
    assert call('feet.read',floor=0)['feet']['L']['penetration']>0
    call('feet.plant',False,floor=0,expectedRevision=1)
    feet=call('feet.plant',floor=0)['feet']
    assert feet==call('feet.read',floor=0)['feet']
    for foot in feet.values():
        assert foot['contact'] and abs(foot['clearance'])<1e-5
        assert foot['arch'][1]>foot['heel'][1]
    call('save',file='hand.bfs4')
    assert 'hands' not in call('hands.set',hands=None)
    assert call('load',file='hand.bfs4')['hands']=={'gripL':100}
    call('motion.create',False,clip=dict(clip,hands={'bad':0}))
    call('motion.create',clip=clip)
    baked=call('motion.bake')
    assert baked['seam']['maxHandDelta']==0
    for i in (46,0,25,46):
        frame=baked['frames'][i]
        state=call('motion.sample',time=frame['time'])
        assert state['hands']==frame['hands']
        assert math.dist(lengths(state['handRig']['L']),lengths(initial['L']))<1e-5
    assert call('render',file='hand.png',surface='bound')['detailTriangles']==2240
    p.stdin.close()
    assert p.wait()==0
