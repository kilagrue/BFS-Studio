"""Expression persistence, two independent eyelids, seeking and loop diagnostics."""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

clip = json.loads(Path(sys.argv[2]).read_text())
with tempfile.TemporaryDirectory() as root:
    p = subprocess.Popen([sys.argv[1]],cwd=root,text=True,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    revision = serial = 0
    def call(op, ok=True, **args):
        global revision, serial
        serial += 1
        if op in ('face.set','motion.create','motion.sample'):
            args.setdefault('expectedRevision',revision)
        print(json.dumps(dict(apiVersion=1,requestId=f'e{serial}',op=op,**args)),file=p.stdin,flush=True)
        reply = json.loads(p.stdout.readline())
        assert reply['ok']==ok, reply
        if not ok:
            assert reply['revision']==revision
            return
        revision=reply['revision']
        return reply['result']
    base=dict(hair='#662255',jaw=94)
    call('skeleton.create',shape={},face=base)
    call('face.set',False,face={'blinkL':101})
    call('face.set',False,expectedRevision=0,face={})
    updated=call('face.set',face={'gazeY':10})['face']
    assert updated==dict(base,gazeY=10)
    call('save',file='actor.bfs4')
    assert 'face' not in call('face.set',face=None)
    assert call('load',file='actor.bfs4')['face']==updated
    call('motion.create',clip=clip)
    baked=call('motion.bake')
    assert baked['seam']['maxExpressionDelta']==0
    for i in (15,43,0,29,15):
        frame=baked['frames'][i]
        result=call('motion.sample',time=frame['time'])
        assert result['face']==frame['face'] and result['face']['jaw']==94
        rig=result['faceRig']
        assert math.isclose(math.hypot(*rig['jawRotation']),1,abs_tol=1e-6)
        if i==15:
            assert rig['lidL']==1 and rig['lidR']==0
            assert rig['jawRotation'][0]>0
    for expr in ({},{'bad':0},{'blink':-1},{'open':[[0,1],[0,2]]}):
        call('motion.create',False,clip=dict(clip,expression=expr))
    assert call('motion.sample',time=2.5)['face']==baked['frames'][0]['face']
    call('motion.create',clip=dict(clip,expression={'blinkR':[[0,0],[1,100]]}))
    assert call('motion.bake')['seam']['maxExpressionDelta']==100
    call('face.set',face={'blinkR':100})
    call('motion.bake',False)
    render=dict(surface='bound',options=dict(width=256,height=256,orthoHeight=3.2,focus=[0,7.1,0]))
    call('render',file='a.png',**render)
    call('render',file='b.png',face={'blinkR':0},**render)
    call('render',file='c.png',**render)
    a,b,c=[(Path(root)/(k+'.png')).read_bytes() for k in 'abc']
    assert a==c and a!=b
    p.stdin.close()
    assert p.wait()==0
