import json, math, subprocess, sys, tempfile
from pathlib import Path

with tempfile.TemporaryDirectory() as root:
    p=subprocess.Popen([sys.argv[1]],cwd=root,stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    def call(op,ok=True,**args):
        call.n+=1
        if op in ('motion.create','motion.sample','pose.reset'):
            args.setdefault('expectedRevision',call.rev)
        print(json.dumps(dict(op=op,apiVersion=1,requestId=f'm{call.n}',**args)),file=p.stdin,flush=True)
        r=json.loads(p.stdout.readline())
        assert r['ok']==ok,r
        if not ok:
            assert call.rev==r['revision']
            return r['error']
        call.rev=r['revision']
        return r['result']
    call.n=call.rev=0
    call('skeleton.create')
    clip=json.loads(Path(sys.argv[2]).read_text())
    call('motion.create',clip=clip)
    r=call.rev
    result=call('motion.bake')
    assert call.rev==r and len(result['frames'])==48
    assert result['failedGoals']==0 and result['maxIKResidual']<.001
    assert result['seam']['maxRotationDeg']<.001
    def sample(t):
        state=call('motion.sample',time=t)
        assert state['invalidCells']==0 and state['maxLengthError']<.00001
        return call('pose.get')
    first=sample(0)
    for frame in reversed(result['frames']):
        pose=sample(frame['time'])
        assert [j['pose'] for j in pose['bones']]==frame['rotations']
    assert first==sample(2)
    call('motion.sample',False,time=.1,expectedRevision=1)
    call('motion.create',False,clip=dict(clip,layers=[{}]))
    assert first==sample(0)
    call('pose.reset')
    call('motion.bake',False)
    keys=[[0,[0,0,0,1]],[1,[0,0,1,0]]]
    layers=[dict(bone='pelvis',mode='replace',weight=.5,keys=keys),
            dict(bone='pelvis',mode='add',weight=1,offset=[{'bezier':[0,0,1,1]},0,0])]
    simple=dict(frames=3,fps=2,loop=False,layers=layers,constraints=[])
    call('motion.create',clip=simple)
    mid=sample(.5)
    q=next(b['pose'] for b in mid['bones'] if b['id']=='pelvis')
    assert abs(q[2]-math.sin(math.pi/8))<1e-5 and mid['offset']==[.5,0,0]
    assert sample(1)==sample(10)
    call('motion.create',clip=dict(simple,loop=True))
    assert call('motion.bake')['seam']['rootDistance']==1
    call('render',False,file='bad.png',options=dict(view='perspective',orthoHeight=20))
    call("pose.reset")
    call("motion.create",clip=dict(simple,layers=[dict(layers[0],bone="head",weight=1)]))
    assert call("motion.sample",time=.5)["invalidCells"]>0
    p.stdin.close()
    assert p.wait()==0
