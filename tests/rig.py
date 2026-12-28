import json, math, subprocess, sys, tempfile

with tempfile.TemporaryDirectory() as root:
    p = subprocess.Popen([sys.argv[1]],cwd=root,stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    def call(op, ok=True, **kwargs):
        call.i+=1
        req=dict(apiVersion=1,requestId=f't{call.i}',op=op,**kwargs)
        if op in ['rig.solve','ik.solve','pose.set']:
            req.setdefault('expectedRevision',call.rev)
        print(json.dumps(req),file=p.stdin,flush=True)
        reply=json.loads(p.stdout.readline())
        assert reply['ok']==ok,reply
        if not ok:
            assert reply['revision']==call.rev
            return reply['error']
        call.rev=reply['revision']
        result=reply['result']
        assert result.get('maxLengthError',0)<1e-5
        return result
    call.i=call.rev=0
    def solve(*rules):
        return call('rig.solve',constraints=rules)['constraints']
    call('skeleton.create')
    pair=['upperArm_L','forearm_L']
    first=call('pose.get',ids=pair)['bones'][0]['start']
    def offset(x,y,z):return [a+b for a,b in zip(first,[x,y,z])]
    def reach(t,chain=pair,**kw):
        return call('ik.solve',chain=chain,target=t,**kw)['constraints'][0]
    for sign in [-1,1]:
        r=reach(offset(4,0,0),pole=offset(1,sign,0))
        assert r['converged'] and r['inReach'] and r['method']=='twoBone'
        elbow=call('pose.get',ids=pair)['bones'][0]['end']
        assert sign*(elbow[1]-first[1])>1
    for t,residual in [(offset(8,0,0),2.8),(first,.4)]:
        r=reach(t)
        assert not r['converged'] and not r['inReach'] and abs(r['residual']-residual)<1e-4
    chain=pair+['hand_L']
    for t in [offset(3,2,1),offset(0,0,0),offset(0,0,5)]:
        r=reach(t,chain,pole=offset(1,-1,0))
        assert r['converged'] and r['method']=='FABRIK',r
    r=reach(offset(10,0,0),chain)
    assert not r['inReach'] and abs(r['residual']-3.5)<1e-4
    call('pose.set',rotations={'upperArm_L':[0,0,60]})
    drive=dict(type='driver',bone='forearm_L',source='upperArm_L',sourceAxis='z',axis='z')
    mirror=dict(type='mirror',source='forearm_L',bone='forearm_R',axis='y')
    reports=solve(dict(drive,ratio=.5),mirror)
    assert abs(reports[0]['outputDeg']-30)<1e-4
    q,r=[j['pose'] for j in call('pose.get',ids=['forearm_L','forearm_R'])['bones']]
    assert abs(q[2]+r[2])<1e-5 and q[2]>0
    curve=dict(drive,curve=[[0,0],[30,10],[90,70]])
    limit=dict(type='limit',bone='forearm_L',axis='z',min=-10,max=25)
    reports=solve(curve,limit)
    assert abs(reports[0]['outputDeg']-40)<1e-4 and reports[1]['limited']
    assert reports[1]['outputDeg']==25
    assert solve(dict(type='aim',bone='head',axis='z',target=[3,4,8]))[0]['converged']
    goal=dict(type='ik',chain=pair,target=offset(2,2,1))
    r=solve(goal,dict(limit,min=0,max=0))[0]
    assert not r['converged']
    end=call('probe.read',probes=[dict(type='end',bone=pair[1])])['samples'][0]['value']
    assert abs(math.dist(end,goal['target'])-r['residual'])<1e-5
    before=call('pose.get')
    for bad in [dict(curve,curve=[[0,0],[0,10]]),dict(limit,min=65),dict(goal,chain=['head','hand_L']),dict(mirror,source='missing')]:
        call('rig.solve',False,constraints=[goal,bad])
    call('ik.solve',False,chain=pair,target=first,expectedRevision=0)
    assert call('pose.get')==before
    call('save',file='result.bfs4')
    call('load',file='result.bfs4')
    assert call('pose.get')==before
    p.stdin.close()
    assert p.wait()==0
