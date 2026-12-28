import math,json,sys,subprocess,tempfile
from pathlib import Path

def close(a,b):
    return max(abs(x-y) for x,y in zip(a,b))<1e-5

with tempfile.TemporaryDirectory() as d:
    p=subprocess.Popen([sys.argv[1]],cwd=d,text=True,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    def call(op,ok=True,**args):
        call.i+=1
        print(json.dumps(dict(apiVersion=1,requestId=f't{call.i}',op=op,**args)),file=p.stdin,flush=True)
        r=json.loads(p.stdout.readline())
        assert r['ok']==ok,r
        return r.get('result',r.get('error'))
    call.i=0
    initial=call('skeleton.create')
    assert len(initial['joints'])==21
    call('export',file='initial.obj')
    call('pose.set',expectedRevision=1,rotations={'upperArm_L':[15,35,70],'forearm_L':[0,0,0.6,0.8]},offset=[1,2,3])
    call('export',file='new.obj')
    def faces(name):return [line for line in (Path(d)/name).read_text().splitlines() if line.startswith('f ')]
    assert faces('initial.obj')==faces('new.obj')
    m=call('pose.matrix')['bones']
    model=call('inspect')['model']
    byid={r['id']:r['world'] for r in m}
    joints={j['id']:j for j in call('pose.get')['bones']}
    for bone,row in zip(model['bones'],m):
        assert bone['id']==row['id']
        w=row['world'];l=row['local'];j=joints[row['id']]
        assert close([r[3] for r in w[:3]],j['start'])
        assert close([r[3]+r[0]*bone['length'] for r in w[:3]],j['end'])
        if bone['parent']:
            parent=byid[bone['parent']]
            for i in range(4):
                assert close([sum(parent[i][k]*l[k][z] for k in range(4)) for z in range(4)],w[i])
        for i in range(3):
            for k in range(3):
                assert abs(sum(w[i][a]*w[k][a] for a in range(3))-(i==k))<1e-5
    assert call('diagnose')['maxLengthError']<1e-5
    assert call('pose.set',False,expectedRevision=2,rotations={'hand_L':[0,0,0,0]})['code']=='QUATERNION'
    call('pose.set',False,expectedRevision=2,rotations={'head':[0,0,20],'bad':[0,0,90]})
    call('probe.read',False,probes=[dict(type='end',bone='bad')])
    assert call('pose.matrix')['bones']==m
    distance=call('probe.read',probes=[dict(type='distance',bone='hand_L',other='head')])['samples'][0]['value']
    assert abs(distance-math.dist(joints['hand_L']['end'],joints['head']['end']))<1e-5
    call('save',file='posed.bfs4')
    assert call('pose.reset',expectedRevision=2)==initial
    call('load',file='posed.bfs4')
    assert call('pose.matrix')['bones']==m
    call('pose.set',expectedRevision=4,rotations={'forearm_L':[0,0,180]})
    assert call('diagnose')['invalidCells']>0
    report=call("diagnose")
    assert sum(t["invalidCells"] for t in report["tissue"])==report["invalidCells"]
    call("pose.reset",expectedRevision=5)
    flex=call("pose.set",expectedRevision=6,rotations={"forearm_L":[0,0,80],"shin_R":[0,0,80],"forearm_R":[90,0,0]})
    assert flex["invalidCells"]==0
    active={t["bone"]:t for t in flex["tissue"] if t["activation"]}
    assert set(active)=={"upperArm_L","thigh_R"}
    for t in active.values():
        assert t["centerScale"]>1.08 and abs(t["volumeRatio"]-1)<1e-5
        assert t["minCellRatio"]>0
    shaped=call('skeleton.create',shape=dict(shoulders=120,waist=80,hips=120,arms=110,legs=90))
    assert shaped['invalidCells']==0
    ends={j['id']:j['end'] for j in shaped['joints']}
    for bone in ('clavicle','upperArm','forearm','hip','thigh','shin'):
        x,y,z=ends[bone+'_L']
        assert close([-x,y,z],ends[bone+'_R'])
    assert abs(ends['clavicle_L'][0]-1.9)<1e-5
    saved=call('inspect')['model']
    flesh={f['bone']:f for f in saved['flesh']}
    assert flesh['spine']['contour'][4]==[82,78]
    call('save',file='shape.bfs4')
    for shape in (None,{'legs':79},{'chest':121},{'waist':80.5},{'bad':100}):
        call('skeleton.create',False,shape=shape)
    call('apply',False,expectedRevision=8,changes=[dict(id=flesh['chest']['id'],set={'contour':[[100,100]]})])
    assert call('inspect')['model']==saved
    call('skeleton.create')
    call('load',file='shape.bfs4')
    assert call('inspect')['model']==saved
    p.stdin.close()
    assert p.wait()==0
