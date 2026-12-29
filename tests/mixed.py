"""Compare the mixed solver against the independent ball equations."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()


def run(commands):
    payload = "".join(json.dumps(r)+"\n" for r in commands)
    lines = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                    input=payload,text=True).splitlines()
    assert len(lines)==len(commands)
    return list(map(json.loads,lines))


def as_chain(f):
    def axis(i):
        return dict(minDeg=-180,maxDeg=180,dampingNmsPerRad=f['dampingNmsPerRad'],
                    springNmPerRad=0,loadNm=f['torqueNm'][i])
    socket = dict(order=f['order'],A=axis(0),B=axis(1))
    return dict(op='driveChain',revision=1,dt=f['dt'],inertiaMode='solid',
                gravityMps2=f['gravityMps2'],joints=dict(socket=socket),stiffnessNPerMM={})


load,query,*frames=map(json.loads,demo.with_name('ball.jsonl').read_text().splitlines())
for order in ('AB','BA'):
    a=[dict(f,order=order) for f in frames]
    ref=run([load]+a)[1:]
    mixed=run([load]+[as_chain(f) for f in a])[1:]
    for x,y in zip(ref,mixed):
        b=x['result']['ball']
        c=y['result']['chain']
        for k in ('degA','degB'):
            assert abs(b['controls']['socket'][k]-c['controls']['socket'][k])<.0001
        assert abs(b['kineticJ']-c['kineticJ'])<1e-6

load,*frames=map(json.loads,demo.read_text().splitlines())
rows=run([load]+frames)[1:]
for row in rows:
    r=row['result']
    assert r['converged'] and r['maxErrorMM']<.0002
    c=r['chain']
    M=c['massMatrixKgM2']
    assert set(M)=={'socket.A','socket.B','elbow'}
    assert all(M[i][j]==M[j][i] for i in M for j in M)
    assert c['kineticJ']>=0 and c['controls']['elbow']['deg']>=0
    assert abs(math.dist(r['points']['b'],r['points']['tip'])-150)<.0002
    assert set(c['lastStepForces']['flex']['torqueNm'])=={'elbow'}

# No extra mass from the link anchors or the second ball coordinate.
props=run([load,query])[1]['result']['units']
expected=0
for key in ('arm','end'):
    body=props[key]
    x,y,z=body['massProperties']['centerMM']
    expected+=body['massProperties']['tensorKgM2'][2][2]+body['massKg']*(x*x+y*y)*1e-6
rest=dict(frames[0],gravityMps2=[0,0,0])
r=run([load,rest])[1]['result']
assert abs(r['chain']['massMatrixKgM2']['socket.A']['socket.A']-expected)<1e-8
assert run([load,dict(rest,activation={'flex':1})])[1]['result']['chain']['controls']['elbow']['deg']>0
bad=[]
for change in (dict(order='BA'),dict(A=dict(rest['joints']['socket']['A'],inertiaKgM2=.01))):
    joint=dict(rest['joints']['socket'],**change)
    bad.append(dict(rest,joints=dict(rest['joints'],socket=joint)))
trial=run([load,frames[0],*bad,frames[1]])
assert all(not r['ok'] for r in trial[2:-1])
assert trial[-1]==rows[1]
