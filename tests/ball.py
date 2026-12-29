"""Analytic mass, parallel-axis and two-axis dynamics checks."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, query, *frames = map(json.loads, demo.read_text().splitlines())


def run(*requests):
    payload = ''.join(json.dumps(r)+'\n' for r in (load,*requests))
    lines = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                    input=payload, text=True).splitlines()
    assert len(lines)==len(requests)+1
    return list(map(json.loads, lines[1:]))


units = run(query)[0]['result']['units']
assert 'massProperties' not in units['socket']
pivot = [[0.]*3 for _ in range(3)]
for key, mass, lengths, center in [('arm',.192,[.16,.03,.04],[80,15,20]),
                                   ('end',.012,[.04,.03,.04],[170,7.5,10])]:
    props = units[key]['massProperties']
    assert props['centerMM']==center
    for i in range(3):
        for j in range(3):
            if i==j:
                value = mass*sum(x*x for k,x in enumerate(lengths) if k!=i)
                value *= 1/12 if key=='arm' else 3/80
                offset=sum(x*x for k,x in enumerate(center) if k!=i)
            else:
                value = 0 if key=='arm' else mass*lengths[i]*lengths[j]/80
                offset=-center[i]*center[j]
            assert abs(props['tensorKgM2'][i][j]-value)<1e-14
            pivot[i][j]+=value+offset*mass*1e-6

pulse=dict(frames[0],dt=1/480,torqueNm=[.4,.2],gravityMps2=[0,0,0],dampingNmsPerRad=0)
bad=[dict(pulse,order='BA'),dict(pulse,torqueNm=[1e6,0]),dict(pulse,gravityMps2=[1])]
rows=run(pulse,*bad,pulse,dict(op='resetMotion',revision=1),pulse)
assert all(not r['ok'] for r in rows[1:4])
assert rows[0]==rows[-1] and rows[4]==run(pulse,pulse)[1]
ball=rows[0]['result']['ball']
assert abs(ball['massKg']-.204)<1e-12
for i in range(3):
    for j in range(3):
        assert abs(ball['pivotTensorKgM2'][i][j]-pivot[i][j])<1e-13
for i,t in enumerate(pulse['torqueNm']):
    assert abs(sum(pivot[2-i][2-j]*w for j,w in enumerate(ball['speedRadS']))*480-t)<1e-7

for order in ('AB','BA'):
    free=dict(pulse,order=order,torqueNm=[0,0])
    seq=run(dict(pulse,order=order),*[free]*480)
    energy=[r['result']['ball']['kineticJ'] for r in seq]
    drift=max(abs(e/energy[0]-1) for e in energy)
    print(order,'relative free motion energy drift',drift)
    assert drift<.002
    assert seq[-1]['result']['ball']['controls']['socket']['order']==order

for idx,r in enumerate(run(*frames),1):
    d=r['result']
    assert d['converged'] and abs(d['timeS']-idx/60)<1e-9
    assert d['points']['a']==[0,0,0] and d['maxErrorMM']<.0002
    assert abs(math.dist(d['points']['tip'],d['points']['a'])-200)<.0002
