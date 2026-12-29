import itertools
import json
from collections import Counter
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, grow, press, export = map(json.loads, demo.read_text().splitlines())


def run(*requests):
    payload = ''.join(json.dumps(r)+'\n' for r in requests)
    lines = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                    input=payload, text=True).splitlines()
    assert len(lines) == len(requests)
    return list(map(json.loads, lines))


invalid = [dict(grow, fiber=dict(axis=[0,0,0], strength=1)),
           dict(grow, fiber=dict(axis=[1,0,0], strength=2)),
           dict(grow, fill="unknown")]
rows = run(load,*invalid,grow,dict(op="deform",controls={}),press,export)
assert all(not r['ok'] and r['revision']==1 for r in rows[1:4])
built,rest,hit,saved = [r['result'] for r in rows[4:]]
assert max(map(abs,rest['fiberStrain'].values())) < 1e-5
assert built['generated']['newPoints']==10
cells = [saved['model']['units'][k] for k in built['generated']['units']]
assert len(cells)==24
faces=Counter(tuple(sorted(f)) for c in cells
              for f in itertools.combinations(c['points'],3))
# 4 base + 4 top + 4 sides x 2 layers x 2 triangles.
assert Counter(faces.values())=={1:24,2:36}
assert hit['converged'] and len(hit['poolRelativeError'])==8
assert max(hit['poolRelativeError'].values()) < 1e-4
assert all(v['volumeMM3']>0 for v in hit['flesh'].values())
assert run(dict(op='create',revision=0,model=saved['model']),press)[1]['result']==hit
def compare(axis,strength):
    r=run(load,dict(grow,fiber=dict(axis=axis,strength=strength)),press)[2]['result']
    assert r['converged']
    return r
passive=compare([1,0,0],0)
assert max(map(abs,hit['fiberStrain'].values()))<max(map(abs,passive['fiberStrain'].values()))
assert hit['points']!=compare([0,1,0],.9)['points']
assert hit['points']==compare([-1,0,0],.9)['points']
