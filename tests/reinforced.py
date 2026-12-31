"""Isolate one distal side pad. Replay identical recorded V39 drives."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

binary = Path(sys.argv[1]).resolve()
root = Path(__file__).resolve().parent
angles = json.loads((root/'index_motion.json').read_text())
assert len(angles)==31
pad = 'indexFlankHigh3'

def replay(name):
    model = json.loads((root.parent/'examples'/(name+'.bfsu')).read_text())
    model['rig'] = {k:v for k,v in model['rig'].items() if k.startswith('index')}
    model['units'] = {k:v for k,v in model['units'].items()
                      if k in ('index1','index2','index3',pad) or k.startswith('indexBone')}
    keys = {p for cell in model['units'].values() for p in cell['points']}
    model['points'] = {k:v for k,v in model['points'].items() if k in keys}
    commands = [dict(op='load',file='probe.bfsu',revision=0)]
    for sample in angles:
        commands.append(dict(op='step',revision=1,dt=1/60,contactToleranceMM=.00005,
                             controls={k:dict(deg=v) for k,v in sample.items()}))
    with tempfile.TemporaryDirectory() as folder:
        Path(folder,'probe.bfsu').write_text(json.dumps(model))
        raw = subprocess.check_output([binary],cwd=folder,text=True,
                input=''.join(json.dumps(c)+'\n' for c in commands))
    load,*rows = map(json.loads,raw.splitlines())
    assert load['ok'] and len(rows)==len(angles)
    cells = []
    for row in rows:
        assert row['ok'],row
        r = row['result']
        assert r['converged'] and r['peakResidualMM'] <= .00005
        cell = r['flesh'][pad]
        assert abs(cell['relativeError'])<1e-4
        cells.append(cell)
    return cells

old,new = replay('lateral'),replay('reinforced')
assert max(v['edgeStrain']['max'] for v in old)>1
for cell in new:
    assert cell['strainExcess']<=.0001 and cell['minCornerJacobian']>.35
    assert -.2501<=cell['edgeStrain']['min']<=cell['edgeStrain']['max']<=.2501
