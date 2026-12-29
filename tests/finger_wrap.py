"""Shared interfaces, corner orientation and contact recovery."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
model = json.loads(demo.with_suffix('.bfsu').read_text())
units = model['units']
for i in range(2):
    left = units[f'pad{i}']['points']
    right = units[f'pad{i+1}']['points']
    assert [left[k] for k in (1,2,6,5)] == [right[k] for k in (0,3,7,4)]
    assert set(units[f'skin{i}_3']['points']) & set(units[f'skin{i+1}_3']['points']) == {left[2],left[6]}

lines = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=demo.parent,
                                input=demo.read_text(), text=True).splitlines()
rows = list(map(json.loads,lines))
assert len(rows)==82 and all(x['ok'] for x in rows)
assert rows[0]['result']['counts']==dict(bone=7,flesh=3,skin=11)
states = [x['result'] for x in rows[1:]]
for r in states:
    assert r['converged'] and r['peakResidualMM'] < 1e-4
    assert len(r['skinAreas']) == 11
    for name, cell in r['flesh'].items():
        assert cell['relativeError'] < 1e-4
        assert 0 < cell['minCornerJacobian'] <= 1
        assert cell['worstCorner'] in units[name]['points']
    assert all(s['areaRatio']>0 for s in r['skinAreas'].values())
    assert max(r['points'][k][1] for k in units['pad2']['points']) <= 42.0001
assert math.isclose(states[0]['flesh']['pad0']['minCornerJacobian'], 6/math.hypot(6,3),rel_tol=1e-5)
assert any(c['bone']=='block' and c['flesh']=='pad2' for c in states[40]['boneContacts'])
assert states[40]['skinAreas']['skin2_3']['areaRatio'] < .95
assert abs(states[-1]['skinAreas']['skin2_3']['areaRatio']-1)<.01
assert not states[-1]['boneContacts']
