"""Check the complete fingertip cycle and independent rigid collision probes."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, *frames = map(json.loads, demo.read_text().splitlines())
checks = [dict(op="rigidContacts", controls=f["controls"]) for f in frames]
payload = ''.join(json.dumps(x)+'\n' for x in [load,*frames,*checks])
rows = list(map(json.loads,subprocess.check_output(
    [Path(sys.argv[1]).resolve()], cwd=demo.parent,input=payload,text=True).splitlines()))
assert len(rows)==163 and all(x['ok'] for x in rows)
assert rows[0]['result']['counts']==dict(bone=7,flesh=3,skin=15)
assert all(not x['result']['contacts'] for x in rows[82:])
states = [x['result'] for x in rows[1:82]]
for r in states:
    assert r['converged'] and r['peakResidualMM']<1e-4
    assert max(c['relativeError'] for c in r['flesh'].values()) < 1e-4
    assert len(r['skinAreas'])==15
    assert all(v['areaRatio']>0 for v in r['skinAreas'].values())
    p = r['points']
    assert max(p['pad2'+j][1] for j in '2367') <= 42.0001
    assert abs(math.dist(p['bone02'],p['bone12'])-25)<1e-4
hold=states[40]
assert any(c['bone']=='block' and c['flesh']=='pad2' for c in hold['boneContacts'])
def ratio(r):
    return r['skinAreas']['skin2_3']['areaRatio']
assert abs(states[0]['skinAreas']['skin2_3']['areaMM2']-144)<1e-5
assert ratio(hold)<.99 and abs(ratio(states[-1])-1)<.01
assert not states[-1]['boneContacts']
