"""Check cap seams, whole-hand poses and a dynamic compression cycle."""
import json
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]/'examples'
binary = Path(sys.argv[1]).resolve()
model = json.loads((root/'rounded.bfsu').read_text())
units = model['units']
for digit in ('index','middle','ring','little','thumb'):
    bone = units[digit+'Bone3']['points']
    lower = [bone[i] for i in (1,2,6,5)]
    for level in range(3):
        name = digit+'Cap'+str(level)
        cell = units[name]
        assert cell['points'][:4]==lower
        if level:
            assert cell['under']==digit+'Cap'+str(level-1)
        lower = cell['points'][4:]
        skins = [u['points'] for u in units.values() if u.get('flesh')==name]
        assert len(skins)==4+(level==2)
        assert all(set(s)!=set(cell['points'][:4]) for s in skins)
        assert sum(set(s)==set(lower) for s in skins)==(level==2)

def simulate(stem):
    commands = (root/(stem+'.jsonl')).read_bytes()
    raw = subprocess.check_output([binary],cwd=root,input=commands)
    initial,*rows = map(json.loads,raw.splitlines())
    assert initial['ok'] and len(rows)==31
    for row in rows:
        assert row['ok'],row
        r = row['result']
        assert r['converged'] and r.get('peakResidualMM',r['penetrationMM'])<=.00005
        for k,c in r['flesh'].items():
            if 'Cap' in k:
                assert c['minCornerJacobian']>.2 and abs(c['relativeError'])<1e-4
                assert c['strainExcess']<1e-4
    return [v['result'] for v in rows]

for r in simulate('rounded_poses'):
    assert not any('Cap' in c['a']+c['b'] for c in r['fleshContacts'])
    assert not any('Cap' in c['flesh'] and c['depthMM']>.00005 for c in r['boneContacts'])
frames = simulate('cap_press')
assert {(c['bone'],c['flesh']) for r in frames for c in r['boneContacts']}=={('plate','indexCap2')}
tip = [max(v[0] for k,v in r['points'].items() if 'Cap' in k) for r in frames]
assert frames[9]['boneContactSteps'] and not frames[-1]['boneContactSteps']
assert abs(tip[0]-min(tip)-.4)<.001 and abs(tip[0]-tip[-1])<.001
