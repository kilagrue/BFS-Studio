"""A tensile command drives three passive hinges and releases the stop."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, *frames = map(json.loads, demo.read_text().splitlines())
first = frames[0]
path = first['tendons']['flexor']
invalid = [dict(first, tendons={'bad': dict(path, **patch)}) for patch in (
    dict(stiffnessNPerMM=-1), dict(momentArmsMM={'unknown': 2}),
    dict(momentArmsMM={'MCP': 0}))]
invalid.append(dict(first, contactToleranceMM=-1))
requests = [load, *invalid, *frames]
raw = subprocess.check_output([sys.argv[1]], cwd=demo.parent, text=True,
                              input=''.join(json.dumps(x)+'\n' for x in requests))
loaded, *rows = map(json.loads, raw.splitlines())
assert loaded['ok'] and all(not x['ok'] for x in rows[:len(invalid)])
rows = rows[len(invalid):]
assert len(rows) == len(frames) == 41
for frame, row in zip(frames, rows):
    assert row['ok'] and 'controls' not in frame
    r = row['result']
    assert r['converged'] and r['peakResidualMM'] <= frame['contactToleranceMM']
    assert min(v['minCornerJacobian'] for v in r['flesh'].values()) > .2
    c = r['chain']
    t = c['lastStepTendons']['flexor']
    drive = frame['tendons']['flexor']
    extension = max(0, drive['pullMM'] - t['excursionMM'])
    force = extension * drive['stiffnessNPerMM']
    assert math.isclose(force, t['tensionN'])
    assert math.isclose(t['elasticJ'], .0005 * force * extension)
    for key, arm in drive['momentArmsMM'].items():
        joint = c['joints'][key]
        assert joint['muscleNm'] == 0
        assert math.isclose(joint['tendonNm'], .001 * force * arm)
        assert joint['tendonNm'] == t['torqueNm'][key]

def angles(index):
    controls = rows[index]['result']['chain']['controls']
    return [controls[k]['deg'] for k in ('MCP', 'PIP', 'DIP')]

assert all(a > b for a, b in zip(angles(20), [10, 20, 10]))
assert any(v['bone']=='stop' for v in rows[20]['result']['boneContacts'])
assert not rows[29]['result']['boneContacts']
assert rows[29]['result']['chain']['lastStepTendons']['flexor']['tensionN'] == 0
assert max(angles(29)) > 1 and max(map(abs, angles(-1))) < .1
