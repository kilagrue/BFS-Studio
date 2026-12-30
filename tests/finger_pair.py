"""Opposing tendon torques and slack during passive flexion."""
import json
import math
from pathlib import Path
import subprocess
import sys

demo = Path(sys.argv[2]).resolve()
load, *frames = map(json.loads, demo.read_text().splitlines())
first = frames[0]
bad = dict(first, tendons={'bad': dict(first['tendons']['extensor'], slackMM=-1)})
raw = subprocess.check_output([sys.argv[1]], cwd=demo.parent, text=True,
                              input=''.join(json.dumps(x)+'\n' for x in [load,bad,*frames]))
loaded, rejected, *rows = map(json.loads, raw.splitlines())
assert loaded['ok'] and not rejected['ok'] and len(rows)==41
overlap = False
for i,(cmd,row) in enumerate(zip(frames,rows),1):
    assert row['ok'] and row['result']['converged']
    c = row['result']['chain']
    t = c['lastStepTendons']
    e = t['extensor']
    expected = max(0, cmd['tendons']['extensor']['pullMM']-4.3-e['excursionMM'])
    assert math.isclose(e['tensionN'], .25*expected)
    if i <= 21 or i >= 35:
        assert not e['tensionN']
    for key,j in c['joints'].items():
        a,b = t['flexor']['torqueNm'][key], e['torqueNm'][key]
        assert a >= 0 >= b
        assert math.isclose(j['tendonNm'], a+b)
        assert math.isclose(j['opposingNm'], min(a,-b))
        overlap |= j['opposingNm'] > 0
assert overlap
assert max(abs(v['deg']) for v in c['controls'].values()) < .1

# Isolate complete cancellation and a net extension command at the lower limit.
def pulse(pull):
    return dict(first, tendons={
        'flexor': dict(first['tendons']['flexor'], pullMM=pull),
        'extensor': dict(first['tendons']['extensor'], slackMM=1, pullMM=3)})
raw = subprocess.check_output([sys.argv[1]], cwd=demo.parent, text=True,
                              input=''.join(json.dumps(x)+'\n' for x in [load,pulse(2),pulse(0)]))
_, balanced, reverse = map(json.loads, raw.splitlines())
for k, arm in first['tendons']['flexor']['momentArmsMM'].items():
    j = balanced['result']['chain']['joints'][k]
    assert abs(j['tendonNm']) < 1e-10
    assert math.isclose(j['opposingNm'], .0005*arm)
    assert reverse['result']['chain']['joints'][k]['tendonNm'] < 0
