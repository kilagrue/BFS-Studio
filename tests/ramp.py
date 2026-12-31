"""Check pull interpolation, resets and legacy drive behavior."""
import json
import math
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]/'examples'
sys.path.insert(0,str(root))
from hand_hold import coupled_command, seed
from ramp_pulls import ramp

a,b = coupled_command(0,0),coupled_command(.2,0)
load = dict(op='load',file='rounded.bfsu',revision=0)
start = dict(op='startPose',revision=1,controls=seed)
commands = list(ramp([load,start,a,b,a,start,b]))
assert commands[-1]==b and commands[2]==a and commands[3]!=b
assert list(ramp(commands))==commands
bad = coupled_command(0,0)
bad['tendons']['axisB']['startPullMM']=-1
def run(items):
    text = ''.join(json.dumps(c)+'\n' for c in items)
    return list(map(json.loads,subprocess.check_output([Path(sys.argv[1]).resolve()],
           cwd=root,input=text,text=True).splitlines()))

rows = run([load,start,bad,*commands[2:5]])
assert not rows[2]['ok']
assert all(r['ok'] for r in rows[3:])
assert 'pullSamplesMM' not in rows[3]['result']['chain']
for cmd,row in zip(commands[3:5],rows[4:]):
    chain = row['result']['chain']
    for key,t in cmd['tendons'].items():
        samples = chain['pullSamplesMM'][key]
        assert len(samples)==chain['jointSteps'] and samples[-1]==t['pullMM']
        for j,v in enumerate(samples,1):
            assert math.isclose(v,t['startPullMM']+(t['pullMM']-t['startPullMM'])*j/len(samples))
        last = chain['lastStepTendons'][key]
        assert math.isclose(last['extensionMM'],max(0,t['pullMM']-last['excursionMM']))
plain = run([load,start,a,b])
assert rows[3]==plain[2]
assert rows[4]['result']['chain']['controls']!=plain[3]['result']['chain']['controls']

from hand_hold import track_hold

# At target compression, preserve total command across a nominal disturbance.
for delta in (-.14,0,.14):
    output = track_hold(.25,.105,True,.8,.8+delta)
    assert math.isclose(.8+delta+output,1.05)
assert track_hold(0,.105,False,1,1)>0
assert track_hold(.94,0,True,1,0)==.95
assert track_hold(-.34,.4,True,0,1)==-.35
assert track_hold(.2,.2,True,1,1)<.2
assert track_hold(.2,0,True,1,1)>.2
