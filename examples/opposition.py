"""Upgrade the thumb base on the five-digit hand to a two-axis joint."""
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'hand.bfsu').read_text())
units = model['units']
# Only the ball centre can remain welded to the stationary base.
model['points']['thumbBone13'] = model['points']['thumbBone02']
for name, unit in units.items():
    if name == 'thumbBone1' or name.startswith('thumbPad1'):
        unit['points'] = ['thumbBone13' if k=='thumbBone02' else k for k in unit['points']]
units['thumb1'] = dict(type='ball',points=['thumbBone06'],
                       rotationA=units['thumb1']['rotation'],rotationB=[1,0,0])
(root/'opposition.bfsu').write_text(json.dumps(model,indent=2))
load,*frames = map(json.loads,(root/'hand.jsonl').read_text().splitlines())
with (root/'opposition.jsonl').open('w') as out:
    print(json.dumps(dict(load,file='opposition.bfsu')),file=out)
    for cmd in frames:
        joints = cmd['joints']
        joints['thumb1'] = dict(order='AB',A=joints['thumb1'],
                                B=dict(joints['thumb1'],maxDeg=60))
        paths = cmd['tendons']
        arms = paths['thumb']['momentArmsMM']
        arms['thumb1.A'] = arms.pop('thumb1')
        paths['opponens'] = dict(pullMM=paths['thumb']['pullMM']*.45,
                                 momentArmsMM={'thumb1.B':6},stiffnessNPerMM=.25)
        print(json.dumps(cmd),file=out)
