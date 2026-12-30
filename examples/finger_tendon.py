"""One commanded tendon stroke, three passive hinges. No angle keyframes."""
from pathlib import Path
import math
import json

root = Path(__file__).resolve().parent
joints = {}
for key, spring, limit in [('MCP', .032, 60), ('PIP', .015, 90), ('DIP', .019, 65)]:
    joints[key] = dict(minDeg=0, maxDeg=limit, springNmPerRad=spring,
                       dampingNmsPerRad=.045*spring)
with (root/'finger_tendon.jsonl').open('w') as f:
    print(json.dumps(dict(op='load',revision=0,file='finger_contour.bfsu')),file=f)
    for frame in range(41):
        phase = max(0, min(1, frame/13, (31-frame)/10))
        stroke = 10.8 * (.5-.5*math.cos(math.pi*phase))
        tendon = dict(pullMM=stroke, stiffnessNPerMM=.25,
                      momentArmsMM=dict(MCP=5, PIP=4, DIP=3))
        cmd = dict(op='driveChain', revision=1, joints=joints, inertiaMode='solid',
                   stiffnessNPerMM={}, dt=1/60, rigidCollision=True, fleshFeedback=True,
                   passiveContact=True, localContact=True, contactToleranceMM=.00002,
                   tendons=dict(flexor=tendon))
        print(json.dumps(cmd,separators=(',',':')),file=f)
