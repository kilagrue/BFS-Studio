"""Add a smooth antagonist pulse to the single-tendon experiment."""
import json
import math
from pathlib import Path

root = Path(__file__).parent
load, *frames = map(json.loads, (root/'finger_tendon.jsonl').read_text().splitlines())
with (root/'finger_pair.jsonl').open('w') as out:
    print(json.dumps(load), file=out)
    for i, frame in enumerate(frames, 1):
        phase = min(1, max(0, (i-21)/14))
        frame['tendons']['extensor'] = dict(
            slackMM=4.3, pullMM=5.2*math.sin(math.pi*phase)**2 if phase < 1 else 0,
            stiffnessNPerMM=.25, momentArmsMM=dict(MCP=-5, PIP=-4, DIP=-3))
        print(json.dumps(frame, separators=(',', ':')), file=out)
