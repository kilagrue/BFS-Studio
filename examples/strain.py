"""Use the V35 hand and tendon strokes with bounded tissue edge strain."""
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'commissure.bfsu').read_text())
for name in ('web','webPalm'):
    model['units'][name]['material']['strainLimit'] = .25
(root/'strain.bfsu').write_text(json.dumps(model,indent=2))
(root/'strain.jsonl').write_text((root/'commissure.jsonl').read_text().replace('commissure.bfsu','strain.bfsu'))
