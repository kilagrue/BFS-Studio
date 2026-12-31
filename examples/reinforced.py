"""Assign the same strain envelope to both sides of every phalanx."""
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'lateral.bfsu').read_text())
for name, cell in model['units'].items():
    if cell['type']=='softHex' and ('Flank' in name or name=='indexSide'):
        cell['material']['strainLimit'] = .25
(root/'reinforced.bfsu').write_text(json.dumps(model,indent=2))
(root/'reinforced.jsonl').write_text((root/'lateral.jsonl').read_text().replace('lateral.bfsu','reinforced.bfsu'))
