"""Planning is read-only. Applying a proposal changes only skin."""
import json
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]/'examples'
sys.path.insert(0,str(root))
from cover import cover

exe = Path(sys.argv[1]).resolve()
for name in ['four','arm','gusset','press']:
    model = json.loads((root/(name+'.bfsu')).read_text())
    output,plan = cover(exe, model)
    assert output['points']==model['points']
    assert output.get('rig')==model.get('rig')
    assert all(output['units'][k]==v for k,v in model['units'].items())
    added = output['units'].keys()-model['units'].keys()
    assert len(added)==plan['missing']
    for key in added:
        cell = output['units'][key]
        assert cell['type'] in ('quad','triangle')
        assert model['units'][cell['flesh']]['type'] in ('softTet','softHex')
    if name=='four':
        assert len(added)==6
        assert cover(exe,output)[1]==dict(covered=8,missing=0)
        cmds = [dict(op='create',model=model,revision=0),dict(op='skinPlan'),
                dict(op='export'),plan['patch'],plan['patch'],dict(op='export')]
        raw = subprocess.check_output([exe],text=True,input=''.join(json.dumps(c)+'\n' for c in cmds))
        rows = list(map(json.loads,raw.splitlines()))
        assert rows[2]['result']['model']==model and rows[1]['revision']==1
        assert rows[3]['ok'] and not rows[4]['ok'] and rows[5]['result']['model']==output
