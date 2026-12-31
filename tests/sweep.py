"""Check shared topology, patch safety and the hand recipe."""
from copy import deepcopy
import json
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[1]/'examples'
sys.path.insert(0,str(root))
from cover import cover
from extend_flesh import extend,plan

binary = Path(sys.argv[1]).resolve()
model,_ = cover(binary,json.loads((root/'gusset.bfsu').read_text()))
original = deepcopy(model)
specs = [json.loads((root/(k+'.json')).read_text()) for k in
         ('wrist','thenar','thenar_back','thenar_side')]
patch = plan(model,specs[0],7)
assert patch['revision']==7 and patch['op']=='patch'
assert len(patch['changes']['points'])==72
output,stats = extend(binary,model,specs)
assert model==original
assert sum(r['cells'] for r in stats)==56
assert sum(r['removedSkin'] for r in stats)==21
assert sum(r['addedSkin'] for r in stats)==108
units = output['units']
for k,u in original['units'].items():
    if u['type'] not in ('quad','triangle'):
        assert u==units[k]
assert set(units['wristL0C0']['points']) & set(units['wristL0C1']['points']) == {
    'indexBone00','indexBone04','wristL0P2','wristL0P3'}
for i in range(23):
    a,b=units[f'wristL0C{i}'],units[f'wristL1C{i}']
    assert b['under']==f'wristL0C{i}' and b['points'][:4]==a['points'][4:]
assert cover(binary,output)[1]==dict(covered=753,missing=0)
for bad in [dict(specs[0],sections=[dict(offset=[0,0,0],scale=0)]),
            dict(specs[0],faces=specs[0]['faces']*2)]:
    try:
        plan(model,bad,1)
    except ValueError:
        pass
    else:
        raise AssertionError('invalid patch accepted')
try:
    plan(output,specs[0],1)
except ValueError as e:
    assert 'conflict' in str(e)
else:
    raise AssertionError('duplicate IDs accepted')
