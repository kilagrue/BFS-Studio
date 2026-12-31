import json
import math
from pathlib import Path
import sys

examples = Path(__file__).resolve().parents[1] / 'examples'
sys.path.insert(0, str(examples))
from mirror import mirror

binary = sys.argv[1]
for name in ('four', 'active', 'gusset'):
    model = json.loads((examples / (name + '.bfsu')).read_text())
    for axis in 'xyz':
        reflected, before, after = mirror(binary, model, axis)
        for key in ('massKg', 'volumeMM3'):
            assert math.isclose(before[key], after[key], rel_tol=1e-6)
        assert mirror(binary, reflected, axis)[0] == model
    pair, before, after = mirror(binary, model, 'z', 55, 'other_')
    assert math.isclose(after['massKg'], 2*before['massKg'], rel_tol=1e-6)
    if name == 'four':
        u = pair['units']
        assert u['other_guide']['curve'][0] == [20,20,94]
        assert u['other_fiber']['strand'] == 'other_guide'
        assert u['other_slide']['axis'] == [0,0,-1]
        assert u['other_elbow']['rotation'] == [0,0,1]
        assert u['other_socket']['rotationA'] == [-1,0,0]
        assert u['other_cover']['flesh'] == 'other_pad'
    try:
        mirror(binary, pair, 'z', 55, 'other_')
    except ValueError:
        pass
    else:
        raise AssertionError('duplicate prefix accepted')
