"""Run side-pinch invariants and independently verify web edge strain."""
import json
import math
from pathlib import Path
import runpy
import sys

demo = Path(sys.argv[2]).resolve()
frames = runpy.run_path(str(Path(__file__).with_name('pinch.py')))['frames']
model = json.loads(demo.with_suffix('.bfsu').read_text())
ids = model['units']['web']['points']
edges = [(ids[i],ids[i//4*4+(i+1)%4]) for i in range(8)]
edges += [(ids[i],ids[i+4]) for i in range(4)]
for frame in frames:
    r = frame['result']
    cell = r['flesh']['web']
    signal = cell['edgeStrain']
    assert cell['relativeError'] < 1e-4
    def strain(edge):
        a,b = edge
        return (math.dist(r['points'][a],r['points'][b]) /
                math.dist(model['points'][a],model['points'][b])-1)
    for name,func in [('min',min),('max',max)]:
        pair = tuple(signal[name+'Edge'])
        assert pair in edges
        assert abs(strain(pair)-signal[name]) < 2e-5
        assert abs(func(map(strain,edges))-signal[name]) < 2e-5
assert frames[13]['result']['flesh']['web']['edgeStrain']['max'] > .15
assert max(abs(signal[k]) for k in ('min','max')) < .001
