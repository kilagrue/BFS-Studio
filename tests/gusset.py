"""Check each finger's two continuous flank patches with the engine."""
import io
import json
from pathlib import Path
import subprocess
import sys

examples = Path(__file__).resolve().parents[1]/'examples'
units = json.loads((examples/'gusset.bfsu').read_text())['units']
queries = [dict(op='load', revision=0, file='gusset.bfsu')]
for digit in ('index','thumb','middle','ring','little'):
    for side in ('Low','High'):
        prefixes = (digit+'Flank'+side, digit+'Gusset'+side)
        skin = [k for k,v in units.items() if v.get('flesh','').startswith(prefixes)
                or (digit=='index' and side=='Low' and v.get('flesh')=='indexSide')]
        assert len(skin)==21, (digit,side,len(skin))
        queries.append(dict(op='skinTopology',faces=skin))

res = subprocess.check_output([Path(sys.argv[1]).resolve()], cwd=examples, text=True,
                              input=''.join(json.dumps(q)+'\n' for q in queries))
rows = list(map(json.loads,res.splitlines()))
assert len(rows)==11 and all(row['ok'] for row in rows)
for query,row in zip(queries[1:],rows[1:]):
    r = row['result']
    assert len(r['components'])==len(r['boundaryLoops'])==1, query
    assert not r['nonManifoldEdges'] and not r['irregularBoundaryVertices'], query

sys.path.insert(0,str(examples))
from gusset_probe import inspect_frames

if len(sys.argv)>2:
    with Path(sys.argv[2]).open() as stream:
        frames = inspect_frames(stream,geometry=True)
    assert len(frames)==(int(sys.argv[3]) if len(sys.argv)>3 else 31)
else:
    poses = (examples/'gusset_poses.jsonl').read_text().splitlines()
    sample = '\n'.join(poses[i] for i in (0,1,14,15))+'\n'
    raw = subprocess.check_output([Path(sys.argv[1]).resolve()],cwd=examples,text=True,input=sample)
    frames = inspect_frames(io.StringIO(raw),geometry=True)
    assert len(frames)==3
for frame in frames:
    assert len(frame['triangles'])==100
    assert not frame['inverted'] and frame['minAreaRatio']>0, frame['frame']
    assert frame['poolError']<1e-4, frame['frame']
    assert frame['minVolumeRatio']>=.55-1e-4, frame['frame']
    assert frame['maxVolumeRatio']<=1.45+1e-4, frame['frame']
    assert frame['boundedCells']==80 and frame['maxLimitExcess']<=1e-4
