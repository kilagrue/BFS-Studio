"""Every lateral bone face has one pad and five external skin faces."""
import json
import subprocess
import sys
from pathlib import Path

demo = Path(sys.argv[2]).resolve()
model = json.loads((demo.parent/'lateral.bfsu').read_text())
units = model['units']
pads = set()
for digit in ('index','middle','ring','little','thumb'):
    for segment in range(1,4):
        bone = digit+'Bone'+str(segment)
        for offset in (0,4):
            face = set(units[bone]['points'][offset:offset+4])
            pad, = [k for k,v in units.items() if v['type']=='softHex'
                    and v['bone']==bone and face.issubset(v['points'])]
            pads.add(pad)
            keys = units[pad]['points']
            expected = {frozenset(keys[int(i)] for i in f)
                        for f in ('0321','4567','0154','1265','2376','3047')}
            expected.remove(frozenset(face))
            skin = [frozenset(v['points']) for v in units.values() if v.get('flesh')==pad]
            assert len(skin)==5 and set(skin)==expected
assert len(pads)==30
raw = (Path(sys.argv[3]).read_bytes() if len(sys.argv)>3 else
       subprocess.check_output([str(Path(sys.argv[1]).resolve())],cwd=demo.parent,input=demo.read_bytes()))
load,*frames = map(json.loads,raw.splitlines())
assert load['ok'] and len(frames)==31
compressed = []
for i,row in enumerate(frames,1):
    assert row['ok'],row
    r = row['result']
    assert r['converged'] and r['penetrationMM'] < .00005
    for pad in pads:
        v = r['flesh'][pad]
        assert v['minCornerJacobian']>.3 and abs(v['relativeError'])<1e-4
    for c in r['fleshContacts']:
        assert {c['a'],c['b']}=={'thumbFlankHigh1','webInner'}
        compressed.append(i)
    for c in r['boneContacts']:
        if c['depthMM']>.00005:
            assert (c['bone'],c['flesh'])==('thumbBone1','web')
assert compressed==list(range(12,19))
