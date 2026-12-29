"""Bake expressions, then render the same clip from a reloaded model."""
import json
from pathlib import Path
import subprocess
import sys

cli = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2])
out.mkdir()
clip = json.loads(Path(__file__).with_suffix('.json').read_text())
(out/'clip.json').write_text(json.dumps(clip, indent=2))
with subprocess.Popen([cli], cwd=out, text=True, stdin=subprocess.PIPE,
                      stdout=subprocess.PIPE) as p:
    revision = serial = 0
    def call(op, **fields):
        global serial, revision
        serial += 1
        if op in ('motion.create', 'motion.sample'):
            fields['expectedRevision'] = revision
        print(json.dumps(dict(apiVersion=1, requestId=f'e{serial}', op=op, **fields)),
              file=p.stdin, flush=True)
        reply = json.loads(p.stdout.readline())
        if not reply['ok']:
            raise RuntimeError(reply)
        revision = reply['revision']
        return reply['result']
    call('skeleton.create', shape={}, face=dict(hair='#623753',jaw=94,nose=78))
    call('save', file='actor.bfs4')
    call('load', file='actor.bfs4')
    call('motion.create', clip=clip)
    baked = call('motion.bake')
    (out/'motion.json').write_text(json.dumps(baked))
    for i,frame in enumerate(baked['frames']):
        state = call('motion.sample', time=frame['time'])
        assert not state['invalidCells'] and state['face']==frame['face']
        call('render',surface='bound',file=f'face-{i:03}.png',
             options=dict(width=480,height=512,focus=[0,7.1,0],orthoHeight=3.25))
    p.stdin.close()
    assert p.wait()==0
print(len(baked['frames']), 'frames', baked['seam'])
