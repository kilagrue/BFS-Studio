"""Render a looping portrait with independent joint and expression controls."""
import json
import math
from pathlib import Path
import subprocess
import sys

cli = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2])
out.mkdir()
requests = []
with subprocess.Popen([cli], cwd=out, text=True, stdin=subprocess.PIPE,
                      stdout=subprocess.PIPE) as p:
    def call(op, **fields):
        req = dict(apiVersion=1,requestId=f'p{len(requests)}',op=op,**fields)
        line = json.dumps(req)
        requests.append(line)
        print(line,file=p.stdin,flush=True)
        reply = json.loads(p.stdout.readline())
        if not reply['ok']:
            raise RuntimeError(reply)
        return reply
    rev = call('skeleton.create',shape={})['revision']
    for i in range(48):
        t = math.tau*i/48
        movement = call('pose.set',expectedRevision=rev,
                        rotations={'head':[32*math.sin(t),0,4*math.sin(2*t)]})
        rev = movement['revision']
        if movement['result']['invalidCells']:
            raise ValueError(f'Invalid flesh at frame {i}')
        face = dict(hair='#623753',jaw=94,nose=78,smile=round(45-43*math.cos(t)),
                    gaze=round(55*math.sin(t+.4)),brow=round(35*math.sin(2*t)),
                    blink=round(100*math.exp(-((i-16)/1.25)**2)),
                    open=round(22*(1-math.cos(t))))
        result = call('render',surface='bound',face=face,file=f'face-{i:03}.png',
                      options=dict(width=480,height=512,focus=[0,7.1,0],
                                   orthoHeight=3.25))['result']
        if i==0:
            counts = result['vertices'],result['triangles']
        assert counts==(result['vertices'],result['triangles'])
    p.stdin.close()
    assert p.wait()==0
(out/'portrait.jsonl').write_text('\n'.join(requests)+'\n')
print('48 frames, vertices and triangles:', counts)
