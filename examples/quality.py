"""Compare bind mesh sampling and skin smoothing, then export a run cycle."""
import json
from pathlib import Path
import subprocess
import sys

out = Path(sys.argv[2])
out.mkdir()
clip = json.loads(Path(__file__).with_name('run.json').read_text())
with subprocess.Popen([Path(sys.argv[1]).resolve()], cwd=out, text=True,
                      stdin=subprocess.PIPE, stdout=subprocess.PIPE) as p:
    serial = revision = 0

    def call(op, **args):
        global serial, revision
        serial += 1
        if op in ('mesh.set', 'apply', 'motion.create', 'motion.sample'):
            args['expectedRevision'] = revision
        request = dict(apiVersion=1, requestId=f'q{serial}', op=op, **args)
        print(json.dumps(request), file=p.stdin, flush=True)
        reply = json.loads(p.stdout.readline())
        if not reply['ok']:
            raise RuntimeError(reply)
        revision = reply['revision']
        return reply['result']

    def save(name, data):
        (out/name).write_text(json.dumps(data, indent=2))

    call('skeleton.create', sides=12, shape=dict(footWidth=100),
         hands=dict(gripL=65, gripR=65), face=dict(smile=18, hair='#54334f'))
    call('apply', changes=json.loads(Path(__file__).with_name('sculpt.json').read_text()))
    for sides in (12, 36):
        if sides == 36:
            call('pose.reset',expectedRevision=revision)
            call('mesh.set', sides=sides)
            call('save', file='runner.bfs4')
        call('motion.create', clip=clip)
        state = call('motion.sample', time=4/clip['fps'])
        for level in ([0] if sides == 12 else [0, 4]):
            label = f'sides{sides}-smooth{level}'
            report = call('skin.inspect', smooth=level)
            save(label+'.json',report)
            print(label, state['tetrahedra'], report['p95Deg'], report['sharpEdges'],flush=True)
            call('render',file=label+'.png',surface='bound',smooth=level,
                 options=dict(width=480,height=640,yaw=-54,orthoHeight=18.5,
                              focus=[0,8.25,state['gait']['travelZ']]))
    save('clip.json',clip)
    save('motion.json',call('motion.bake'))
    scan = []
    for i in range(clip['frames']):
        state = call('motion.sample', time=i/clip['fps'])
        data = call('skin.inspect', smooth=4)
        data.pop('bones')
        scan.append(dict(data, frame=i, invalidCells=state['invalidCells']))
    save('scan.json',scan)
    save('atlas.json',call('motion.atlas',file='atlas.png',width=256,height=336,
         columns=6,focus=[0,8.25,0],orthoHeight=19,yaws=[-54],smooth=4,
         toon=True,outline=2,ink='#211d35'))
    p.stdin.close()
    assert p.wait()==0
