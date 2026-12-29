"""Bake and render a camera-tracked walk or run in a new output directory."""
import json
from pathlib import Path
import subprocess
import sys

cli = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2])
mode = sys.argv[3] if len(sys.argv) > 3 else 'walk'
if mode not in ('walk', 'run'):
    raise ValueError('Choose walk or run')
clip = json.loads(Path(__file__).with_name(mode+'.json').read_text())
out.mkdir()
(out/'clip.json').write_text(json.dumps(clip, indent=2))
with subprocess.Popen([cli],cwd=out,stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as p:
    revision = serial = 0
    def call(op,**args):
        global serial, revision
        serial += 1
        if op in ('motion.create','motion.sample','apply'):
            args['expectedRevision']=revision
        print(json.dumps(dict(apiVersion=1,requestId=f'g{serial}',op=op,**args)),file=p.stdin,flush=True)
        reply=json.loads(p.stdout.readline())
        if not reply['ok']:
            raise RuntimeError(reply)
        revision=reply['revision']
        return reply['result']
    call('skeleton.create',shape={'footWidth':100},hands={'gripL':55,'gripR':55},
         face=dict(hair='#643655',smile=36))
    if '--sculpt' in sys.argv[4:]:
        changes=json.loads(Path(__file__).with_name('sculpt.json').read_text())
        options=dict(width=360,height=520,focus=[0,.4,0],orthoHeight=18,
                     toon=True,outline=2,ink='#211d35')
        call('render',surface='bound',file='before.png',options=options)
        report=call('apply',changes=changes)
        (out/'sculpt.json').write_text(json.dumps(changes,indent=2))
        (out/'diagnosis.json').write_text(json.dumps(report,indent=2))
        call('render',surface='bound',file='after.png',options=options)
    call('save',file='actor.bfs4')
    call('motion.create',clip=clip)
    baked=call('motion.bake')
    (out/'motion.json').write_text(json.dumps(baked))
    toon = '--toon' in sys.argv[4:]
    if toon:
        atlas=call('motion.atlas',file='toon.png',width=216,height=320,columns=6,
                   yaws=[-58],focus=[0,8.25,0],orthoHeight=19,
                   toon=True,outline=2,ink='#211d35')
        (out/'atlas.json').write_text(json.dumps(atlas,indent=2))
    for i,frame in enumerate(baked['frames']):
        sample=call('motion.sample',time=frame['time'])
        if sample['invalidCells']:
            raise ValueError(f'Invalid tissue at frame {i}')
        if toon:
            continue
        z=sample['gait']['travelZ']
        call('render',surface='bound',file=f'{mode}-{i:03}.png',
             options=dict(width=384,height=512,focus=[0,8.25,z],yaw=-58,orthoHeight=19))
    p.stdin.close()
    assert p.wait()==0
print(mode, baked['failedGoals'], 'failed goals, maximum IK residual', baked['maxIKResidual'])
