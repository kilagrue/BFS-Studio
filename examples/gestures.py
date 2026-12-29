"""Render a raised left hand and record world-space fingertip probes."""
from pathlib import Path
import json
import subprocess
import sys

cli = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2])
out.mkdir()
clip = json.loads(Path(__file__).with_suffix('.json').read_text())
(out/'clip.json').write_text(json.dumps(clip,indent=2))
with subprocess.Popen([cli],cwd=out,stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as p:
    revision = serial = 0
    def call(op,**args):
        global serial, revision
        serial += 1
        if op in ('pose.set','motion.create','motion.sample','feet.plant'):
            args['expectedRevision']=revision
        print(json.dumps(dict(apiVersion=1,requestId=f'g{serial}',op=op,**args)),file=p.stdin,flush=True)
        reply=json.loads(p.stdout.readline())
        if not reply['ok']:
            raise RuntimeError(reply)
        revision=reply['revision']
        return reply['result']
    call('skeleton.create',shape={'footWidth':100},hands={},face=dict(hair='#643655',smile=70))
    contact=call('feet.plant',floor=0)
    state=call('pose.set',rotations=dict(upperArm_L=[0,0,75],forearm_L=[0,0,85],hand_L=[0,0,5]))
    x,y,z=next(j['start'] for j in state['joints'] if j['id']=='hand_L')
    call('save',file='actor.bfs4')
    call('motion.create',clip=clip)
    baked=call('motion.bake')
    probes=[]
    for i,frame in enumerate(baked['frames']):
        sample=call('motion.sample',time=frame['time'])
        assert sample['hands']==frame['hands'] and not sample['invalidCells']
        probes.append(sample['handRig']['L'])
        call('render',surface='bound',file=f'hand-{i:03}.png',
             options=dict(width=480,height=480,focus=[x,y+.77,z],orthoHeight=2.28))
        if i==46:
            call('render',surface='bound',file='actor.png',
                 options=dict(width=640,height=960,focus=[0,9,0],orthoHeight=20))
    (out/'probes.json').write_text(json.dumps(dict(feet=contact,hand=probes)))
    (out/'motion.json').write_text(json.dumps(baked))
    p.stdin.close()
    assert p.wait()==0
print(len(probes),'frames',baked['seam'])
