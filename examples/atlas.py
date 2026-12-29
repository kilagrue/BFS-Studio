"""Export a 24 fps sequence and three views into a new directory."""
import json
from pathlib import Path
import subprocess
import sys

cli = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2])
def gait(name):
    return json.loads(Path(__file__).with_name(name+'.json').read_text())

def pose(*layers):
    return dict(fps=24, frames=24, loop=False, layers=layers, constraints=[])

def layer(bone, **channels):
    return dict(bone=bone, mode='add', weight=1, **channels)

idle = pose()
look = pose(layer('head', euler=[{'bezier':[0,25,15,0]},0,0]))
jump = pose(layer('pelvis', offset=[0,{'bezier':[0,3,3,0]}, {'bezier':[0,3,6,7]}]),
            layer('upperArm_L', euler=[0,0,-16]),
            layer('upperArm_R', euler=[0,0,16]))
clip = dict(fps=24, floor=0, lockFeet=True, segments=[
    dict(frames=16, clip=idle),
    dict(frames=34, blend=6, clip=gait('walk'), overlay=look, bones=['head'], weight=.7),
    dict(frames=36, blend=6, clip=gait('run'), speed=1.1),
    dict(frames=24, blend=6, clip=jump),
    dict(frames=14, blend=6, clip=idle)])
out.mkdir()
(out/'clip.json').write_text(json.dumps(clip, indent=2))
with subprocess.Popen([cli],cwd=out,stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as p:
    revision = serial = 0
    def call(op,**args):
        global serial, revision
        serial += 1
        if op in ('motion.create','motion.sample','feet.plant'):
            args['expectedRevision']=revision
        print(json.dumps(dict(apiVersion=1,requestId=f'g{serial}',op=op,**args)),file=p.stdin,flush=True)
        reply=json.loads(p.stdout.readline())
        if not reply['ok']:
            raise RuntimeError(reply)
        revision=reply['revision']
        return reply['result']
    call('skeleton.create',shape={'footWidth':100},hands={'gripL':55,'gripR':55},
         face=dict(hair='#643655',smile=36))
    call('feet.plant',floor=0)
    call('save',file='actor.bfs4')
    call('motion.create',clip=clip)
    baked=call('motion.bake')
    (out/'motion.json').write_text(json.dumps(baked))
    for i,frame in enumerate(baked['frames']):
        if call('motion.sample',time=frame['time'])['invalidCells']:
            raise ValueError(f'Invalid tissue at frame {i}')
    atlas = call('motion.atlas',file='atlas.png',width=160,height=208,
                 focus=[0,9,0],orthoHeight=21,yaws=[-60,0,90],columns=10,followZ=True)
    (out/'atlas.json').write_text(json.dumps(atlas,indent=2))
    p.stdin.close()
    assert p.wait()==0
    print(atlas)
