"""Exercise timeline seeking, masks, validation and PNG packing."""
from pathlib import Path
import json
import math
import subprocess
import sys
import tempfile

with tempfile.TemporaryDirectory() as directory:
    p = subprocess.Popen([sys.argv[1]],cwd=directory,text=True,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    serial = revision = 0
    def call(op, ok=True, **args):
        global serial,revision
        serial+=1
        if op.startswith('motion.') and op in ('motion.create','motion.sample'):
            args['expectedRevision']=revision
        print(json.dumps(dict(apiVersion=1,requestId=f's{serial}',op=op,**args)),file=p.stdin,flush=True)
        reply=json.loads(p.stdout.readline())
        assert reply['ok']==ok,reply
        if not ok:
            assert reply['revision']==revision
            return
        revision=reply['revision']
        return reply['result']
    call('skeleton.create',shape={})
    idle=dict(fps=10,frames=10,loop=False,layers=[],constraints=[])
    look=dict(idle,layers=[dict(bone=b,mode='add',weight=1,euler=[30,0,0])
                           for b in ('spine','head')])
    first=dict(clip=idle,frames=4)
    second=dict(clip=idle,frames=4,speed=2,blend=2,overlay=look,bones=['head'])
    clip=dict(fps=10,segments=[first,second])
    assert call('motion.create',clip=clip)['frames']==6
    bake=call('motion.bake')
    frames=bake['frames']
    assert frames[3]['transition']['weight']==.5
    assert frames[3]['transition']['localTime']==.2
    for i,b in enumerate(bake['ids']):
        changed=frames[0]['rotations'][i]!=frames[4]['rotations'][i]
        assert changed==(b=='head')
    for bad in [dict(speed=0),dict(blend=4),dict(bones=['head','head']),dict(clip=clip)]:
        call('motion.create',False,clip=dict(clip,segments=[first,dict(second,**bad)]))
    assert call('motion.bake')==bake
    call('motion.sample',time=.5)
    assert call('motion.sample',time=.3)['transition']==frames[3]['transition']
    args=dict(file='test.png',width=64,height=80,columns=3,yaws=[0,90],
              focus=[0,0,0],orthoHeight=25)
    old=revision
    call('motion.atlas',False,**dict(args,height=512,columns=1,yaws=[0]*8))
    atlas=call('motion.atlas',**args)
    assert revision==old and atlas['followZ'] and not atlas['emptyCells']
    import struct
    png=(Path(directory)/'test.png').read_bytes()
    assert struct.unpack('>II',png[16:24])==(192,320)
    call('motion.atlas',False,**args)
    move=dict(idle,layers=[dict(bone="pelvis",mode="add",weight=1,offset=[0,0,{"bezier":[0,1,2,3]}])])
    call("motion.create",clip=dict(fps=10,segments=[dict(clip=move,frames=9),dict(clip=idle,frames=8,blend=5)]))
    z=[f["offset"][2] for f in call("motion.bake")["frames"]]
    assert z==sorted(z) and z[-1]==z[-2]>0
    call('skeleton.create',shape={'footWidth':100})
    call('feet.plant',floor=0,expectedRevision=revision)
    walk=json.loads((Path(__file__).resolve().parents[1]/'examples/walk.json').read_text())
    seq=dict(fps=24,segments=[dict(clip=idle,frames=16),dict(clip=walk,frames=34,blend=6)])
    call('motion.create',False,clip=dict(seq,lockFeet=True))
    seq['floor']=0
    call('motion.create',False,clip=dict(seq,lockFeet=1))
    call('motion.create',clip=seq)
    original=call('motion.bake')
    call('motion.create',clip=dict(seq,lockFeet=True))
    locked=call('motion.bake')
    before,after=[b['contactStats'] for b in (original,locked)]
    assert before['intervals']==after['intervals']>0
    assert after['horizontalDistance']<before['horizontalDistance']*.6
    assert original['frames'][0]['rotations']==locked['frames'][0]['rotations']
    for index in (13,10,15,13):
        sample=call('motion.sample',time=index/24)
        assert not sample['invalidCells']
        for side,foot in sample['transition']['feet'].items():
            assert foot['ankle']==locked['frames'][index]['transition']['feet'][side]['ankle']
            assert foot['clearance']>=-1e-5
    p.stdin.close()
    assert p.wait()==0
