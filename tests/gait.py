"""Test ground contact and unwrapped root motion using actual ankle probes."""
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
        if op.startswith('motion.') and op!='motion.bake':
            args['expectedRevision']=revision
        print(json.dumps(dict(apiVersion=1,requestId=f's{serial}',op=op,**args)),file=p.stdin,flush=True)
        reply=json.loads(p.stdout.readline())
        assert reply['ok']==ok,reply
        if not ok:
            assert reply['revision']==revision
            return
        revision=reply['revision']
        return reply['result']
    for mode in ('walk','run'):
        clip=json.loads((Path(sys.argv[2])/(mode+'.json')).read_text())
        call('skeleton.create',shape={'footWidth':100})
        call('motion.create',clip=clip)
        baked=call('motion.bake')
        stats=baked['gaitStats']
        assert not baked['failedGoals'] and baked['maxIKResidual']<1e-4
        assert stats['maxStanceDrift']<1e-4 and stats['maxStanceHeightError']<1e-4
        assert stats['maxPenetration']<1e-4 and (stats['airFrames']>0)==(mode=='run')
        assert baked['seam']['maxRotationDeg']<.001
        feet={}
        for i in range(clip['frames']+3):
            state=call('motion.sample',time=i/clip['fps'])
            assert not state['invalidCells']
            assert state['centerOfMass']==state['gait']['centerOfMass']
            if i<clip['frames']:
                assert baked['frames'][i]['gait']==state['gait']
            for side,f in state['gait']['feet'].items():
                if f['stance']:
                    assert f['sole']['contact']
                    for zone in ('heel','forefoot'):
                        pt=f['sole'][zone]
                        assert math.dist(pt,feet.setdefault((side,zone),pt))<1e-4
                else:
                    for zone in ('heel','forefoot'):
                        feet.pop((side,zone),None)
        t=clip['frames']/clip['fps']
        assert abs(call('motion.sample',time=t)['gait']['travelZ']-clip['gait']['stride'])<1e-5
        assert call('motion.sample',time=0)['gait']==baked['frames'][0]['gait']
        for bad in (None,{},dict(mode=mode,stride=20),dict(mode='skip'),dict(mode=mode,travel=1)):
            call('motion.create',False,clip=dict(clip,gait=bad))
        assert call('motion.sample',time=0)['gait']==baked['frames'][0]['gait']
        call('skeleton.create',shape={'legs':95})
        call('motion.create',clip=dict(clip,gait=dict(clip['gait'],travel=False,floor=1.25)))
        first=call('motion.sample',time=0)
        after=call('motion.sample',time=t)
        assert first['gait'].pop('distance')==0
        assert after['gait'].pop('distance')==clip['gait']['stride']
        assert first==after
        assert call('motion.bake')['gaitStats']['maxStanceDrift']<1e-4
    p.stdin.close()
    assert p.wait()==0
