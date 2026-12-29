"""Render a contraction or a two-bundle elbow curl with --bundles."""
import json
from pathlib import Path
import subprocess
import sys

out = Path(sys.argv[2])
out.mkdir()
toon = '--toon' in sys.argv[3:]
style = dict(toon=True, outline=2, ink='#211d35') if toon else {}
muscle = dict(gain=32,peak=50,tone=0)
if toon:
    muscle.update(bias=85,direction=0)
with subprocess.Popen([Path(sys.argv[1]).resolve()], cwd=out, text=True,
                      stdin=subprocess.PIPE, stdout=subprocess.PIPE) as p:
    serial = revision = 0

    def call(op, **args):
        global serial, revision
        serial += 1
        if op in ('pose.set','motion.create','motion.sample','apply'):
            args['expectedRevision'] = revision
        req = dict(apiVersion=1, requestId=f'm{serial}', op=op, **args)
        print(json.dumps(req), file=p.stdin, flush=True)
        reply = json.loads(p.stdout.readline())
        if not reply['ok']:
            raise RuntimeError(reply)
        revision = reply['revision']
        return reply['result']

    call('skeleton.create', face=dict(smile=25,hair='#533346'), hands=dict(gripL=92))
    call('pose.set', rotations=dict(upperArm_L=[0,0,60],forearm_L=[0,0,42]))
    groups = '--bundles' in sys.argv[3:]
    settings = dict(muscle=muscle)
    if groups:
        attach = dict(child='forearm_L',origin=18,insertion=32)
        settings = dict(bundles=[
            dict(id='flexor',gain=30,peak=50,tone=0,direction=0,bias=95,attachment=attach),
            dict(id='extensor',gain=18,peak=44,tone=0,direction=180,bias=95,attachment=attach)])
    call('apply',changes=[dict(id='upperArm_L_volume',set=settings)])
    call('save', file='flex.bfs4')
    clip = dict(fps=24,frames=32,loop=True,layers=[],constraints=[],
                muscleTone=dict(upperArm_L=dict(wave='cos',base=50,amplitude=-50,
                                               cycles=1,phase=0)))
    if groups:
        curl = dict(wave='cos',base=51,amplitude=-39,cycles=1,phase=0)
        clip['layers'] = [dict(bone='forearm_L',mode='replace',weight=1,euler=[0,0,curl])]
        clip['muscleTone'] = {
            'upperArm_L.flexor': dict(curl,base=15,amplitude=-15),
            'upperArm_L.extensor': dict(curl,base=30,amplitude=30)}
    call('motion.create', clip=clip)
    reports = []
    camera = dict(focus=[3.1,5.9,0],orthoHeight=8.4) if groups else dict(focus=[2.7,5.05,0],orthoHeight=7.3)
    for i in range(32):
        sample = call('motion.sample',time=i/24)
        if toon and i==16:
            for name,options in [('smooth',{}),('toon',style)]:
                call('render',surface='bound',file=name+'.png',
                     options=dict(width=480,height=320,**camera,**options))
        if sample['invalidCells']:
            raise ValueError(i)
        reports.append(next(t for t in sample['tissue'] if t['bone']=='upperArm_L'))
    atlas = call('motion.atlas', file='flex.png',width=480,height=320,columns=4,
                 yaws=[0],**camera,**style)
    for name,data in [('clip',clip),('motion',call('motion.bake')),
                      ('tissue',reports),('atlas',atlas)]:
        (out/(name+'.json')).write_text(json.dumps(data,indent=2))
    print(reports[0],reports[16])
    p.stdin.close()
    assert p.wait()==0
