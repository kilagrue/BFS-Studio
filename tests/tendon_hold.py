"""Check seeded dynamics, chain isolation and optional two-run measurements."""
from pathlib import Path
import json
import math
import subprocess
import sys

root = Path(__file__).resolve().parents[1]/'examples'
sys.path.insert(0,str(root))
from hand_hold import tendon_command,seed,adjust

load = dict(op='load',revision=0,file='rounded.bfsu')
start = dict(op='startPose',revision=1,controls=seed)
wrong = tendon_command(0,0)
wrong['joints']['thumb1']['order'] = 'BA'
outside = tendon_command(0,0)
outside['joints']['thumb1']['B']['maxDeg'] = 30
cmd = tendon_command(0,0)
requests = [load,start,wrong,outside,cmd,tendon_command(.2,0)]
raw = subprocess.check_output([Path(sys.argv[1]).resolve()],cwd=root,text=True,
                              input=''.join(json.dumps(v)+'\n' for v in requests))
rows = list(map(json.loads,raw.splitlines()))
assert [r['ok'] for r in rows]==[True,True,False,False,True,True]
first = rows[4]['result']
assert math.isclose(first['timeS'],1/60)
for key,ctl in seed.items():
    value = first['chain']['controls'][key]
    if key=='thumb1':
        assert abs(value['degB']-ctl['degB'])<.01
        assert abs(value['degA']-ctl['degA'])<.01
    else:
        assert value==ctl
assert rows[5]['result']['chain']['controls']['thumb1']['degB']>seed['thumb1']['degB']

if len(sys.argv)>2:
    reports = []
    for mode in ('open','closed'):
        directory = Path(sys.argv[2])/mode
        commands = list(map(json.loads,(directory/'commands.jsonl').read_text().splitlines()))
        results = list(map(json.loads,(directory/'results.jsonl').read_text().splitlines()))
        report = json.loads((directory/'probe.json').read_text())
        assert len(commands)==len(results)==33 and len(report['frames'])==31
        assert not report['failedFrames'] and report['peakResidualMM']<=.00005
        assert not report['frames'][-1]['pinchMS']
        assert abs(report['frames'][-1]['compressionMM'])<.01
        for i,(f,c,row) in enumerate(zip(report['frames'],commands[2:],results[2:])):
            r = row['result']
            assert not r['rigidEvents'] and r['converged']
            assert c==tendon_command(f['nominalDeg'],f['correctionDeg'])
            if mode=='open':
                assert f['correctionDeg']==0
            elif 7<=i<=21:
                prev=report['frames'][i-1]
                assert f['correctionDeg']==adjust(prev['correctionDeg'],prev['compressionMM'],bool(prev['pinchMS']))
            t = r['chain']['lastStepTendons']['axisB']
            assert math.isclose(t['tensionN'],10*t['extensionMM'])
            assert t['tensionN']==f['tensionN']
            assert math.isclose(t['torqueNm']['thumb1.B'],.006*t['tensionN'])
        reports.append(report)
    baseline,feedback = reports
    assert all(a['nominalDeg']==b['nominalDeg'] for a,b in zip(baseline['frames'],feedback['frames']))
    # Require uninterrupted contact throughout the disturbance, then release.
    # A duration target alone rewarded late release and secondary contacts.
    assert len(feedback['pinchRuns'])==1
    assert feedback['longestPinchMS']>2*baseline['longestPinchMS']
    assert all(f['pinchMS']>16.66 for f in feedback['frames'][9:21])
    assert all(f['pinchMS']==0 for f in feedback['frames'][24:])
