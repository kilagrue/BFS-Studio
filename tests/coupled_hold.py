"""Five-axis tendon balance and optional closed-loop trace checks."""
import json
import math
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]/'examples'
sys.path.insert(0,str(root))
from hand_hold import coupled_command,seed,adjust,drive,compression,pinch_diagnostics,pair
from motion_probe import analyze

def check_flexor(command,result):
    chain = result['chain']
    flex = chain['lastStepTendons']['indexFlexor']
    path = command['tendons']['indexFlexor']
    force = max(0,path['pullMM']-flex['excursionMM'])*path['stiffnessNPerMM']
    assert math.isclose(flex['tensionN'],force)
    assert len(chain['joints'])==5
    for key,arm in path['momentArmsMM'].items():
        assert math.isclose(flex['torqueNm'][key],.001*force*arm)
    for key in seed.keys()-command['joints'].keys():
        assert chain['controls'][key]==seed[key]

cmd = coupled_command(0,0)
requests = [dict(op='load',file='rounded.bfsu',revision=0),
            dict(op='startPose',revision=1,controls=seed),cmd,coupled_command(.2,0)]
raw = subprocess.check_output([Path(sys.argv[1]).resolve()],cwd=root,text=True,
      input=''.join(json.dumps(q)+'\n' for q in requests))
rows = list(map(json.loads,raw.splitlines()))
assert all(r['ok'] for r in rows)
for c,row in zip(requests[2:],rows[2:]):
    check_flexor(c,row['result'])
initial = rows[2]['result']['chain']
for name in ('index1','index2','index3'):
    assert abs(initial['controls'][name]['deg']-seed[name]['deg'])<.01
assert abs(initial['lastStepTendons']['indexFlexor']['tensionN']-9)<.01

if len(sys.argv)>2:
    gusset = sys.argv[3:]==['--gusset']
    model_file = 'gusset.bfsu' if gusset else 'rounded.bfsu'
    model = json.loads((root/model_file).read_text())
    reports = []
    for mode in ('open','closed'):
        folder = Path(sys.argv[2])/mode
        commands = list(map(json.loads,(folder/'commands.jsonl').read_text().splitlines()))
        rows = list(map(json.loads,(folder/'results.jsonl').read_text().splitlines()))
        report = json.loads((folder/'probe.json').read_text())
        raw = analyze(rows,json.loads((root/'rounded.probes.json').read_text()))
        assert len(commands)==len(rows)==33 and len(report['frames'])==31
        assert not raw['failedFrames'] and raw['peakResidualMM']<=.00005
        assert commands[0]['file']==model_file
        pinch_diagnostics(raw)
        assert math.isclose(raw['pinchContinuity']['longestMS'],report['longestPinchMS'])
        if gusset:
            for key in ('pinchContinuity','digitContinuity'):
                assert raw[key]==report[key]
            assert json.loads(json.dumps(raw['contactGaps']))==report['contactGaps']
        baseline = compression(rows[1]['result'],model) if gusset else 0
        assert math.isclose(report.get('compressionBaselineMM',0),baseline)
        correction = 0
        for i,(c,row,f) in enumerate(zip(commands[2:],rows[2:],report['frames'])):
            _,nominal = drive(i,0)
            assert c==coupled_command(nominal,correction)
            r = row['result']
            assert not r['rigidEvents'] and not r['boneContactSteps']
            check_flexor(c,r)
            measured = compression(r,model)-baseline
            assert math.isclose(f['compressionMM'],measured,abs_tol=1e-9)
            assert f['indexDeg']==[r['chain']['controls'][k]['deg'] for k in ('index1','index2','index3')]
            touch = any({e['a'],e['b']}==pair for e in r['fleshEvents'])
            if mode=='closed' and 6<=i<21:
                correction = adjust(correction,measured,touch)
            elif mode=='closed' and i>=22 and touch:
                correction = max(-.35,correction-min(.12,4*max(0,measured)))
            else:
                correction -= max(-.16,min(.16,correction))
        if not gusset:
            assert abs(measured)<.01
        reports.append(report)
    a,b = reports
    assert len(a['pinchRuns'])>1
    if not gusset:
        assert len(b['pinchRuns'])==1
    assert b['longestPinchMS']>2*a['longestPinchMS']
    assert all(f['pinchMS']>16.66 for f in b['frames'][9:21])
    assert all(f['pinchMS']==0 for f in b['frames'][24:])
