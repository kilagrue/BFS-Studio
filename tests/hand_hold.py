"""Initialization transaction and opt-in full hand replay verification."""
import json
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]/'examples'
binary = Path(sys.argv[1]).resolve()
load = dict(op='load',file='press.bfsu',revision=0)
start = dict(op='startPose',revision=1,controls={'slide':{'mm':3}})
step = dict(start,op='step',dt=1/60)
commands = [load,start,step,dict(start,revision=0),dict(start,controls=None),
            dict(start,controls={'slide':{'mm':15}}),step,start,step]
raw = subprocess.check_output([binary],cwd=root,text=True,
                              input=''.join(json.dumps(q)+'\n' for q in commands))
rows = list(map(json.loads,raw.splitlines()))
assert [x['ok'] for x in rows]==[True,True,True,False,False,False,True,True,True],rows[5].get('error')
assert rows[1]['result']['timeS']==0
assert rows[6]['result']['timeS']==2/60
assert rows[2]['result']==rows[8]['result']
assert rows[1]['result']['points']['p20'][2]<10

if len(sys.argv)>2:
    folder = Path(sys.argv[2])
    reports = []
    for mode in ('open','closed'):
        path = folder/mode
        raw = subprocess.check_output([binary],cwd=root,input=(path/'commands.jsonl').read_bytes())
        replies = list(map(json.loads,raw.splitlines()))
        assert replies==list(map(json.loads,(path/'results.jsonl').read_text().splitlines()))
        report = json.loads((path/'probe.json').read_text())
        assert not report['failedFrames'] and report['peakResidualMM']<=.00005
        assert len(report['frames'])==31
        assert abs(report['frames'][-1]['compressionMM'])<.01
        assert not report['frames'][-1]['pinchMS']
        reports.append(report)
    a,b = reports
    assert len(a['pinchRuns'])>1 and len(b['pinchRuns'])==1
    assert b['longestPinchMS']>300 and b['longestPinchMS']>2*a['longestPinchMS']
    assert all(x['nominalDeg']==y['nominalDeg'] for x,y in zip(a['frames'],b['frames']))
