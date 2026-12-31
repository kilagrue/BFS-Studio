"""Attach solver correction traces only to an exactly reproduced hand replay."""
import json
from pathlib import Path
import sys
from hand_hold import pinch_diagnostics
from motion_probe import analyze


def audit(folder,stream):
    rows = list(map(json.loads,stream))
    def legacy(row):
        if not row['ok']:
            raise ValueError(row['error'])
        return {k:v for k,v in row['result'].items()
                if k not in ('fleshCorrections','correctionEvents','gapSamples','gapPair')}
    with (folder/'results.jsonl').open() as original:
        for i,(old,new) in enumerate(zip(map(json.loads,original),rows,strict=True)):
            if legacy(old)!=legacy(new):
                raise ValueError(f'replay differs at response {i}')
    groups = json.loads(Path(__file__).with_name('rounded.probes.json').read_text())
    report = analyze(rows,groups)
    if 'correctionRuns' not in report or report['failedFrames']:
        raise ValueError('expected converged replay with correction events')
    pinch_diagnostics(report)
    saved = json.loads((folder/'probe.json').read_text())
    if saved['contactRuns']!=json.loads(json.dumps(report['contactRuns'])):
        raise ValueError('contact history mismatch')
    for target,frame in zip(saved['frames'],report['frames'],strict=True):
        if target['timeS']!=frame['timeS'] or target['frame']!=frame['frame']:
            raise ValueError('timeline mismatch')
        target.update(frame)
    saved.update({k:v for k,v in report.items() if k!='frames'})
    return saved


if __name__=='__main__':
    print(json.dumps(audit(Path(sys.argv[1]),sys.stdin),allow_nan=False))
