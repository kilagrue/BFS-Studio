"""Validate the online tendon loop and compare against a recorded linear replay."""
import json
import math
from pathlib import Path
import sys

from hand_hold import adjust, compression, coupled_command, drive, pair, root
from ramp_pulls import ramp


def compare(folder, reference):
    def read(name):
        return list(map(json.loads,(folder/name).read_text().splitlines()))
    commands = read('commands.jsonl')
    results = read('results.jsonl')
    report = json.loads((folder/'probe.json').read_text())
    if (report.get('feedbackMode')!='closed' or reference.get('feedbackMode')
            or any(p['failedFrames'] or p.get('pullMode')!='linear'
                   or len(p['frames'])!=31 for p in (report,reference))):
        raise ValueError('expected complete closed and recorded linear runs')
    model = json.loads((root/'gusset.bfsu').read_text())
    baseline = compression(results[1]['result'],model)
    correction = 0.
    expected = []
    for i,(row,f,ref) in enumerate(zip(results[2:],report['frames'],reference['frames'],strict=True)):
        r = row['result']
        nominal = drive(i,0)[1]
        command = coupled_command(nominal,correction)
        command['gapPair'] = sorted(pair)
        expected.append(command)
        measured = compression(r,model)-baseline
        events = {e['substep']:e['stepSeconds'] for e in r['fleshEvents'] if {e['a'],e['b']}==pair}
        if (not r['converged'] or r['rigidEvents'] or r['boneContactSteps']
                or r['timeS']!=f['timeS'] or f['timeS']!=ref['timeS']
                or f['nominalDeg']!=nominal or ref['nominalDeg']!=nominal
                or not math.isclose(f['pinchMS'],sum(events.values())*1000,abs_tol=1e-8)
                or f['compressionMM']!=measured or f['correctionDeg']!=correction
                or r['gapSamples']!=f['gapSamples']):
            raise ValueError(f'inconsistent frame {i+1}')
        if 6<=i<21:
            if report.get('holdController')=='tracking':
                error = 1.45*(.105-measured) if events else .16
                change = nominal-drive(i+1,0)[1]+error
                correction = min(.95,max(-.35,correction+min(.17,max(-.17,change))))
            else:
                correction = adjust(correction,measured,bool(events))
        elif i>=22 and events:
            correction = max(-.35,correction-min(.12,4*max(0,measured)))
        else:
            correction -= max(-.16,min(.16,correction))
    if list(ramp(expected))!=commands[2:]:
        raise ValueError('feedback commands do not match previous measurements')

    def metrics(trace):
        frames = trace['frames']
        hold = frames[6:21]
        runs = trace['pinchContinuity']
        return dict(longestMS=runs['longestMS'],gapCount=len(runs['gaps']),gapMS=runs['gapMS'],
                    holdMAEMM=sum(abs(f['compressionMM']-.105) for f in hold)/len(hold),
                    peakCompressionMM=max(f['compressionMM'] for f in frames),
                    finalGapMM=frames[-1]['gapSamples'][-1]['gapMM'],
                    peakResidualMM=trace['peakResidualMM'],substeps=sum(f['substeps'] for f in frames))

    changes = [abs(a['correctionDeg']-b['correctionDeg'])
               for a,b in zip(report['frames'],reference['frames'])]
    return dict(recorded=metrics(reference),closed=metrics(report),
                changedTargets=sum(v>1e-9 for v in changes),
                peakChangeDeg=max(changes),peakChangeFrame=changes.index(max(changes))+1)


if __name__=='__main__':
    print(json.dumps(compare(Path(sys.argv[1]),json.loads(Path(sys.argv[2]).read_text())),
                     indent=2,allow_nan=False))
