"""Compare a ramped gusset hand replay with its recorded step targets."""
import json
from pathlib import Path
import sys
from hand_hold import compression, coupled_command, pair, pinch_diagnostics, root
from motion_probe import analyze


def report_for(folder,reference):
    def read(name):
        return list(map(json.loads,(folder/name).read_text().splitlines()))
    commands,rows = read('commands.jsonl'),read('results.jsonl')
    report = analyze(rows,json.loads((root/'rounded.probes.json').read_text()))
    if commands[0]['file']!='gusset.bfsu' or report['failedFrames'] or reference['failedFrames']:
        raise ValueError('expected converged gusset hand replay')
    model = json.loads((root/'gusset.bfsu').read_text())
    baseline = compression(rows[1]['result'],model)
    pinch_diagnostics(report)
    report.update(compressionBaselineMM=baseline,pullMode='linear',
                  pinchRuns=report['pinchContinuity']['spans'],
                  longestPinchMS=report['pinchContinuity']['longestMS'])
    previous = {}
    for cmd,row,f,old in zip(commands[2:],rows[2:],report['frames'],reference['frames'],strict=True):
        nominal,correction = old['nominalDeg'],old['correctionDeg']
        expected = coupled_command(nominal,correction)
        expected['gapPair'] = sorted(pair)
        for key,path in expected['tendons'].items():
            if key in previous:
                path['startPullMM'] = previous[key]
            previous[key] = path['pullMM']
        if cmd!=expected or f['timeS']!=old['timeS'] or old['pullMM']!=previous['axisB'] or old['indexPullMM']!=previous['indexFlexor']:
            raise ValueError(f"input mismatch at frame {f['frame']}")
        r = row['result']
        chain = r['chain']
        controls = chain['controls']
        forces = chain['lastStepTendons']
        samples = chain.get('pullSamplesMM',{}).get('axisB')
        if samples is None:
            if f['frame']!=1:
                raise ValueError('missing ramp samples')
            samples = [previous['axisB']]*chain['jointSteps']
        f.update(nominalDeg=nominal,correctionDeg=correction,pullSamplesMM=samples,
                 compressionMM=compression(r,model)-baseline,
                 pinchMS=sum(c['durationMS'] for c in f['contacts'] if set(c['cells'])==pair),
                 pullMM=previous['axisB'],tensionN=forces['axisB']['tensionN'],
                 actualDeg=controls['thumb1']['degB'],
                 indexDeg=[controls['index'+str(i)]['deg'] for i in (1,2,3)],
                 indexPullMM=previous['indexFlexor'],indexTensionN=forces['indexFlexor']['tensionN'],
                 indexTorqueNm=forces['indexFlexor']['torqueNm'])
    return report


if __name__=='__main__':
    result = report_for(Path(sys.argv[1]),json.loads(Path(sys.argv[2]).read_text()))
    print(json.dumps(result,allow_nan=False))
