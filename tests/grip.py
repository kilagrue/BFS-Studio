"""Feedback uses the preceding tissue sample, never the imposed disturbance."""
import sys
from pathlib import Path
import math

root = Path(__file__).resolve().parents[1]/'examples'
sys.path.insert(0,str(root))
from grip import run,adjust,groups

_,_,baseline = run(sys.argv[1],False)
assert len(baseline['contactRuns'])==2
for distance in (.54,.47):
    commands,rows,report = run(sys.argv[1],True,distance)
    assert len(report['contactRuns'])==1
    assert report['longestPairContactMS']>750
    assert report['peakResidualMM']<=.00005
    assert not report['failedFrames']
    frames = report['frames']
    for i,f in enumerate(frames):
        assert not f['boneSteps']
        for g in f['groups'].values():
            assert g['minQuality']>0 and g['volumeError']<1e-4
            assert g['strainExcess']<1e-4
        if distance==.54:
            assert f['rightMM']==baseline['frames'][i]['rightMM']
        if f['hold']:
            assert f['contactMS']>16.66
            if frames[i+1]['hold']:
                assert math.isclose(frames[i+1]['offsetMM'],
                    adjust(f['offsetMM'],f['compressionMM'],True,.4))
        if i:
            assert abs(f['offsetMM']-frames[i-1]['offsetMM'])<=.060001
    assert abs(frames[-1]['compressionMM'])<.001 and not frames[-1]['contacts']
    assert frames[-1]['leftMM']==frames[-1]['rightMM']==0
    for key,p in rows[1]['result']['points'].items():
        assert math.dist(p,rows[-1]['result']['points'][key])<.001
