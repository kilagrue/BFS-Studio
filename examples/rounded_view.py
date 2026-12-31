"""Embed the renderer's two views and the matching fingertip motion probe."""
import base64
import json
import sys
from pathlib import Path

frames,report,out = map(Path,sys.argv[1:4])
data = json.loads(report.read_text())
if data['format']!='BFS-MotionProbe/1' or data['failedFrames']:
    raise ValueError('expected converged motion probe')
if len(sys.argv)>4:
    other = json.loads(Path(sys.argv[4]).read_text())
    if len(other['frames'])!=len(data['frames']) or other['failedFrames']:
        raise ValueError('invalid reference sequence')
    for a,b in zip(data['frames'],other['frames']):
        if a['timeS']!=b['timeS'] or a['nominalDeg']!=b['nominalDeg']:
            raise ValueError('different input motion')
        a['referenceMS'] = b['pinchMS']
    if 'pinchContinuity' in other:
        data['referencePinch'] = other['pinchContinuity']
        data['referenceDigits'] = other['digitContinuity']
    data['referenceLongestMS'] = other['longestPinchMS']
if len(sys.argv)>5:
    from gusset_probe import inspect_frames
    with Path(sys.argv[5]).open() as stream:
        seams = inspect_frames(stream, geometry=True)
    if len(seams)!=len(data['frames']):
        raise ValueError('gusset frame count mismatch')
    for f,seam in zip(data['frames'],seams):
        if f['timeS']!=seam['timeS'] or f['frame']!=seam['frame']:
            raise ValueError('gusset timeline mismatch')
        f['seam'] = seam
for view in ('back','palm'):
    images = sorted((frames/view).glob('*.png'))
    if [p.name for p in images]!=[f"{f['frame']:03}.png" for f in data['frames']]:
        raise ValueError('frame mismatch in '+view)
    for f,p in zip(data['frames'],images):
        f[view] = 'data:image/png;base64,'+base64.b64encode(p.read_bytes()).decode()
data['roll'] = json.loads(Path(__file__).with_name('dorsal.skin.json').read_text())['rollDeg']
template = Path(__file__).with_name('rounded_view.html.in').read_text()
out.write_text(template.replace('/*DATA*/',json.dumps(data,separators=(',',':')).replace('<','\\u003c')))
