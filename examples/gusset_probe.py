"""Inspect signed cell volumes independently of the pooled volume constraint."""
import json
from pathlib import Path
import sys


def determinant(points, cell):
    o,*v = [points[k] for k in cell['points']]
    (a,b,c),(d,e,f),(g,h,i) = [[x-y for x,y in zip(p,o)] for p in v]
    return a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g)


def inspect_frames(stream, geometry=False):
    model = json.loads(Path(__file__).with_name('gusset.bfsu').read_text())
    cells = {k:v for k,v in model['units'].items() if 'Gusset' in k and v['type']=='softTet'}
    faces = {k:v['points'] for k,v in model['units'].items() if v.get('flesh') in cells}
    rest = {k:determinant(model['points'],v) for k,v in cells.items()}
    rows = map(json.loads,stream)
    if not next(rows)['ok']:
        raise ValueError('model load failed')
    frames = []
    for row in rows:
        if not row['ok'] or not row['result']['converged']:
            raise ValueError(f'failed solve after {len(frames)} frames')
        r = row['result']
        if r.get('timeS')==0 and 'substeps' not in r:
            continue
        ratios = {k:determinant(r['points'],v)/rest[k] for k,v in cells.items()}
        low = min(ratios,key=ratios.get)
        high = max(ratios,key=ratios.get)
        pools = {k:abs(r['poolRelativeError'][k]) for k in cells if k.endswith('0')}
        worst = max(pools,key=pools.get)
        frame = dict(frame=len(frames)+1, minCell=low, minVolumeRatio=ratios[low],
                     maxCell=high, maxVolumeRatio=ratios[high], worstPool=worst,
                     poolError=pools[worst], inverted=[k for k,v in ratios.items() if v<=0],
                     minAreaRatio=min(r['skinAreas'][k]['areaRatio'] for k in faces))
        excess = {k:r['flesh'][k]['volumeLimitExcess'] for k in cells
                  if 'volumeLimitExcess' in r['flesh'][k]}
        if excess:
            frame['boundedCells'] = len(excess)
            frame['maxLimitExcess'] = max(excess.values())
        if 'timeS' in r:
            frame['timeS'] = r['timeS']
        if geometry:
            frame['faceRatios'] = [ratios[model['units'][k]['flesh']] for k in faces]
            frame['triangles'] = [[r['points'][p] for p in tri] for tri in faces.values()]
        frames.append(frame)
    if not frames:
        raise ValueError('no frames')
    return frames


if __name__=='__main__':
    print(json.dumps(inspect_frames(sys.stdin),indent=2))
