"""Rebuild the V56 thenar pad with shared palm faces, then regenerate skin."""
import json
from pathlib import Path
import sys
from cover import cover


def rebuild(binary, model):
    units = model['units']
    points = model['points']
    for name in list(units):
        if units[name]['type'] in ('triangle', 'quad'):
            del units[name]
    seams = {'thenarL0P3':'webPalmMid0', 'thenarL0P5':'webPalmMid1',
             'thenarL1P3':'indexBone03', 'thenarL1P5':'indexPad03'}
    for unit in units.values():
        if 'points' in unit:
            unit['points'] = [seams.get(p,p) for p in unit['points']]
    for name in seams:
        del points[name]
    units["thenarBridge"] = dict(units["thenarL0C1"], points=[
        "thumbBone07","thumbBone06","thumbPad06","thumbPad07",
        "webPalmMid0","webBase","webRoot","webPalmMid1"])
    points.update(json.loads(Path(__file__).with_suffix(".json").read_text()))
    return cover(binary, model)[0]


if __name__ == '__main__':
    result = rebuild(sys.argv[1], json.loads(Path(sys.argv[2]).read_text()))
    with Path(sys.argv[3]).open('x') as dest:
        json.dump(result, dest, indent=2)
