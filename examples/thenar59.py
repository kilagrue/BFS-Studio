"""Extend the V58 thumb mound over the two wrist sections."""
import json
import sys
from pathlib import Path
from cover import cover


def rebuild(binary, model):
    units = model['units']
    if 'thenarWrist' in units or 'thenarBridge' not in units:
        raise ValueError('expected the V58 single hand')
    # The fit preserves planar faces. The distal ring of each layer is
    # simultaneously the attachment ring of its successor.
    model['points'].update(json.loads(Path(__file__).with_suffix('.json').read_text()))
    units['thenarWrist'] = dict(units['thenarL0C1'], bone='indexBone0', points=[
        'indexBone03', 'indexPad03', 'thenarL1P4', 'thenarL1P0',
        'wristL0P5', 'wristL0P7', 'heelPad', 'heelOuter'])
    units['thenarTaper'] = dict(units['thenarWrist'], under='thenarWrist', points=[
        'wristL0P5', 'wristL0P7', 'heelPad', 'heelOuter',
        'wristL1P5', 'wristL1P7', 'heelEndPad', 'heelEnd'])
    model['units'] = {k:v for k,v in units.items() if v['type'] not in ('triangle','quad')}
    return cover(binary, model)[0]


if __name__ == '__main__':
    output = rebuild(sys.argv[1], json.loads(Path(sys.argv[2]).read_text()))
    with Path(sys.argv[3]).open('x') as dest:
        json.dump(output, dest, indent=2)
