"""Turn captured driveChain controls into independent load/deform queries."""
import json
import sys
from pathlib import Path

def queries(model, rows):
    source = iter(rows)
    if not next(source)['ok']:
        raise ValueError('Source model failed to load')
    yield dict(op='load', revision=0, file=Path(model).name)
    for frame in source:
        if not frame['ok']:
            raise ValueError(frame['error'])
        yield dict(op='deform', controls=frame['result']['chain']['controls'])

if __name__=='__main__':
    for query in queries(sys.argv[1],map(json.loads,sys.stdin)):
        print(json.dumps(query))
