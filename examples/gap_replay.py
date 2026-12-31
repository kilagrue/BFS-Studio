"""Replay saved hand commands with an observational flesh pair probe."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from audit_replay import audit


def replay(binary,folder,pair):
    commands = list(map(json.loads,(folder/'commands.jsonl').read_text().splitlines()))
    for cmd in commands:
        if cmd['op'] in ('step','driveChain'):
            cmd['gapPair'] = pair
    stream = ''.join(json.dumps(c)+'\n' for c in commands)
    result = subprocess.check_output([binary.resolve()],cwd=Path(__file__).resolve().parent,
                                     text=True,input=stream)
    report = audit(folder,result.splitlines())
    if any(f.get('gapPair')!=pair for f in report['frames']):
        raise ValueError('probe missing in replay')
    return report


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary',type=Path)
    parser.add_argument('recording',type=Path)
    parser.add_argument('pair',nargs=2)
    args = parser.parse_args()
    json.dump(replay(args.binary,args.recording,args.pair),sys.stdout,allow_nan=False)
