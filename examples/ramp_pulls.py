"""Interpolate adjacent tendon targets in a BFS-Units JSONL motion."""
import json
import sys


def ramp(commands):
    prior = {}
    for cmd in commands:
        if cmd['op']=='driveChain':
            paths = {}
            for name,path in cmd.get('tendons',{}).items():
                paths[name] = dict(path)
                if name in prior and 'startPullMM' not in path:
                    paths[name]['startPullMM'] = prior[name]
            prior = {name:path['pullMM'] for name,path in paths.items()}
            if paths:
                cmd = dict(cmd,tendons=paths)
        elif cmd['op'] in ('load','startPose','resetMotion','step','drive'):
            prior = {}
        yield cmd


if __name__=='__main__':
    for command in ramp(map(json.loads,sys.stdin)):
        print(json.dumps(command,allow_nan=False))
