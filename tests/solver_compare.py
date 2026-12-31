"""Time two builds on identical inputs. Reject any output difference."""
import argparse
import json
from pathlib import Path
from statistics import median
import subprocess
import time


def measure(binary, folder, commands):
    start = time.perf_counter()
    raw = subprocess.check_output([binary], input=commands, cwd=folder)
    elapsed = time.perf_counter()-start
    rows = list(map(json.loads, raw.splitlines()))
    if len(rows)!=len(commands.splitlines()) or not all(row['ok'] for row in rows):
        raise ValueError(f'incomplete or failed simulation from {binary}')
    if any(not row['result'].get('converged',True) for row in rows):
        raise ValueError(f'unconverged simulation from {binary}')
    return elapsed,raw


def compare(args):
    folder = args.demo.resolve().parent
    lines = args.demo.read_bytes().splitlines(keepends=True)
    if args.frames is not None:
        if not 1 <= args.frames < len(lines):
            raise ValueError('frames must fit the sequence after load')
        lines = lines[:args.frames+1]
    if args.repeat < 1:
        raise ValueError('repeat must be positive')
    commands = b''.join(lines)
    binaries = [args.before.resolve(),args.after.resolve()]
    samples = [[],[]]
    reference = None
    for n in range(args.repeat):
        for i in ((0,1) if n%2==0 else (1,0)):
            elapsed,raw = measure(binaries[i], folder, commands)
            if reference is None:
                reference = raw
            elif raw != reference:
                for j,(left,right) in enumerate(zip(reference.splitlines(),raw.splitlines())):
                    if left!=right:
                        raise ValueError(f'output mismatch at response {j}')
                raise ValueError('output framing differs')
            samples[i].append(elapsed)
    old,new = map(median,samples)
    return dict(sequence=args.demo.name,frames=len(lines)-1,identical=True,
                beforeSeconds=samples[0],afterSeconds=samples[1],
                medianBefore=old,medianAfter=new,speedup=old/new)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('before','after','demo'):
        parser.add_argument(key,type=Path)
    parser.add_argument('--frames',type=int)
    parser.add_argument('--repeat',type=int,default=3)
    print(json.dumps(compare(parser.parse_args()),indent=2))
