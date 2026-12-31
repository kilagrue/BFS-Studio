"""Apply a revision-checked mirror proposal and export its compiled model."""
import argparse
import json
from pathlib import Path
import subprocess


def mirror(binary,model,axis,plane=0,prefix=None):
    request = dict(op='mirrorPlan',axis=axis,planeMM=plane)
    if prefix is not None:
        request['prefix'] = prefix
    with subprocess.Popen([Path(binary).resolve()],stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE,text=True) as engine:
        def send(command):
            print(json.dumps(command,allow_nan=False),file=engine.stdin,flush=True)
            reply = json.loads(engine.stdout.readline())
            if not reply['ok']:
                raise ValueError(reply['error'])
            return reply['result']
        before = send(dict(op='create',revision=0,model=model))
        plan = send(request)
        after = send(plan['patch'])
        output = send(dict(op='export'))['model']
        engine.stdin.close()
    return output,before,after


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('binary')
    cli.add_argument('source',type=Path)
    cli.add_argument('destination',type=Path)
    cli.add_argument('--axis',required=True,choices=['x','y','z'])
    cli.add_argument('--plane',type=float,default=0)
    cli.add_argument('--prefix')
    args = cli.parse_args()
    output,before,after = mirror(args.binary,json.loads(args.source.read_text()),
                                 args.axis,args.plane,args.prefix)
    with args.destination.open('x') as dest:
        json.dump(output,dest,indent=2)
    print(json.dumps(dict(before=before,after=after)))
