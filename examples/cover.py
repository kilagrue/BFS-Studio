"""Apply a BFS-Units skin proposal and export a new model without altering the input."""
import json
from pathlib import Path
import subprocess
import sys


def cover(binary, model, patch=None):
    with subprocess.Popen([binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True) as process:
        def call(cmd):
            print(json.dumps(cmd), file=process.stdin, flush=True)
            reply = json.loads(process.stdout.readline())
            if not reply['ok']:
                raise ValueError(reply['error'])
            return reply['result']

        call(dict(op='create',revision=0,model=model))
        if patch is not None:
            call(patch)
        plan = call(dict(op='skinPlan'))
        if plan['missing']:
            call(plan['patch'])
        if call(dict(op='skinPlan'))['missing']:
            raise ValueError('incomplete skin patch')
        output = call(dict(op='export'))['model']
        process.stdin.close()
    return output,plan


if __name__=='__main__':
    result,plan = cover(Path(sys.argv[1]).resolve(),json.loads(Path(sys.argv[2]).read_text()))
    with Path(sys.argv[3]).open('x') as dest:
        json.dump(result,dest,indent=2)
    print('existing:',plan['covered'],'added:',plan['missing'])
