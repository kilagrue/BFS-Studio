"""Control one bone slider from measured fingertip compression."""
import json
from pathlib import Path
import subprocess
import sys
from motion_probe import analyze

root = Path(__file__).parent
groups = {side:[side+'indexCap'+str(i) for i in range(3)] for side in ('left','right')}


def thickness(points,side):
    # Difference of end and root centroids projected onto the slider axis.
    def center(keys):
        return sum(points[side+k][0] for k in keys)/len(keys)
    return (1 if side=='left' else -1)*(center(['indexCap2P'+str(j) for j in range(4)])
             -center(['indexBone3'+str(j) for j in (1,2,6,5)]))


def adjust(offset,compression,touch,target):
    delta = .7*(target-compression) if touch else .06
    return min(.68,max(-.25,offset+min(.06,max(-.06,delta))))


def run(binary,feedback=True,disturbance=.54):
    commands,rows,log = [],[],[]
    model = json.loads((root/'grip.bfsu').read_text())
    rest = sum(thickness(model['points'],s) for s in groups)
    with subprocess.Popen([Path(binary).resolve()],cwd=root,stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE,text=True) as process:
        def send(cmd):
            print(json.dumps(cmd),file=process.stdin,flush=True)
            row = json.loads(process.stdout.readline())
            if not row['ok'] or not row['result'].get('converged',True):
                raise ValueError(f"step {len(rows)} failed: {row.get('error')}")
            commands.append(cmd)
            rows.append(row)
            return row['result']
        send(dict(op='load',revision=0,file='grip.bfsu'))
        offset = 0
        for j in range(91):
            stroke = max(0,min(1.1,j*.06,(77-j)*.06))
            retreat = disturbance*max(0,min(1,(j-23)/12,(54-j)/12))
            hold = 19<=j<58
            if j>=58:
                offset = min(0,offset+.035) if offset<0 else max(0,offset-.035)
            elif not hold:
                offset = 0
            left,right = stroke+offset,stroke-retreat
            r = send(dict(op='step',revision=1,dt=1/60,contactToleranceMM=.00005,
                          controls=dict(left=dict(mm=left),right=dict(mm=right))))
            compression = rest-sum(thickness(r['points'],s) for s in groups)
            touch = any({e['a'],e['b']}=={'leftindexCap2','rightindexCap2'}
                        for e in r['fleshEvents'])
            log.append(dict(leftMM=left,rightMM=right,compressionMM=compression,
                            offsetMM=offset,hold=hold))
            if hold and feedback:
                offset = adjust(offset,compression,touch,.40)
        process.stdin.close()
    report = analyze(rows,groups)
    for f,l in zip(report['frames'],log):
        f.update(l)
    return commands,rows,report


if __name__=='__main__':
    folder = Path(sys.argv[2])
    folder.mkdir(parents=True,exist_ok=True)
    for mode in ('open','closed'):
        commands,rows,report = run(sys.argv[1],mode=='closed')
        (folder/(mode+'.jsonl')).write_text(''.join(json.dumps(c)+'\n' for c in commands))
        (folder/(mode+'.json')).write_text(json.dumps(report,allow_nan=False))
        (folder/(mode+'.points.json')).write_text(json.dumps([v['result']['points'] for v in rows[1:]]))
        print(mode,report['longestPairContactMS'],len(report['contactRuns']),report['peakResidualMM'])
