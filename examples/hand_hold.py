"""Closed-loop opposition on the whole rounded hand, using prescribed joints."""
import json
import math
from pathlib import Path
import subprocess
import sys
from motion_probe import analyze, continuity

root = Path(__file__).parent
model = json.loads((root/'rounded.bfsu').read_text())
seed = json.loads((root/'pinch_seed.json').read_text())
pair = {'indexSide','thumbPad3'}


def pinch_diagnostics(report):
    # A change of contacting cell can leave the two digits in contact.
    if 'correctionRuns' in report:
        report['pinchCorrections'] = continuity(
            r for r in report['correctionRuns'] if set(r['cells'])==pair)
    runs = report['contactRuns']
    report['pinchContinuity'] = continuity(r for r in runs if set(r['cells'])==pair)
    report['digitContinuity'] = continuity(
        r for r in runs if any(k.startswith('thumb') for k in r['cells'])
        and any(k.startswith('index') for k in r['cells']))


def compression(r, model=model):
    # Project the tissue displacement onto the index-side normal.
    normal = [row[2] for row in r['frames']['indexBone3']['matrix'][:3]]
    def delta(key,bone):
        mat = r['frames'][bone]['matrix']
        rest = model['points'][key]+[1]
        goal = [sum(a*b for a,b in zip(row,rest)) for row in mat[:3]]
        return sum(n*(x-y) for n,x,y in zip(normal,r['points'][key],goal))
    return max(delta(k,'indexBone3') for k in model['units']['indexSide']['points'][:4])-delta('thumbPad36','thumbBone3')


def drive(j,correction):
    closure = max(0,min(1,j/6,(28-j)/6))
    disturbance = max(0,min(1,(j-9)/5,(20-j)/5))
    nominal = 1.25*closure-.70*disturbance
    controls = {k:dict(v) for k,v in seed.items()}
    controls['thumb1']['degB'] += nominal+correction
    controls['index3']['deg'] += .15*closure
    return controls,nominal


def adjust(correction,measured,touch):
    delta = 2.5*(.105-measured) if touch else .16
    return max(-.35,min(.95,correction+max(-.17,min(.17,delta))))


# Static equilibrium maps a desired angle to a pull command. The engine
# integrates both thumb axes with inertia, damping and tissue reactions.
def tendon_command(nominal,correction):
    arm,stiffness,spring = 6.,10.,.10
    joint = dict(minDeg=0,maxDeg=60,springNmPerRad=spring,dampingNmsPerRad=.008)
    paths = {}
    for part,delta in [('A',0.),('B',nominal+correction)]:
        angle = math.radians(seed['thumb1']['deg'+part]+delta)
        pull = angle*(arm+1000*spring/(arm*stiffness))
        paths['axis'+part] = dict(momentArmsMM={'thumb1.'+part:arm},
                                  stiffnessNPerMM=stiffness,pullMM=pull)
    return dict(op='driveChain',revision=1,dt=1/60,inertiaMode='solid',
                stiffnessNPerMM={},joints=dict(thumb1=dict(order='AB',A=joint,B=joint)),
                tendons=paths,rigidCollision=True,fleshFeedback=True,contactToleranceMM=.00005)


def coupled_command(nominal,correction):
    cmd = tendon_command(nominal,correction)
    # One flexor crosses all three hinges. Balance each passive spring at
    # the seed angles against a common preload so switching drives is smooth.
    arms = dict(index1=5.,index2=4.,index3=3.)
    preload,stiffness = 9.,6.
    excursion = 0.
    for name,arm in arms.items():
        angle = math.radians(seed[name]['deg'])
        excursion += arm*angle
        cmd['joints'][name] = dict(minDeg=0,maxDeg=110,
            springNmPerRad=.001*preload*arm/angle,dampingNmsPerRad=.003)
    cmd['tendons']['indexFlexor'] = dict(momentArmsMM=arms,stiffnessNPerMM=stiffness,
        pullMM=excursion+preload/stiffness+.04*nominal+.02*correction)
    return cmd


def track_hold(correction,measured,touch,nominal,next_nominal):
    """Maintain closure during hold under a changing nominal drive."""
    error = 1.45*(.105-measured) if touch else .16
    delta = nominal-next_nominal+error
    return max(-.35,min(.95,correction+max(-.17,min(.17,delta))))


def simulate(binary,folder,feedback,tendon=False,coupled=False,model_file='rounded.bfsu',linear=False,tracking=False):
    previous = {}
    if linear and not coupled:
        raise ValueError('linear mode requires coupled tendons')
    tendon = tendon or coupled
    folder.mkdir(parents=True,exist_ok=True)
    log,rows = [],[]
    correction = 0
    with subprocess.Popen([Path(binary).resolve()],cwd=root,stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE,text=True) as process, \
         (folder/'commands.jsonl').open('w') as commands, (folder/'results.jsonl').open('w') as results:
        def send(cmd,record=True):
            line = json.dumps(cmd)
            print(line,file=process.stdin,flush=True)
            if record:
                print(line,file=commands,flush=True)
            row = json.loads(process.stdout.readline())
            if not row['ok'] or not row['result'].get('converged',True):
                raise ValueError(f"step {len(rows)} failed: {row.get('error')}")
            return row
        load = send(dict(op='load',revision=0,file=model_file))
        print(json.dumps(load),file=results)
        start = send(dict(op='startPose',revision=1,controls=seed))
        active_model = json.loads((root/model_file).read_text())
        baseline = compression(start['result'],active_model) if model_file=='gusset.bfsu' else 0.
        rows.append(start)
        print(json.dumps(start),file=results,flush=True)
        for j in range(31):
            c,nominal = drive(j,correction)
            if tendon:
                cmd = (coupled_command if coupled else tendon_command)(nominal,correction)
                if linear:
                    cmd['gapPair'] = sorted(pair)
                    for key,path in cmd['tendons'].items():
                        if key in previous:
                            path['startPullMM'] = previous[key]
                        previous[key] = path['pullMM']
                row = send(cmd)
            else:
                if send(dict(op='rigidContacts',controls=c),False)['result']['contacts']:
                    raise ValueError(f'rigid overlap at frame {j+1}')
                row = send(dict(op='step',revision=1,dt=1/60,contactToleranceMM=.00005,controls=c))
            rows.append(row)
            print(json.dumps(row),file=results,flush=True)
            r = row['result']
            steps = {e['substep']:e['stepSeconds'] for e in r['fleshEvents'] if {e['a'],e['b']}==pair}
            measured = compression(r,active_model)-baseline
            ms = sum(steps.values())*1000
            log.append(dict(correctionDeg=correction,nominalDeg=nominal,
                            compressionMM=measured,pinchMS=ms))
            if tendon:
                chain = r['chain']
                log[-1].update(pullMM=cmd['tendons']['axisB']['pullMM'],
                               tensionN=chain['lastStepTendons']['axisB']['tensionN'],
                               actualDeg=chain['controls']['thumb1']['degB'])
            if coupled:
                if linear:
                    log[-1]['pullSamplesMM'] = (chain['pullSamplesMM']['axisB'] if j else
                                                [previous['axisB']]*chain['jointSteps'])
                flex = chain['lastStepTendons']['indexFlexor']
                log[-1].update(indexDeg=[chain['controls'][k]['deg'] for k in ('index1','index2','index3')],
                               indexPullMM=cmd['tendons']['indexFlexor']['pullMM'],
                               indexTensionN=flex['tensionN'],indexTorqueNm=flex['torqueNm'])
            print(j+1,round(nominal,3),round(correction,3),round(measured,4),round(ms,3),flush=True)
            if feedback and 6<=j<21:
                if tracking:
                    correction = track_hold(correction,measured,bool(steps),nominal,drive(j+1,0)[1])
                else:
                    correction = adjust(correction,measured,bool(steps))
            elif tendon and feedback and j>=22 and steps:
                limit = .12 if coupled else .35
                correction = max(-.35,correction-min(limit,4*max(0,measured)))
            else:
                correction -= max(-.16,min(.16,correction))
        process.stdin.close()
    report = analyze(rows,json.loads((root/'rounded.probes.json').read_text()))
    pinch_diagnostics(report)
    if linear:
        report['holdController'] = 'tracking' if tracking else 'legacy'
        report.update(pullMode='linear', feedbackMode='closed' if feedback else 'open')
    report["compressionBaselineMM"] = baseline
    for frame,entry in zip(report['frames'],log):
        frame.update(entry)
    runs = [v for v in report['contactRuns'] if set(v['cells'])==pair]
    report['pinchRuns'] = runs
    report['longestPinchMS'] = max((v['durationMS'] for v in runs),default=0)
    (folder/'probe.json').write_text(json.dumps(report,allow_nan=False))


if __name__=='__main__':
    if sys.argv[3] not in ('open','closed'):
        raise ValueError('expected open or closed')
    mode = sys.argv[4:]
    if mode not in ([],['--tendon'],['--coupled'],['--gusset'],['--linear'],['--tracking']):
        raise ValueError('invalid hand drive mode')
    tracking = mode==['--tracking']
    if tracking and sys.argv[3]!='closed':
        raise ValueError('tracking requires closed feedback')
    linear = tracking or mode==['--linear']
    gusset = linear or mode==['--gusset']
    simulate(sys.argv[1],Path(sys.argv[2])/sys.argv[3],sys.argv[3]=='closed',
             tendon=mode==['--tendon'],coupled=gusset or mode==['--coupled'],
             model_file='gusset.bfsu' if gusset else 'rounded.bfsu',
             linear=linear,tracking=tracking)
