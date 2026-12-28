import json, math, os, subprocess, sys, tempfile
from pathlib import Path

examples = Path(__file__).resolve().parents[1] / 'examples'
model = json.loads((examples / 'ai-create.json').read_text())['model']
os.environ.pop('DISPLAY', None)
os.environ.pop('WAYLAND_DISPLAY', None)

def batch(directory, commands):
    requests = [dict(apiVersion=1, requestId=f'r{i}', **params)
                for i, params in enumerate(commands)]
    requests += [requests[0], dict(requests[0], op='inspect')]
    data = 'broken\n' + ''.join(json.dumps(r)+'\n' for r in requests)
    out = subprocess.run([sys.argv[1]], cwd=directory, input=data, text=True,
                         capture_output=True, check=True, timeout=15)
    rows = [json.loads(line) for line in out.stdout.splitlines()]
    assert rows.pop(0)['error']['code'] == 'JSON'
    assert len(rows) == len(requests)
    assert rows.pop()['error']['code'] == 'CONFLICT'
    assert rows.pop() == rows[0]
    return rows

def apply(*changes, rev=1):
    return dict(op='apply', expectedRevision=rev,
                changes=[{'id': key, 'set': values} for key, values in changes])

with tempfile.TemporaryDirectory() as folder:
    edit = ('lower', {'bendDeg': 55})
    rows = batch(folder, [
        dict(op='create', model=model),
        apply(edit, ('upperVolume', {'radius': 1.21})),
        apply(('upper', {'parent':'lower'})),
        apply(('upperSurface', {'flesh':'missing'})),
        apply(edit, rev=0),
        dict(op='inspect'),
        apply(edit, ('lowerSurface', {'color':'#ff8866'})),
        dict(op='inspect'),
        dict(op='save', file='arm.bfs4'),
        dict(op='export', file='arm.obj'),
        dict(op='export', file='arm.bfs'),
        dict(op='save', file='../other.bfs4'),
        dict(op='save', file='arm.bfs4'),
        dict(op='validate', model=model),
        dict(op='capabilities')
    ])
    assert [r['error']['code'] for r in rows[1:5]] == ['RANGE','CYCLE','REFERENCE','STALE']
    assert rows[5]['result']['model'] == model and rows[5]['revision']==1
    assert rows[6]['revision']==2
    state = rows[7]['result']
    model['bones'][1]['bendDeg']=55
    model['skins'][1]['color']='#ff8866'
    assert state['model']==model
    a,b=state['joints']
    assert a['end']==b['start'] and math.isclose(math.dist(b['start'],b['end']),2.6,rel_tol=1e-5)
    assert all(r['ok'] for r in rows[8:11])
    assert rows[11]['error']['code']=='FILE' and rows[12]['error']['code']=='EXISTS'
    assert rows[13]['revision']==2 and rows[13]['ok'] and rows[14]['ok']
    assert (Path(folder)/'arm.obj').read_text().count('\nf ')==state['triangles']
    loaded=batch(folder,[dict(op='load',file='arm.bfs4'),dict(op='inspect'),
                         dict(op='load',file='arm.bfs')])
    assert loaded[1]['revision']==2 and loaded[1]['result']==state
    assert loaded[2]['result']['bounds']==state['bounds']

with tempfile.TemporaryDirectory() as folder:
    rows = batch(folder, [
        dict(op='create', model=model),
        dict(op='render', file='a.png', options=dict(width=321,height=256)),
        dict(op='render', file='bad.png', options=dict(width=2049)),
        dict(op='render', file='bad.obj'),
        dict(op='render', file='a.png'),
        dict(op='inspect'),
        apply(('lower', {'bendDeg': 0})),
        dict(op='render', file='b.png', options=dict(width=321,height=256)),
    ])
    assert rows[1]['ok'] and rows[1]['revision']==1
    assert [r['error']['code'] for r in rows[2:5]]==['RANGE','FILE','EXISTS']
    assert rows[5]['result']['model']==model and rows[5]['revision']==1
    a=(Path(folder)/'a.png').read_bytes()
    assert a.startswith(b'\x89PNG') and a[16:24]==bytes.fromhex('0000014100000100')
    assert rows[-1]['revision']==2 and a!=(Path(folder)/'b.png').read_bytes()
