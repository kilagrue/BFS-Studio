import json, subprocess, sys, tempfile
from pathlib import Path

studio, cli, example = sys.argv[1:]
with tempfile.TemporaryDirectory() as root:
    out = Path(root) / 'edited.bfs4'
    subprocess.run([studio, '--roundtrip', example, str(out)], check=True, timeout=12)
    doc = json.loads(out.read_text())
    assert doc['model']['id']=='arm'
    assert doc['model']['flesh'][1]['profile']==[100,100,130,100,100]
    assert doc['model']['flesh'][1]['pins']==4
    commands=[
        dict(op='load', file=out.name),
        dict(op='apply',expectedRevision=doc['revision'],changes=[
            dict(id='lowerSurface',set={'color':'#6688ff'}),
            dict(id='upperVolume',set={'profile':[95,105,120,105,95],'pins':3})]),
        dict(op='save',file='out.bfs4'),
        dict(op='apply',expectedRevision=doc['revision']+1,changes=[
            dict(id='upperVolume',set={'profile':[100]})]),
        dict(op='inspect')]
    data=''.join(json.dumps(dict(apiVersion=1,requestId=f'r{i}',**cmd))+'\n' for i,cmd in enumerate(commands))
    result=subprocess.run([cli],input=data,cwd=root,text=True,capture_output=True,check=True)
    rows=[json.loads(line) for line in result.stdout.splitlines()]
    assert [r['ok'] for r in rows]==[True,True,True,False,True],rows
    final=json.loads((Path(root)/'out.bfs4').read_text())
    assert final['model']==rows[-1]['result']['model']
    assert final['model']['skins'][1]['color']=='#6688ff'
    subprocess.run([studio,'--reopen',str(Path(root)/'out.bfs4')],check=True,timeout=12)
