"""First web space from a dual-attached volume and shared thumb surface."""
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'rim.bfsu').read_text())
p,u = model['points'],model['units']
a,b,c,d = 'thumbBone06','thumbBone16','indexBone02','webBase'
e,f = 'thumbPad17','thumbPad16'
p[d] = [-37,0,-38]
for k,v in ((c,'webTip'),(d,'webRoot')):
    p[v] = [y+(x-z)*20/28 for x,y,z in zip(p[k],p[e],p[a])]
ids = [a,d,c,b,e,'webRoot','webTip',f]
u['web'] = dict(type='softHex',points=ids,bone='thumbBone1',secondBone='indexBone0',
                density=1050,material=dict(frequencyHz=18,dampingRatio=.8))
del u['thumbPad1Skin1']
for face in ('0321','4567','0154','1265','2376'):
    u['webSkin'+face] = dict(type='quad',flesh='web',points=[ids[int(i)] for i in face])
(root/'webbing.bfsu').write_text(json.dumps(model,indent=2))
(root/'webbing.jsonl').write_text((root/'rim.jsonl').read_text().replace('rim.bfsu','webbing.bfsu'))
