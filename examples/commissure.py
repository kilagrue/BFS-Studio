"""Two soft volumes sharing the entire first web-space interface."""
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'webbing.bfsu').read_text())
p,u = model['points'],model['units']
# Cross-section parallel to the index metacarpal side in both y planes.
p.update(webBase=[-41,0,-41.42307692],webEnd=[-23.07069233,0,-42.11266568],
         webRoot=[-37.74170757,5,-41.93554808],webTip=[-25.72978895,5,-42.39754495])
# Narrow the fixed thumb base away from the web without moving the pivot.
for key in set(u["thumbBone0"]["points"]+u["thumbPad0"]["points"]):
    x,y,z = p[key]
    a,b = p["thumbBone06"][0],p["thumbBone06"][2]
    depth = (a-x)*0.6691306063588582-(b-z)*0.7431448254773942
    p[key] = [x-.6*depth,y,z-.5402424266*depth]
for key in list(u):
    if key.startswith('web') or key=='indexPad0Skin0321':
        del u[key]
for name,host,ids in [
    ('web','thumbBone1',['thumbBone06','webBase','webEnd','thumbBone16',
                         'thumbPad17','webRoot','webTip','thumbPad16']),
    ('webPalm','indexBone0',['webBase','indexBone03','indexBone02','webEnd',
                             'webRoot','indexPad03','indexPad02','webTip'])]:
    u[name] = dict(type='softHex',points=ids,bone=host,density=1050,
                   material=dict(frequencyHz=18,dampingRatio=.8,cornerFloor=.18))
    for face in ('0321','4567','0154','2376'):
        u[name+'Skin'+face] = dict(type='quad',flesh=name,points=[ids[int(k)] for k in face])
(root/'commissure.bfsu').write_text(json.dumps(model,indent=2))
(root/'commissure.jsonl').write_text((root/'webbing.jsonl').read_text().replace('webbing.bfsu','commissure.bfsu'))
