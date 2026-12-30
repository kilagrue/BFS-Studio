"""Split a hexahedral strip using shared planar cross sections."""
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'strain.bfsu').read_text())
p,u = model['points'],model['units']

def split(name, start, end, fraction):
    source = u.pop(name)
    for k in list(u):
        if u[k].get('flesh') == name:
            del u[k]
    a,b = [[source['points'][i] for i in ring] for ring in (start,end)]
    mid = [name+'Mid'+str(i) for i in range(4)]
    for key,v,w in zip(mid,a,b):
        p[key] = [x+(y-x)*fraction for x,y in zip(p[v],p[w])]
    # Keep the cut planar when the two end faces have different slopes.
    def diff(x,y):
        return [i-j for i,j in zip(x,y)]
    def dot(x,y):
        return sum(i*j for i,j in zip(x,y))
    o = p[mid[0]]
    x,y = (diff(p[k],o) for k in mid[1:3])
    normal = [x[i-2]*y[i-1]-x[i-1]*y[i-2] for i in range(3)]
    direction = diff(p[b[3]],p[a[3]])
    t = dot(normal,diff(o,p[a[3]]))/dot(normal,direction)
    if not 0 < t < 1:
        raise ValueError('cut leaves the parent cell')
    p[mid[3]] = [v+t*d for v,d in zip(p[a[3]],direction)]
    for label,ids in [(name,a+mid),(name+'Inner',mid+b)]:
        u[label] = dict(source,points=ids)
        if label != name:
            u[label]['under'] = name
        for face in ('0154','1265','2376','3047'):
            u[label+'Skin'+face] = dict(type='quad',flesh=label,
                                        points=[ids[int(i)] for i in face])

split("web",[0,3,7,4],[1,2,6,5],.35)
split('webPalm',[1,5,6,2],[0,4,7,3],.5)
(root/'refine.bfsu').write_text(json.dumps(model,indent=2))
(root/'refine.jsonl').write_text((root/'strain.jsonl').read_text().replace('strain.bfsu','refine.bfsu'))
