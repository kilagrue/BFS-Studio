"""Close the side of each interphalangeal joint with a tetrahedral fan."""
import json
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'rounded.bfsu').read_text())
points,units = model['points'],model['units']


def signed(keys):
    o,*v = [points[k] for k in keys]
    (a,b,c),(d,e,f),(g,h,i) = [[x-y for x,y in zip(p,o)] for p in v]
    return a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g)


def pad(digit,side,n):
    name = digit+'Flank'+side+str(n)
    if name=='indexFlankLow3':
        name = 'indexSide'
    ids = units[name]['points']
    return (ids[:4],ids[4:]) if side=='High' else (ids[4:],ids[:4])


def bridge(digit,side,n):
    left,outer = pad(digit,side,n)
    right,end = pad(digit,side,n+1)
    pivot,A,B = left[2],left[1],right[0]
    assert pivot==right[3]
    a,b,c,d = outer[1],end[0],end[3],outer[2]
    for face in ({pivot,A,a,d},{pivot,B,b,c}):
        key, = [k for k,v in units.items() if v['type']=='quad' and set(v['points'])==face]
        del units[key]
    prefix = digit+'Gusset'+side+str(n)
    faces = {}
    for j,tri in enumerate(((A,B,a),(B,b,a),(a,b,d),(b,c,d))):
        ids = [pivot,*tri]
        if signed(ids)<0:
            ids[1],ids[2] = ids[2],ids[1]
        name = prefix+str(j)
        cell = dict(type='softTet',points=ids,bone=digit+'Bone'+str(n),
                    density=1050,material=dict(frequencyHz=18,dampingRatio=.8,volumeLimit=.45))
        if j==0:
            cell['secondBone'] = digit+'Bone'+str(n+1)
        else:
            cell.update(under=prefix+str(j-1),poolWithUnder=True)
        units[name] = cell
        for f in ('021','013','123','203'):
            keys = [ids[int(i)] for i in f]
            faces.setdefault(frozenset(keys),[]).append((name,keys))
    for entries in faces.values():
        name,keys = entries[0]
        if len(entries)==1 and (pivot not in keys or set(keys)=={pivot,c,d}):
            units[name+'Skin'+str(keys.index(pivot) if pivot in keys else 3)] = dict(
                type='triangle',flesh=name,points=keys)


for digit in ('thumb','index','middle','ring','little'):
    for side in ('Low','High'):
        for n in (1,2):
            bridge(digit,side,n)
(root/'gusset.bfsu').write_text(json.dumps(model,indent=2))
(root/'gusset_poses.jsonl').write_text((root/'rounded_poses.jsonl').read_text().replace('rounded.bfsu','gusset.bfsu'))
