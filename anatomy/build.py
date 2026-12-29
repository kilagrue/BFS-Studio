"""Convert BodyParts3D 4.0 IS-A OBJ archive to a rigid, hierarchical glTF."""
import hashlib
import json
from pathlib import Path
import re
import struct
import sys
import zipfile

import numpy as np

CREDIT = 'BodyParts3D, © The Database Center for Life Science licensed under CC Attribution 4.0 International'
OUT = Path(__file__).parent
src = zipfile.ZipFile(sys.argv[1])
parts = {}
for path in sorted(src.namelist()):
    match = re.search(r'/FJ(\d+)\.obj$', path)
    if not match:
        continue
    i = int(match[1])
    if not (1254 <= i <= 1281 or 3152 <= i <= 3395):
        continue
    raw = src.read(path)
    lines = raw.decode().splitlines()
    name = next(l.split(' : ')[1] for l in lines if l.startswith('# English name'))
    fma = next(l.split(' : ')[1] for l in lines if l.startswith('# Concept ID'))
    xyz = np.array([l.split()[1:] for l in lines if l.startswith('v ')],float)
    faces = np.array([[int(x.split('/')[0])-1 for x in l.split()[1:]]
                      for l in lines if l.startswith('f ')],int)
    assert faces.shape[1]==3 and faces.min()>=0 and faces.max()<len(xyz)
    parts[i] = (name,fma,xyz,faces,hashlib.sha256(raw).hexdigest())
assert len(parts)==270
floor = min(p[2][:,2].min() for p in parts.values())
def world(p):
    # Source mm: left, posterior, superior. glTF metres: left, up, anterior.
    return ((np.asarray(p)[..., [0,2,1]]-[0,floor,-80])*[1,1,-1])*.001

def center(i):
    p=parts[i][2]
    return (p.max(0)+p.min(0))*.5

nodes, joints, pivots, owners = [], {}, {}, {}
def joint(key,parent,p):
    origin=world(p)
    j=len(nodes)
    joints[key]=j
    pivots[key]=origin
    if parent:
        nodes[joints[parent]]['children'].append(j)
    nodes.append(dict(name=key,children=[],translation=(origin-pivots.get(parent,0)).tolist(),
                      extras=dict(parent=parent,pivotM=origin.tolist())))
    return key

joint('pelvis',None,[0,-79,811])
for i in (3152,3288,3393):
    owners[i]='pelvis'
# Each movable vertebra pivots near its inferior disc. C1 has no such disc.
spine=[3168,3165,3162,3159,3157,3156,3155,3154,3175,3174,3173,3171,
       3169,3166,3163,3160,3158,3172,3170,3167,3164,3161,3177,3176]
disks=sorted(range(3202,3225),key=lambda i:center(i)[2])
parent='pelvis'
for k,i in enumerate(spine):
    label=('L'+str(5-k) if k<5 else 'T'+str(17-k) if k<17 else 'C'+str(24-k))
    parent=joint(label,parent,center(disks[k]) if k<23 else [0,-68,1463])
    owners[i]=parent
    if k<23:
        owners[disks[k]]=parent
joint('head','C1',[0,-65,1479])
joint('jaw','head',[0,-100,1496])
owners[3201]='C3'
owners[3289]='jaw'
for i in (3153,3178,3290):
    owners[i]='T5'
ordinal='first second third fourth fifth sixth seventh eighth ninth tenth eleventh twelfth'.split()
for i,(name,*_) in parts.items():
    w=name.lower().split()
    if 'rib' in w or 'costal' in w:
        owners[i]='T'+str(ordinal.index(w[1])+1)
    if 'tooth' in w:
        owners[i]='jaw' if 'lower' in w else 'head'

def sphere(i,cutoff):
    p=parts[i][2]
    cap=p[(p[:,2]>p[:,2].max()-35)&(abs(p[:,0])<cutoff)]
    return np.linalg.lstsq(np.c_[2*cap,np.ones(len(cap))],(cap**2).sum(1),rcond=None)[0][:3]

# Estimated centres between near-contact end surfaces of adjacent phalanges.
def contact(i,j):
    a,b=parts[i][2],parts[j][2]
    dist=((a[:,None,:]-b[None,:,:])**2).sum(2)
    u,v=np.where(dist<=np.percentile(dist,1))
    return (a[u].mean(0)+b[v].mean(0))/2

for side,sign in [('L',1),('R',-1)]:
    left=side=='L'
    word='left' if left else 'right'
    names={v[0].lower():i for i,v in parts.items() if word in v[0].lower()}
    def ctrl(name,parent,p):
        return joint(name+'_'+side,parent,p)
    collar=ctrl('clavicle','T1',[15*sign,-140,1321])
    arm=ctrl('upperArm',collar,sphere(names[word+' humerus'],176))
    fore=ctrl('forearm',arm,[211*sign,-70,1040])
    hand=ctrl('hand',fore,[249*sign,-113,807])
    thigh=ctrl('thigh','pelvis',sphere(names[word+' femur'],91))
    shin=ctrl('shin',thigh,[76*sign,-79,373])
    foot=ctrl('foot',shin,[71*sign,-74,-4])
    for owner,words in [(collar,'clavicle scapula'),(arm,'humerus'),(fore,'ulna radius'),
                        (thigh,'femur patella'),(shin,'tibia fibula')]:
        for noun in words.split():
            owners[names[word+' '+noun]]=owner
    for n,i in names.items():
        if 'metacarpal' in n:
            owners[i]=hand
        if 'metatarsal' in n:
            owners[i]=foot
    for is_hand,digits in [(True,['thumb','index finger','middle finger','ring finger','little finger']),
                           (False,['big toe','second toe','third toe','fourth toe','little toe'])]:
        for idx,digit in enumerate(digits):
            base=ordinal[idx]+(' metacarpal' if is_hand else ' metatarsal')
            prev=names[word+' '+base+' bone']
            par=hand if is_hand else foot
            for segment in ['proximal','middle','distal']:
                if idx==0 and segment=='middle':
                    continue
                i=names[segment+' phalanx of '+word+' '+digit]
                par=ctrl(digit.replace(' ','_')+'_'+segment,par,contact(prev,i))
                owners[i]=par
                prev=i
    for i in parts:
        if (3256<=i<=3287 if left else 3360<=i<=3392) and i not in owners:
            if center(i)[2]<100:
                owners[i]=foot
            elif center(i)[2]<900:
                owners[i]=hand
    owners[3307 if left else 3308]=foot
for i in parts:
    if i not in owners:
        assert center(i)[2]>1400, parts[i][0]
        owners[i]='head'

binary=bytearray()
views,accessors,meshes,records=[],[],[],[]
def buffer(a,typ,kind):
    raw=a.tobytes()
    views.append(dict(buffer=0,byteOffset=len(binary),byteLength=len(raw)))
    binary.extend(raw)
    acc=dict(bufferView=len(views)-1,componentType=typ,count=len(a),type=kind)
    if kind=='VEC3':
        acc.update(min=a.min(0).tolist(),max=a.max(0).tolist())
    accessors.append(acc)
    return len(accessors)-1

palette={'bone':[0.83,0.72,0.54],'tooth':[0.96,0.94,0.84],
         'disc':[0.31,0.51,0.53],'cartilage':[0.48,0.67,0.67]}
materials=[dict(name=k,pbrMetallicRoughness=dict(baseColorFactor=v+[1],metallicFactor=0,
                                                roughnessFactor=.62),doubleSided=True)
           for k,v in palette.items()]
for i,(name,fma,p,f,digest) in sorted(parts.items()):
    j=owners[i]
    kind=('tooth' if i<1300 else 'disc' if 3202<=i<=3224 else
          'cartilage' if 'cartilage' in name else 'bone')
    key='FJ'+str(i)
    label=key+' '+name
    pos=world(p)-pivots[j]
    a,b,c=pos[f].transpose(1,0,2)
    face=np.cross(b-a,c-a)
    normals=np.zeros_like(pos)
    for col in f.T:
        np.add.at(normals,col,face)
    lengths=np.linalg.norm(normals,axis=1)
    normals[lengths==0]=[0,1,0]
    normals/=np.linalg.norm(normals,axis=1)[:,None]
    primitive=dict(attributes=dict(POSITION=buffer(pos.astype('<f4'),5126,'VEC3'),
                                   NORMAL=buffer(normals.astype('<f4'),5126,'VEC3')),
                   indices=buffer(f.astype('<u4').ravel(),5125,'SCALAR'),material=list(palette).index(kind))
    record=dict(id=key,name=name,fma=fma,kind=kind,joint=j,vertices=len(p),triangles=len(f),
                boundsMM=[p.min(0).tolist(),p.max(0).tolist()],sha256=digest)
    records.append(record)
    nodes[joints[j]]['children'].append(len(nodes))
    nodes.append(dict(name=label,mesh=len(meshes),extras=record))
    meshes.append(dict(name=label,primitives=[primitive]))
asset=dict(version='2.0',copyright=CREDIT,generator='BFS Studio anatomical atlas',
           extras=dict(source='https://doi.org/10.18908/lsdba.nbdc00837-000',license='https://creativecommons.org/licenses/by/4.0/'))
doc=dict(asset=asset,scene=0,scenes=[dict(nodes=[0])],nodes=nodes,meshes=meshes,
         buffers=[dict(byteLength=len(binary))],bufferViews=views,accessors=accessors,materials=materials)
meta=json.dumps(doc,separators=(',',':')).encode()
meta+=b' '*(-len(meta)%4)
glb=struct.pack('<4sIII4s',b'glTF',2,28+len(meta)+len(binary),len(meta),b'JSON')+meta+struct.pack('<I4s',len(binary),b'BIN\0')+binary
(OUT/'skeleton.glb').write_bytes(glb)
manifest=dict(asset=asset,sourceFloorMM=float(floor),joints={k:nodes[v]['extras'] for k,v in joints.items()},parts=records)
(OUT/'index.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False)+'\n')
print(len(nodes),len(meshes),len(joints),len(glb))
