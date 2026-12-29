"""Write a static GLB directly from the freshly generated surface."""
import json,struct,pathlib,array,sys,math
out=pathlib.Path(sys.argv[1]) if len(sys.argv)>1 else pathlib.Path('../out/Origin')
assert sys.byteorder=='little'
vs=array.array('f');idx=array.array('I')
for line in open(out/'body.obj'):
 if line.startswith('v '):vs.extend(map(float,line.split()[1:]))
 elif line.startswith('f '):idx.extend(int(i)-1 for i in line.split()[1:])
normals=array.array('f',[0])*len(vs)
for i in range(0,len(idx),3):
 a,b,c=[x*3 for x in idx[i:i+3]]
 u=[vs[b+k]-vs[a+k] for k in range(3)]
 v=[vs[c+k]-vs[a+k] for k in range(3)]
 for k in range(3):
  l=(k+1)%3;m=(k+2)%3
  d=u[l]*v[m]-u[m]*v[l]
  for j in (a,b,c):normals[j+k]+=d
for i in range(0,len(vs),3):
 l=math.hypot(*normals[i:i+3])
 if l:
  for k in range(3):normals[i+k]/=l
 else:normals[i+1]=1
blob=vs.tobytes()+normals.tobytes()+idx.tobytes()
model=json.load(open(out/('pose.json' if len(sys.argv)>1 else 'origin.json')))
color=model['skin'][0]['color']
rgb=[(int(color[i:i+2],16)/255)**2.2 for i in (1,3,5)]
data=dict(asset=dict(version='2.0',generator='BFS Origin',copyright=model['source']),scene=0,scenes=[dict(nodes=[0])],nodes=[dict(mesh=0,name='Origin')],meshes=[dict(primitives=[dict(attributes=dict(POSITION=0,NORMAL=1),indices=2,material=0)])],materials=[dict(pbrMetallicRoughness=dict(baseColorFactor=rgb+[1],metallicFactor=0,roughnessFactor=.63))],buffers=[dict(byteLength=len(blob))],bufferViews=[],accessors=[])
for i,values in enumerate((vs,normals,idx)):
 data['bufferViews'].append(dict(buffer=0,byteOffset=i*len(vs)*4,byteLength=len(values)*4))
 data['accessors'].append(dict(bufferView=i,type='VEC3' if i<2 else 'SCALAR',componentType=5126 if i<2 else 5125,count=len(values)//3 if i<2 else len(values)))
data['accessors'][0].update(min=[min(vs[i::3]) for i in range(3)],max=[max(vs[i::3]) for i in range(3)])
js=json.dumps(data).encode();js+=b' '*(-len(js)%4)
(out/'Origin.glb').write_bytes(struct.pack('<4sIII4s',b'glTF',2,28+len(js)+len(blob),len(js),b'JSON')+js+struct.pack('<I4s',len(blob),b'BIN\0')+blob)
