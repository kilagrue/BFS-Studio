import collections,json,math,pathlib
out=pathlib.Path('../out/Origin')
doc=json.load(open(out/'origin.json'))
def audit(path):
 v=[];edges=collections.Counter();tri=0;parents=[]
 def root(i):
  while parents[i]!=i:
   parents[i]=parents[parents[i]];i=parents[i]
  return i
 for line in open(path):
  if line.startswith('v '):
   parents.append(len(v));v.append(tuple(map(float,line.split()[1:])))
  if line.startswith('f '):
   tri+=1
   a,b,c=[int(k)-1 for k in line.split()[1:]]
   for i,j in ((a,b),(b,c),(c,a)):
    edges[min(i,j),max(i,j)]+=1
    parents[root(i)]=root(j)
 assert all(math.isfinite(x) for p in v for x in p)
 return dict(vertices=len(v),faces=tri,components=len({root(i) for i in parents}),openEdges=sum(n==1 for n in edges.values()),nonManifold=sum(n>2 for n in edges.values()),height=max(p[1] for p in v)-min(p[1] for p in v))
report=dict(rigidParts=len(doc['bones']),fields=len(doc['flesh']))
for key,path in [('bones',out/'bones.obj'),('body',out/'body.obj'),('flex',pathlib.Path('../out/Origin/flex/body.obj'))]:
 report[key]=audit(path)
print(report)
json.dump(report,open(out/'report.json','w'),indent=2)
assert report['bones']['components']==len(doc['bones'])
assert report['body']['components']==report['flex']['components']==1
for key in ('body','bones','flex'):
 assert not report[key]['openEdges'] and not report[key]['nonManifold']
