"""Original millimetre-space body authored from a blank BFS document."""
import json,math,pathlib
out=pathlib.Path('../out/Origin')
out.mkdir(parents=True,exist_ok=True)
model=json.load(open('blank.json'))
assert not any(model.values())
atlas=json.load(open('../anatomy/index.json'))
model.update(units='mm',source=atlas['asset']['copyright'],license=atlas['asset']['extras'],volume='body')
bones={};f=model['flesh']
def joint(key):
 return [round(x*1000,2) for x in atlas['joints'][key]['pivotM']]
def part(a,b,r,k=4,end=1,cut=False):
 return dict(a=a,b=b,radius=[r]*3 if isinstance(r,(float,int)) else r,blend=k,end=end,cut=cut)
def bone(key,parent,pivot):
 assert parent in bones or parent==None
 bones[key]=dict(id=key,parent=parent,pivot=pivot,solid=[])
 model['bones'].append(bones[key])
def rigid(key,a,b,r,k=4,end=1,cut=False):
 bones[key]['solid'].append(part(a,b,r,k,end,cut))
def meat(key,a,b,r,k=18,end=1,cut=False):
 assert key in bones
 f.append(dict(bone=key,stiffness=52,damping=32,**part(a,b,r,k,end,cut)))
def ball(key,a,r,k=18,cut=False):meat(key,a,a,r,k,1,cut)
def row(key,path,solid=False):
 for a,b in zip(path,path[1:]):
  (rigid if solid else meat)(key,a[:3],b[:3],a[3],3 if solid else 9,b[3]/a[3])
bone('pelvis',None,joint('pelvis'))
rigid('pelvis',[0,960,-38],[0,878,-41],[44,32,30])
for s in [-1,1]:
 rigid('pelvis',[s*48,962,-41],[s*88,899,-9],[45,43,24],12)
 rigid('pelvis',[s*80,896,0],[s*56,837,-17],19)
 rigid('pelvis',[s*56,837,-17],[0,852,53],10)
 rigid('pelvis',[s*87,889,2],[0,852,53],13)
prev='pelvis'
for name in list(atlas['joints'])[1:25]:
 p=joint(name);p[0]=0
 bone(name,prev,p);prev=name
 x,y,z=p;w=20 if y<1150 else 15 if y<1425 else 10
 rigid(name,p,[0,y+9,z],[w,7,w])
 rigid(name,[-w*1.55,y,z-13],[w*1.55,y,z-13],6)
 rigid(name,[0,y,z-9],[0,y-6,z-35],6)
 if name.startswith('T'):
  i=int(name[1:]);width=[0,72,95,111,121,127,131,131,127,119,110,96,77][i]
  for s in [-1,1]:
   tag='rib'+str(i)+('L' if s>0 else 'R');bone(tag,name,p)
   arc=[]
   for j in range(15 if i<11 else 10):
    t=j*math.pi/15
    arc.append([s*(13+width*math.sin(t)),y-38*j/14-12*math.sin(t),z+16-(64 if i>2 else 44)*math.cos(t),5.1])
   row(tag,arc,True)
bone('sternum','T2',[0,1390,60]);rigid('sternum',[0,1389,59],[0,1235,85],[13,10,7])
bone('head','C1',joint('head'));rigid('head',[0,1623,-6],[0,1627,-6],[73,82,83])
rigid('head',[0,1584,41],[0,1542,47],[52,26,33])
for s in [-1,1]:
 rigid('head',[s*29,1586,77],[s*29,1586,77],[21,19,28],4,1,True)
rigid('head',[0,1563,77],[0,1554,77],10,3,1,True)
bone('jaw','head',joint('jaw'))
for s in [-1,1]:
 row('jaw',[[s*51,1566,11,9],[s*45,1521,16,11],[s*28,1512,55,10],[0,1512,68,12]],True)
# Torso loft, pelvis, paired muscle masses
ball('pelvis',[0,913,0],[137,108,93],30)
meat('L5',[0,958,0],[0,1086,4],[111,80,80],46,.91)
meat('L2',[0,1084,5],[0,1284,0],[108,69,75],42,1.36)
ball('T5',[0,1322,0],[160,101,101],40)
meat('C7',[0,1410,-2],[0,1533,2],[53,51,54],36,.9)
for s in [-1,1]:
 ball('pelvis',[s*64,903,-51],[73,96,61],25)
 meat('T1',[s*26,1425,-15],[s*147,1385,-9],[45,39,52],26)
 meat('T6',[s*40,1319,75],[s*102,1325,60],[40,43,30],19)
 meat('T5',[s*39,1376,68],[s*125,1383,42],10,15)
 meat('T6',[s*88,1324,-50],[s*77,1193,-46],[58,64,49],25,.7)
 for i in range(3):ball('L1',[s*32,1236-i*54,87-7*i],[34,32,8],11)
ball('L4',[0,1043,78],[6,9,7],3,True)
# Head volumes and shallow anatomical recesses
ball('head',[0,1621,-4],[79,92,89],19)
meat('head',[0,1598,30],[0,1547,32],[68,54,57],17,.82)
meat('jaw',[0,1543,32],[0,1515,55],[47,36,42],14,.61)
for s in [-1,1]:
 ball('head',[s*76,1579,0],[13,26,15],6)
 ball('head',[s*83,1580,7],[7,15,10],3,True)
 ball('head',[s*29,1586,82],[23,10,12],6,True)
 ball('head',[s*29,1584,76],[16,6,7],5)
 meat('head',[s*12,1600,85],[s*46,1597,74],[8,5,7],7)
meat('head',[0,1593,81],[0,1558,98],[8,9,9],6)
ball('head',[0,1558,94],[13,7,9],3)
ball('jaw',[0,1536,82],[19,5,5],3)
ball('jaw',[0,1535,86],[18,1.8,5],1,True)
for s,suffix in [(1,'_L'),(-1,'_R')]:
 def pt(x,y,z):return [s*x,y,z]
 def add(name,parent,pivot):
  key=name+suffix;bone(key,parent,pivot);return key
 def length(name,child):
  return math.dist(joint(name+suffix),joint(child+suffix))
 def reach(p,l,angle):
  t=math.radians(angle)
  return [p[0]+s*l*math.cos(t),p[1]-l*math.sin(t),p[2]]
 c=pt(17,1390,63);shoulder=pt(164,1384,-4)
 elbow=reach(shoulder,length('upperArm','forearm'),30)
 wrist=reach(elbow,length('forearm','hand'),26)
 clav=add('clavicle','T1',c);rigid(clav,c,shoulder,9)
 scap=add('scapula','T3',shoulder)
 rigid(scap,pt(91,1356,-72),pt(104,1259,-71),[35,22,10],4,.27)
 rigid(scap,pt(91,1360,-69),shoulder,12)
 upper=add('upperArm',clav,shoulder);lower=add('forearm',upper,elbow)
 rigid(upper,shoulder,elbow,13);rigid(upper,shoulder,shoulder,21)
 rigid(upper,elbow,elbow,[19,18,26])
 rigid(lower,elbow,wrist,9)
 radius=add('radius',lower,elbow)
 rigid(radius,[*elbow[:2],10],[*wrist[:2],13],9,3,1.35)
 hand=add('hand',lower,wrist)
 palm=reach(wrist,57,39)
 rigid(hand,wrist,palm,[16,16,20])
 meat(upper,shoulder,elbow,51,24,.64)
 meat(upper,shoulder,reach(shoulder,65,30),54,18,.86)
 meat(upper,reach(shoulder,95,30),reach(shoulder,209,30),39,14,.86)
 meat(lower,elbow,reach(elbow,82,26),34,17,1.12)
 meat(lower,reach(elbow,67,26),wrist,34,16,.61)
 meat(hand,wrist,palm,[23,23,28],9,1.16)
 for i,(name,size) in enumerate(zip(['index','middle','ring','little'],[79,87,80,63])):
  start=reach(wrist,81-abs(i-1)*3,42)
  spread=(1.5-i)*18
  start[0]-=s*spread*.53;start[1]-=spread*.58;start[2]=spread*.61
  rigid(hand,palm,start,6)
  meat(hand,palm,start,13,7)
  parent=hand
  for j,label in enumerate(['proximal','middle','distal']):
   end=reach(start,size*[.45,.31,.24][j],51+j*11)
   end[2]+=(1.5-i)*1.5;end[0]-=s*(1.5-i)*2.2;end[1]-=(1.5-i)*1.7
   k=add(name+'_finger_'+label,parent,start)
   rigid(k,start,end,4);meat(k,start,end,7.5-j*.5,2)
   parent=k;start=end
 start=reach(wrist,24,39);start[2]=13;start[0]-=s*7;start[1]-=8
 for j,label in enumerate(['proximal','distal']):
  end=reach(start,42-j*9,95+j*8);end[2]+=17-6*j
  k=add('thumb_'+label,hand if not j else parent,start)
  rigid(k,start,end,5);meat(k,start,end,12-j*3,5)
  parent=k;start=end
 hip=pt(81,896,0);knee=pt(97,896-round(length('thigh','shin')),11)
 ankle=pt(126,knee[1]-round(length('shin','foot')),-15)
 thigh=add('thigh','pelvis',hip);shin=add('shin',thigh,knee);foot=add('foot',shin,ankle)
 row(thigh,[hip+[21],pt(112,862,-4)+[18],pt(102,680,-8)+[14],knee+[24]],True)
 rigid(thigh,knee,knee,[29,21,26])
 cap=add('patella',thigh,knee);rigid(cap,pt(97,knee[1],42),pt(97,knee[1],42),[17,21,9])
 rigid(shin,knee,ankle,17,5,.69);rigid(shin,knee,knee,[27,15,22])
 fib=add('fibula',shin,knee)
 rigid(fib,pt(122,knee[1]-15,1),pt(145,ankle[1]-10,-17),6)
 rigid(foot,ankle,pt(135,27,-42),20)
 rigid(foot,ankle,pt(147,26,101),[19,12,14])
 # Convex masses around the fixed long bones.
 meat(thigh,hip,pt(94,734,1),[72,82,81],32,.95)
 meat(thigh,pt(94,752,1),knee,[65,68,74],12,.66)
 meat(thigh,pt(103,768,40),pt(97,547,44),[45,54,42],14,.55)
 ball(thigh,pt(97,knee[1],15),[43,51,48],19)
 meat(shin,knee,pt(113,319,-17),[40,44,46],18,1.14)
 meat(shin,pt(113,322,-17),ankle,[44,59,50],15,.58)
 meat(shin,pt(110,383,-38),pt(116,271,-42),[41,45,41],16,.83)
 ball(foot,ankle,[31,34,35],13)
 meat(foot,pt(126,34,-35),pt(143,28,95),[34,32,37],13,1.01)
 meat(foot,ankle,pt(147,34,77),[29,31,33],14)
 for i,name in enumerate(['big','second','third','fourth','little']):
  start=pt(111+i*18,23,106-i*3);parent=foot
  rigid(foot,pt(138,34,25),start,6)
  meat(foot,pt(142,32,80),start,17,5)
  labels=['proximal','distal'] if i==0 else ['proximal','middle','distal']
  for label in labels:
   k=add(name+'_toe_'+label,parent,start)
   end=[start[0]+s*3,17,start[2]+(58-i*5)/len(labels)]
   rigid(k,start,end,4);meat(k,start,end,13 if i==0 else 9.5,3)
   parent=k;start=end
model['pose']={}
model['skin'].append(dict(flesh='body',color='#68adc4'))
json.dump(model,open(out/'origin.json','w'),indent=1)
model['pose']={'forearm_L':[0,0,89],'head':[0,12,0]}
json.dump(model,open(out/'flex.json','w'),indent=1)
(out/'Contact').mkdir(exist_ok=True)
for name,pose in [('pose',{'upperArm_L':[0,0,-53],'upperArm_R':[0,0,53]}),
                  ('stress',{'upperArm_L':[0,0,-62]})]:
 model['pose']=pose
 json.dump(model,open(out/'Contact'/(name+'.json'),'w'),indent=1)
