"""Two anonymous pads carried on different links. No contact IDs specified."""
import tempfile,pathlib,subprocess,json,sys
def primitive(x,r):
 return dict(a=[x,0,0],b=[x,0,0],radius=[r]*3,blend=0)
def case(angle,s1,s2,turn=0):
 bones=[dict(id='q',parent=None,pivot=[0,0,0],solid=[primitive(0,6)]),
        dict(id='r',parent='q',pivot=[90,0,0],solid=[primitive(150,6)])]
 flesh=[dict(bone='q',stiffness=s1,**primitive(0,30)),dict(bone='r',stiffness=s2,**primitive(150,30))]
 return dict(bones=bones,flesh=flesh,pose=dict(q=[0,turn,0],r=[0,0,angle]),skin=[dict(flesh='body',color='#abcdef')])
with tempfile.TemporaryDirectory() as tmp:
 def test(doc):
  p=pathlib.Path(tmp)/'test.json'
  p.write_text(json.dumps(doc))
  subprocess.run([sys.argv[1],str(p),tmp+'/','--probe'],check=True)
  out=json.loads((p.parent/'contacts.json').read_text())
  print(out)
  return out
 assert test(case(0,20,80))['constraints']==0
 for stiffA,stiffB in [(20,80),(80,20)]:
  doc=case(146,stiffA,stiffB)
  result=test(doc)
  assert result['crossingsBefore']>0 and result['crossingsAfter']==0
  move=result['peakMovementMM']
  assert (move['q']>move['r'])==(stiffA<stiffB)
  doc['skin']=[]
  assert result==test(doc)
 assert test(case(0,20,80,170))['constraints']==0
