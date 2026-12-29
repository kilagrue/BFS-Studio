"""Validate attachment boundaries with deliberately invalid native documents."""
import json,pathlib,subprocess,tempfile,sys
doc=json.load(open('../out/Origin/origin.json'))
with tempfile.TemporaryDirectory() as tmp:
 for layer,key in [('bones','parent'),('flesh','bone'),('skin','flesh')]:
  data=json.loads(json.dumps(doc))
  data[layer][-1][key]='missing'
  path=pathlib.Path(tmp)/'invalid.json'
  path.write_text(json.dumps(data))
  result=subprocess.run([sys.argv[1],str(path),tmp+'/'],capture_output=True)
  assert result.returncode==1 and {'bones':b'bone hierarchy','flesh':b'unbound flesh','skin':b'skin attachment'}[layer] in result.stderr
  print('Rejected invalid',layer)
