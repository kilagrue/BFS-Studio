import json, math, pathlib, subprocess, sys, tempfile

model = json.loads(pathlib.Path(sys.argv[2]).read_text())
with tempfile.TemporaryDirectory() as tmp:
    proc = subprocess.Popen([sys.argv[1]], cwd=tmp, text=True, stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE)
    def send(op, ok=True, **kw):
        req = dict(op=op, requestId="check", **kw)
        proc.stdin.write(json.dumps(req)+"\n")
        proc.stdin.flush()
        reply = json.loads(proc.stdout.readline())
        assert reply["requestId"]=="check" and reply["ok"]==ok, (req,reply)
        return reply
    assert send("query")["result"]["massKg"]==0
    catalog=send("catalog")["result"]["types"]
    assert len(catalog)==12 and sum(t["massive"] for t in catalog)==5
    assert send("patch",revision=0,changes={k:model[k] for k in ("units","points")})["revision"]==1
    stats=send("query")["result"]
    assert stats["counts"]==dict(bone=6,flesh=2,skin=2,hair=2)
    fiber=math.pi*(.05**2-.03**2)*11
    assert math.isclose(stats["massKg"],((4000+288)*2800+fiber*1300)*1e-9)
    assert math.isclose(stats["units"]["fiber"]["volumeMM3"],fiber)
    for t in stats["units"].values():
        if "density" not in t["unit"]:
            assert t["massKg"]==t["volumeMM3"]==0
    for key,edit in [
        ("fiber",dict(strand="cover")),("fiber",dict(inner=.1)),
        ("guide",dict(curve=[])),("slide",dict(axis=[0,0,0])),
        ("slide",dict(origin=[1,1,1])),("socket",dict(rotationB=[1])),
        ("cover",dict(mass=1)),("cover",dict(points=list("efgh"))),
        ("cover",dict(points=list("ilkj"))),("cap",dict(flesh="base")),
        ("pad",dict(bone="base")),("pad",dict(points=list("efghiijk"))),
        ("base",dict(points=list("pqrs"))),("block",dict(points=list("abc"))),
        ("tip",dict(density=0)),("bar",dict(points=["f","gone"]))]:
        unit={**model["units"][key],**edit}
        err=send("patch",False,revision=1,changes={"units":{key:unit}})
        assert err["error"]["id"]==key and err["revision"]==1,err
    send("patch",False,revision=1,changes={"points":{"j":[20,0,11]}})
    send("patch",False,revision=1,changes={"units":{"guide":None}})
    send("patch",False,revision=0,changes={"units":{"guide":None}})
    assert send("export")["result"]["model"]==model
    send("save",file="one.bfsu")
    send("save",False,file="one.bfsu")
    send("save",False,file="../one.bfsu")
    send("patch",revision=1,changes={"units":{"fiber":None,"guide":None}})
    assert send("query")["result"]["massKg"]<stats["massKg"]
    send("load",revision=2,file="one.bfsu")
    assert send("export")["result"]["model"]==model
    assert send("query",id="cover")["result"]["units"]["cover"]["unit"]["type"]=="quad"
    send("create",revision=3,model=model)
    assert send("query")["result"]==stats
    proc.stdin.close()
    assert proc.wait()==0
