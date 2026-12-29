"""Render the sample into a fresh output directory. No third-party modules."""
import json
from pathlib import Path
import subprocess
import sys

def render(cli, directory, preset=None, surface=None, texture=None):
    clip = json.loads(Path(__file__).with_name("wave-motion.json").read_text())
    directory.mkdir()
    material = {"surface":surface} if surface else {}
    if texture:
        if texture != "pattern" or surface != "bound":
            raise ValueError("Use bound pattern")
        from pattern import pattern
        pattern(directory/"pattern.png")
        demo = Path(__file__).with_name("texture.jsonl").read_text().splitlines()
        material["textures"] = json.loads(demo[1])["textures"]
        (directory/"material.json").write_text(json.dumps(material))
    with subprocess.Popen([cli],cwd=directory,stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE,text=True) as proc:
        revision = serial = 0
        def call(op, **args):
            nonlocal revision, serial
            serial += 1
            if op in ("apply", "motion.create", "motion.sample"):
                args["expectedRevision"] = revision
            req = dict(apiVersion=1,op=op,requestId=f"frame{serial}",**args)
            print(json.dumps(req),file=proc.stdin,flush=True)
            reply = json.loads(proc.stdout.readline())
            if not reply["ok"]:
                raise RuntimeError(reply["error"])
            revision = reply["revision"]
            return reply["result"]
        options = {}
        if preset:
            shapes = json.loads(Path(__file__).with_name("shapes.json").read_text())
            options["shape"] = shapes[preset]
        body = call("skeleton.create", **options)
        if texture:
            mappings = material.pop("textures")
            call("apply", changes=[{"id":bone+"_skin","set":{"texture":item}}
                                   for bone,item in mappings.items()])
        if preset:
            # The sample was authored around the default left shoulder and reach.
            import math
            bones = {j["id"]: j for j in body["joints"]}
            shoulder = bones["upperArm_L"]["start"]
            reach = sum(math.dist(bones[k]["start"], bones[k]["end"])
                        for k in ("upperArm_L", "forearm_L"))
            scale = reach / 5.2
            goal = clip["constraints"][0]
            for axis, origin in enumerate((1.6, 5.1, 0)):
                shift = shoulder[axis] - origin * scale
                channel = goal["target"][axis]
                if isinstance(channel, dict):
                    channel["base"] = shift + scale * channel["base"]
                    channel["amplitude"] *= scale
                else:
                    goal["target"][axis] = shift + scale * channel
                goal["pole"][axis] = shift + scale * goal["pole"][axis]
            (directory/"clip.json").write_text(json.dumps(clip))
            call("save", file="body.bfs4")
        call("motion.create",clip=clip)
        motion=call("motion.bake")
        tissue=[]
        invalid=[]
        for i,frame in enumerate(motion["frames"]):
            state=call("motion.sample",time=frame["time"])
            tissue.append(dict(time=frame["time"], tissue=state["tissue"]))
            if state["invalidCells"]:
                invalid.append(i)
            call("render", **material,file=f"wave-{i:03d}.png",options=dict(
                width=480,height=576,focus=[0,1,0],orthoHeight=20,view="front"))
        (directory/"motion.json").write_text(json.dumps(motion))
        (directory/"tissue.json").write_text(json.dumps(tissue))
        print("Frames",len(motion["frames"]),"max IK residual",motion["maxIKResidual"],
              "missed goals",motion["failedGoals"],"frames with invalid cells",invalid)
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("CLI exited with an error")

if __name__=="__main__":
    render(str(Path(sys.argv[1]).resolve()),Path(sys.argv[2]), *sys.argv[3:])
