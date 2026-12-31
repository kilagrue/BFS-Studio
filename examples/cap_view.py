"""Orthographic probe view of a solved cap_press sequence."""
import csv
import json
import sys
from pathlib import Path

root = Path(__file__).parent
model = json.loads((root/'cap_press.bfsu').read_text())
load,*rows = map(json.loads,sys.stdin)
assert load['ok'] and len(rows)==31
data = []
out = csv.writer(sys.stdout)
out.writerow(['frame','compressionMM','minJacobian','maxVolumeError','residualMM','plateContactSteps'])
def tip(points):
    return max(v[0] for k,v in points.items() if 'Cap' in k)
for i,row in enumerate(rows,1):
    r = row['result']
    assert r['converged']
    cells = list(r['flesh'].values())
    metrics = [tip(model['points'])-tip(r['points']),min(c['minCornerJacobian'] for c in cells),
               max(abs(c['relativeError']) for c in cells),r['peakResidualMM'],r['boneContactSteps']]
    data.append([r['points'],*metrics])
    out.writerow([i,*metrics])
html = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>指尖受压实验</title><style>
body{background:#0b1721;color:#ecf3fc;font:16px system-ui;max-width:900px;margin:4vh auto;padding:14px}
canvas{width:100%;background:#122838;border-radius:16px;margin:16px 0}
nav{display:flex;gap:12px;align-items:center}input{flex:1;min-width:40px;accent-color:#62e6ce}
button{padding:9px 14px;background:#88edd9;border:0;border-radius:8px;cursor:pointer}
p,small{color:#99c8d4;line-height:1.7}output{font-variant-numeric:tabular-nums}
</style><small>BFS STUDIO　/　41　·　60 Hz</small><h2>食指末节　压入与回弹</h2>
<output id="stats"></output>
<canvas id="panel" width="1080" height="600"></canvas>
<nav><button id="play">慢放</button><input type="range" min="1" max="31" value="10" id="seek" aria-label="帧">
<button id="turn">侧视</button><button id="peak">最大压入</button></nav>
<p>青色为末节骨，暖色区分三层肉单元的外皮，灰色为移动压板。虚线显示初始外形。下方柱高表示沿压板运动方向的指尖缩短量。慢放为原速的六分之一。</p>
<script>
const [units,frames]=PAYLOAD, el=id=>document.getElementById(id),g=el("panel").getContext("2d");
let side=false,timer;
function draw(){
 const i=+el("seek").value-1,[p,d,q,e,r,h]=frames[i];
 el("stats").textContent="帧 "+(i+1)+" / 31　缩短 "+Math.max(0,d).toFixed(4)+" mm　最低角点质量 "+q.toFixed(3)+"　接触子步 "+h;
 const project=([x,y,z])=>[575+(x-82)*55,260+(side?(y+2.5)*34:(z+26)*21),side?z:-y];
 g.clearRect(0,0,1080,600);
 function surface(pts,ghost){
  const faces=[];
  for(const [id,u] of Object.entries(units)){
   const solid=u.type==="rigidHex";
   if(!solid&&u.type!=="quad" || ghost&&solid)continue;
   const col=solid?(id==="plate"?"#7993ac":"#46b6b0"):["#db936d","#f6b483","#ffd3a1"][+u.flesh.slice(-1)];
   for(const face of solid?["0123","4567","0154","1265","2376","3047"]:["0123"]){
    const v=[...face].map(k=>project(pts[u.points[k]]));
    faces.push([v.reduce((a,b)=>a+b[2],0),v,col]);
   }
  }
  g.setLineDash(ghost?[6,6]:[]);
  for(const [,v,c] of faces.sort((a,b)=>a[0]-b[0])){
   g.beginPath();for(const [x,y] of v)g.lineTo(x,y);g.closePath();
   if(!ghost){g.fillStyle=c;g.fill()}
   g.strokeStyle=ghost?"#fff9":"#102435";g.stroke();
  }
 }
 surface(p,false);surface(frames[0][0],true);g.setLineDash([]);
 frames.forEach((f,j)=>{g.fillStyle=i===j?"#fff":"#61cfc1";g.fillRect(30+33*j,578,27,-Math.max(3,150*f[1]))});
}
function pause(){clearInterval(timer);timer=null;el("play").textContent="慢放"}
el("play").onclick=()=>{if(timer)return pause();el("play").textContent="暂停";
 timer=setInterval(()=>{el("seek").value=+el("seek").value%31+1;draw()},100)};
el("seek").oninput=()=>{pause();draw()};
el("peak").onclick=()=>{pause();el("seek").value=1+frames.findIndex(f=>f[1]===Math.max(...frames.map(v=>v[1])));draw()};
el("turn").onclick=()=>{side=!side;el("turn").textContent=side?"背视":"侧视";draw()};
draw();
</script></html>"""
(root/'cap_press.html').write_text(html.replace('PAYLOAD',json.dumps([model['units'],data])))
