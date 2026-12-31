"""Package self-rendered hand frames with matching static contact probes."""
import base64
import csv
import json
import sys
from pathlib import Path

root = Path(sys.argv[1])
out = Path(sys.argv[2])
load,*poses = map(json.loads,sys.stdin)
assert load['ok'] and len(poses)==31
rows = []
for i,row in enumerate(poses,1):
    r = row['result']
    assert r['converged']
    pad = r['flesh']['thumbFlankHigh1']
    cells = [v for k,v in r['flesh'].items() if 'Flank' in k or k=='indexSide']
    rows.append([i, max((c['depthMM'] for c in r['fleshContacts']
                         if {c['a'],c['b']}=={'thumbFlankHigh1','webInner'}),default=0),
                 pad['edgeStrain']['min'],r['penetrationMM'],
                 min(v['minCornerJacobian'] for v in cells),
                 max(abs(v['relativeError']) for v in cells),
                 json.dumps(r['fleshContacts']),json.dumps(r['boneContacts'])])
with out.with_suffix('.csv').open('w',newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['frame','webContactDepthMM','thumbFlankMinStrain','residualMM',
                     'sideMinQuality','sideMaxVolumeError','fleshContacts','boneContacts'])
    writer.writerows(rows)
images = [[base64.b64encode((root/view/f'{i:03}.png').read_bytes()).decode()
           for view in ('back','palm')] for i in range(1,32)]
html = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>五指侧面 · BFS 39</title>
<style>
body{background:#0b1620;color:#eff9fa;font:16px system-ui;margin:3vh auto;width:min(94%,1060px)}
small,figcaption{color:#80dace;letter-spacing:2px}h1{font-size:25px;margin:6px 0}
main{display:flex;gap:12px}figure{margin:12px 0;background:#142532;border-radius:15px;text-align:center;flex:1;min-width:0;padding:10px}
img{width:100%;height:min(50vh,46vw);object-fit:contain}nav{display:flex;align-items:center;gap:10px}
button{cursor:pointer;border:0;background:#83e2cd;color:#122331;padding:9px 14px;border-radius:8px}
input{flex:1;min-width:0;accent-color:#83e2cd}output{font-variant-numeric:tabular-nums}
#bars{height:54px;display:flex;gap:3px;align-items:end;margin:10px 0}
#bars button{padding:0;flex:1;border-radius:3px;background:#ffb881}
#bars button[aria-current=true]{background:#83e2cd;outline:1px solid white}
p{color:#b6c9d5;font-size:14px;line-height:1.65}
</style><small>BFS STUDIO　/　39</small><h1>五指侧面包覆</h1>
<main><figure><img id="back" alt="手背"><figcaption>手背</figcaption></figure>
<figure><img id="palm" alt="掌心"><figcaption>掌心</figcaption></figure></main>
<nav><button id="play">播放</button><input aria-label="帧" type="range" id="seek" min="1" max="31" value="15"><output id="count"></output></nav>
<div id="bars"></div><output id="stats"></output>
<p>柱高表示拇指根部与虎口的接触深度，点击可定位帧。残差是求解后全手剩余穿透量。青色表示可见骨面。采用 V38 关节角逐帧独立求解，不含惯性和连续接触反馈。</p>
<script>
const data=DATA, images=IMAGES, el=id=>document.getElementById(id);
let timer;
const peak=Math.max(.001,...data.map(r=>r[1]));
const bars=data.map(([i,d])=>{
 const b=document.createElement("button");b.title=i+" / "+d.toFixed(4)+" mm";
 b.style.height=(5+47*d/peak)+"px";b.onclick=()=>{stopPlay();show(i)};
 el("bars").appendChild(b);return b;
});
function show(i){
 el("seek").value=i;el("count").textContent=i+" / 31";
 ["back","palm"].forEach((id,j)=>el(id).src="data:image/png;base64,"+images[i-1][j]);
 bars.forEach((b,j)=>b.setAttribute("aria-current",String(j===i-1)));
 const [,d,s,r]=data[i-1];
 el("stats").textContent="虎口接触 "+d.toFixed(4)+" mm　指侧最小边应变 "+(100*s).toFixed(3)+"%　全手残差 "+r.toFixed(6)+" mm";
}
function stopPlay(){clearInterval(timer);timer=null;el("play").textContent="播放"}
el("seek").oninput=e=>{stopPlay();show(+e.target.value)};
el("play").onclick=()=>{if(timer)return stopPlay();el("play").textContent="暂停";
 timer=setInterval(()=>show(+el("seek").value%31+1),100)};
show(15);
</script></html>"""
out.with_suffix('.html').write_text(html.replace('DATA',json.dumps(rows)).replace('IMAGES',json.dumps(images)))
