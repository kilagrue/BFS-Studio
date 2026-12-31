"""Build an offline diagnostic viewer from bfs-units stdout."""
import json, sys, csv
from pathlib import Path

root = Path(__file__).parent
refined = sys.argv[1:2] == ["--refine"]
bounded = refined or sys.argv[1:2] == ["--strain"]
reinforced = sys.argv[1:2] == ["--reinforced"]
lateral = reinforced or sys.argv[1:] == ["--lateral"]
dorsal = lateral or sys.argv[1:] == ["--dorsal"]
joined = dorsal or bounded or sys.argv[1:] == ['--joined']
web = joined or sys.argv[1:] == ['--web']
rim = sys.argv[1:2] == ['--rim']
loops = json.loads(Path(sys.argv[2]).read_text())['surface']['boundaryLoops'] if rim else []
palm = rim or sys.argv[1:] == ['--palm']
pinch = web or palm or sys.argv[1:] == ['--pinch']
compare = len(sys.argv)>1 and not pinch
stem = 'reinforced' if reinforced else 'lateral' if lateral else 'dorsal' if dorsal else 'refine' if refined else 'strain' if bounded else 'commissure' if joined else 'webbing' if web else 'rim' if rim else 'palm' if palm else 'pinch' if pinch else 'opposition' if compare else 'hand'
units = json.loads((root/(stem+'.bfsu')).read_text())['units']
load,*rows = map(json.loads,sys.stdin)
assert load['ok'] and len(rows)==31 and all(r['ok'] for r in rows)
frames = [r['result'] for r in rows]
names = list(frames[0]['chain']['joints'])
baseline = []
def tip(r):
    p = r['points']
    return [(a+b)/2 for a,b in zip(p['thumbBone32'],p['thumbBone36'])]
if compare:
    with open(sys.argv[1]) as src:
        baseline = [tip(x['result']) for x in list(map(json.loads,src))[1:]]
    assert len(baseline)==len(frames)
def extremes(r):
    edges = [r['flesh'][k]['edgeStrain'] for k in r['flesh'] if k.startswith('web')]
    return [min(e['min'] for e in edges),max(e['max'] for e in edges)]
if bounded:
    def comparison(r):
        values = extremes(r)
        for name in ('thumbPad1','indexPad0'):
            signal = r['flesh'][name]['edgeStrain']
            values.extend([signal['min'],signal['max']])
        return values
    with open(sys.argv[2]) as src:
        previous = [comparison(x['result']) for x in list(map(json.loads,src))[1:]]
    assert len(previous)==len(frames)
inner = [k for k in ('webInner','webPalmInner') if k in units]
if reinforced:
    with open(sys.argv[2]) as src:
        reference = list(csv.DictReader(src))
    if len(reference)!=len(frames) or any(int(row['frame'])!=i for i,row in enumerate(reference,1)):
        raise ValueError('Expected one V39 reference row per frame in playback order')
out = csv.writer(sys.stdout)
out.writerow(['frame',*names,'contactSteps','boneContactSteps','peakResidualMM','minJacobian','fleshEvents' if pinch else 'fleshContacts','thumbZ','baselineZ',*(['contactMS'] if pinch else []),*(['webMin','webMax','webMinEdge','webMaxEdge','webVolumeError'] if web else []),*(['webQuality','palmQuality','palmMin','palmMax','palmVolumeError'] if joined else []),*(['oldMin','oldMax','newMin','newMax','oldThumbMin','oldThumbMax','oldIndexMin','oldIndexMax','newThumbMin','newThumbMax','newIndexMin','newIndexMax'] if bounded else []),
              *[k+field for k in (inner if refined else []) for field in ('Min','Max','Quality','VolumeError')],
              *(['dorsalQuality','dorsalMin','dorsalMax','dorsalVolumeError'] if dorsal else []),
              *(['sideQuality','sideMin','sideMax','sideVolumeError','sideOwner','sideEdge'] if lateral else []),
              *(['oldSideMax','maxSideExcess','maxSideCompression'] if reinforced else [])])
data = []
for i,r in enumerate(frames,1):
    controls = r['chain']['controls']
    angles = [controls[k.partition('.')[0]]['deg'+k.partition('.')[2]] for k in names]
    events = r['fleshEvents' if pinch else 'fleshContacts']
    # Count each accepted substep only once even with simultaneous contacts.
    duration = sum({e['substep']:e['stepSeconds'] for e in events}.values())*1000 if pinch else 0
    extra = []
    strain = None
    if web:
        cell = r['flesh']['web']
        strain = cell['edgeStrain']
        extra = [strain['min'],strain['max'],*[' / '.join(strain[k]) for k in ('minEdge','maxEdge')],cell['relativeError']]
    if joined:
        pad = r['flesh']['webPalm']
        extra.extend([cell['minCornerJacobian'],pad['minCornerJacobian'],
                      pad['edgeStrain']['min'],pad['edgeStrain']['max'],pad['relativeError']])
        strain['quality'] = extra[-5:-3]
    if bounded:
        strain['compare'] = previous[i-1][:2]+extremes(r)
        extra.extend(strain['compare']+previous[i-1][2:]+comparison(r)[2:])
    if refined:
        strain = dict(strain)
        strain['heat'] = {}
        for name in ('web','webPalm',*inner):
            edge = r['flesh'][name]['edgeStrain']
            strain['heat'][name] = max(abs(edge['min']),abs(edge['max']))
        strain['quality'] = list(strain['quality'])
        for k in inner:
            detail = r['flesh'][k]
            edge = detail['edgeStrain']
            extra.extend([edge['min'],edge['max'],detail['minCornerJacobian'],detail['relativeError']])
            index = int(k=='webPalmInner')
            strain['quality'][index] = min(strain['quality'][index],detail['minCornerJacobian'])
            if index==0:
                for key,op in [('min',min),('max',max)]:
                    if op(edge[key],strain[key]) == edge[key]:
                        strain[key],strain[key+'Edge'] = edge[key],edge[key+'Edge']
    if dorsal:
        cells = [v for k,v in r['flesh'].items() if 'Dorsal' in k or 'Knuckle' in k]
        extra.extend([min(v['minCornerJacobian'] for v in cells),
                      min(v['edgeStrain']['min'] for v in cells),
                      max(v['edgeStrain']['max'] for v in cells),
                      max(abs(v['relativeError']) for v in cells)])
    if lateral:
        sides = [v for k,v in r['flesh'].items() if 'Flank' in k or k=='indexSide']
        extra.extend([min(v['minCornerJacobian'] for v in sides),
                      min(v['edgeStrain']['min'] for v in sides),
                      max(v['edgeStrain']['max'] for v in sides),
                      max(abs(v['relativeError']) for v in sides)])
        owner = max((k for k in r['flesh'] if 'Flank' in k or k=='indexSide'),
                    key=lambda k:r['flesh'][k]['edgeStrain']['max'])
        edge = r['flesh'][owner]['edgeStrain']
        strain['side'] = [owner,edge['maxEdge'],edge['max']]
        extra.extend([owner,json.dumps(edge['maxEdge'])])
    if reinforced:
        old = float(reference[i-1]['sideMax'])
        excess = max(v['strainExcess'] for v in sides)
        strain['sideBefore'] = old
        extra.extend([old,excess,max(0,-min(v['edgeStrain']['min'] for v in sides))])
    out.writerow([i,*angles,r['contactSteps'],r['boneContactSteps'],r['peakResidualMM'],
                  min(v['minCornerJacobian'] for v in r['flesh'].values()),json.dumps(events),tip(r)[2],baseline[i-1][2] if compare else '',*([duration] if pinch else []),*extra])
    data.append([r['points'],angles,r['contactSteps'],events,duration,strain])
payload = json.dumps([units,names,data,baseline,loops], separators=(',',':'))
html = ('''<!doctype html><meta charset=utf-8><title>五指协同 · BFS</title>
<style>body{background:#101921;color:#e4ecee;font:16px system-ui;max-width:920px;margin:auto;padding:20px}
button,input{accent-color:#7ae3d4}button{background:#88e4ce;border:0;border-radius:6px;padding:8px 20px}
canvas{width:100%;background:#152432;border-radius:14px}section{display:flex;align-items:center;gap:16px;flex-wrap:wrap;margin:16px 0}</style>
<small>BFS　/　29　　 60 Hz · 5 倍慢放</small><h2>五指协同　·　关节与接触检查</h2>
<canvas id="panel" width="920" height="540"></canvas>
<section><button id="play">暂停</button><input type="range" id="seek" max="30" value="0" style="flex:1">
<label>视角 <input id="turn" type="range" min="-180" max="180" value="35"></label>
<label><input type="checkbox" checked id="pads"> 掌侧皮面</label></section>
青色为刚性骨，橙色为肉单元上的皮面。右侧按近端到远端显示三个关节角度（度）。<script>
const [units,names,frames,baseline,loops]='''+payload+''';
const el=id=>document.getElementById(id),g=el("panel").getContext("2d");
let run=true;
function draw(){
 const i=+el("seek").value,[pts,angles,hits,pairs]=frames[i],a=el("turn").value*Math.PI/180;
 const zoom=el("zoom")?.checked;
 const close=el("webZoom")?.checked;
 const project=([x,y,z])=>close?[320+7*((z+48)*Math.cos(a)+(y-10)*Math.sin(a)),270-(x+23)*7,y*Math.cos(a)-(z+20)*Math.sin(a)]:zoom?[320+9*((z+34)*Math.cos(a)+(y-55)*Math.sin(a)),265-(x+14)*9,y*Math.cos(a)-(z+20)*Math.sin(a)]:[356+2.65*((z+20)*Math.cos(a)+y*Math.sin(a)),280-x*2.65,y*Math.cos(a)-(z+20)*Math.sin(a)];
 const faces=[];
 for(const u of Object.values(units)){
  if(zoom && !u.points.some(k=>k.startsWith("thumb")||k.startsWith("index")))continue;
  if(el("dorsal") && !el("dorsal").checked && /Dorsal|Knuckle/.test(u.flesh))continue;
  if(el("flank") && !el("flank").checked && /Flank|^indexSide$/.test(u.flesh))continue;
  const bone=u.type==="rigidHex";
  if(!bone && !(u.type==="quad" && el("pads").checked))continue;
  for(const f of bone?["0123","4567","0154","1265","2376","3047"]:["0123"]){
   const p=[...f].map(k=>project(pts[u.points[k]]));
   faces.push([p.reduce((v,q)=>v+q[2],0),p,bone,pairs.some(e=>e.a===u.flesh||e.b===u.flesh),u.flesh?.startsWith("web")||u.flesh?.includes(loops.length?"Rim":"Bridge"),u.flesh]);
  }
 }
 g.clearRect(0,0,920,540);
 g.save();g.beginPath();g.rect(0,0,650,540);g.clip();
 for(const [,p,b,hit,bridge,owner] of faces.sort((a,b)=>a[0]-b[0])){
  g.beginPath();for(const q of p)g.lineTo(q[0],q[1]);g.closePath();
  g.fillStyle=hit?"#ffdb60":el("knuckles")?.checked && owner?.includes("Knuckle")?"#70aaff":bridge&&(el("bridges")?.checked||el("webZoom"))?"#af9aff":b?"#60c6bb":"#f2ae84";
  if(!hit && el("markSides")?.checked && /Flank|^indexSide$/.test(owner))g.fillStyle="#f18dab";
  if(el("heat")?.checked && frames[i][5]?.heat?.[owner]!==undefined){
   const t=Math.min(1,frames[i][5].heat[owner]/.25);
   g.fillStyle="rgb("+Math.round(70+180*t)+","+Math.round(195-102*t)+","+Math.round(203-120*t)+")";
  }
  g.fill();g.strokeStyle="#253341";g.stroke();
 }
 if(el("markSides")?.checked && !close && !zoom){
  const [name,edge,value]=frames[i][5].side;
  g.strokeStyle=g.fillStyle="#ff745f";g.lineWidth=5;g.font="16px monospace";
  g.beginPath();
  for(const id of edge){const [x,y]=project(pts[id]);g.lineTo(x,y)}
  g.stroke();g.fillText(name+"  最大边伸长 "+(value*100).toFixed(1)+"%",25,64);
 }
 if(el("oldPeak") && !close && !zoom){
  const probe=frames[i][5];
  g.font="14px monospace";
  for(const [j,x] of [probe.sideBefore,probe.side[2]].entries()){
   g.fillStyle=j?"#8fe1bd":"#ffab83";
   g.fillText("V"+(39+j)+"  "+(x*100).toFixed(2)+"%",24,423+28*j);
   g.fillRect(155,411+28*j,x*340,13);
  }
  g.fillStyle="#fff";g.fillRect(155+340*.25,402,1,55);
  g.fillText("25%",227,396);
 }
 if(el("outline")?.checked){
  g.lineWidth=2;g.strokeStyle="#ff7596";
  for(const ring of loops){
   g.beginPath();
   for(const k of ring){const [x,y]=project(pts[k]);g.lineTo(x,y)}
   g.closePath();g.stroke();
  }
 }
 if(el("webZoom") && !zoom){
  const strain=frames[i][5];
  if(strain.quality){
   g.lineWidth=2;g.strokeStyle=g.fillStyle="#9bf8ca";g.font="16px monospace";
   if(el("seam").checked){
    const rings=[["webBase","webEnd","webTip","webRoot"]];
    for(const id of ["webInner","webPalmInner"])if(units[id])rings.push(units[id].points.slice(0,4));
    for(const ring of rings){
    g.beginPath();
    for(const k of ring){
      const [x,y]=project(pts[k]);g.lineTo(x,y)
    }
    g.closePath();g.stroke();
    }
   }
   g.fillText("最低角点质量   拇指侧 "+strain.quality[0].toFixed(3)+"   掌侧 "+strain.quality[1].toFixed(3),25,91);
  }
  g.lineWidth=4;g.font="16px monospace";
  for(const [key,color,label,x] of [["min","#65e1ff","最小",25],["max","#ff827e","最大",290]]){
   g.strokeStyle=g.fillStyle=color;
   g.beginPath();
   for(const id of strain[key+"Edge"]){const [u,v]=project(pts[id]);g.lineTo(u,v)}
   g.stroke();
   g.fillText(label+"边应变 "+(strain[key]*100).toFixed(2)+"%",x,64);
  }
 }
 if(frames[i][5]?.compare && !zoom){
  const values=frames[i][5].compare;
  g.fillStyle="#101921";g.fillRect(12,390,620,102);
  g.font="15px monospace";
  for(let j=0;j<2;j++){
   g.fillStyle=j?"#86ebcf":"#b5bdce";
   const y=431+37*j,lo=values[2*j],hi=values[2*j+1];
   g.fillText("V"+(35+j)+"    "+(lo*100).toFixed(1)+"%   +"+(hi*100).toFixed(1)+"%",26,y);
   g.fillRect(440+lo*375,y-12,(hi-lo)*375,10);
  }
  g.fillStyle="#ffffff";g.fillRect(440,401,1,80);
 }
 g.restore();g.font="17px monospace";
 if(el("zoom")){
  g.fillStyle="#ffdb60";g.fillText("接触时长  "+frames[i][4].toFixed(2)+" ms",675,98);
  frames.forEach((row,j)=>{
   g.fillStyle=j===i?"#fff":row[3].length?"#ffdb60":"#476073";
   g.fillRect(25+j*19,520,16,8);
  });
 }
 if(!baseline.length && names.includes("thumb1.B"))g.fillText("对掌 "+angles[names.indexOf("thumb1.B")].toFixed(1)+"°",675,36);
 if(baseline.length){
  const tip=p=>p.thumbBone32.map((x,k)=>(x+p.thumbBone36[k])/2);
  for(const [path,color] of [[baseline,"#99adc5"],[frames.map(f=>tip(f[0])),"#ffcf65"]]){
   g.strokeStyle=g.fillStyle=color;g.beginPath();
   for(const point of path.slice(0,i+1)){const [x,y]=project(point);g.lineTo(x,y)}
   g.stroke();const [x,y]=project(path[i]);g.beginPath();g.arc(x,y,5,0,2*Math.PI);g.fill();
  }
  g.fillText("对掌 "+angles[names.indexOf("thumb1.B")].toFixed(1)+"°",675,36);
 }
 g.fillStyle="#dcf6f3";g.fillText("帧  "+(i+1)+" / 31",24,36);
 g.fillText("肉接触子步  "+hits,675,70);
 if(pairs.length)g.fillText(pairs[0].a+' / '+pairs[0].b,24,510);
 ["thumb","index","middle","ring","little"].forEach((id,k)=>{
  g.fillStyle="#78dcc7";g.fillText(["拇指","食指","中指","无名指","小指"][k],675,135+k*77);
  g.fillStyle="#fff";g.fillText([1,2,3].map(j=>angles[names.indexOf(id+j+(names.includes("thumb1.A") && id==="thumb" && j===1?".A":""))].toFixed(1).padStart(5)).join("  "),675,163+k*77);
 });
}
if(el("zoom")){
 el("zoom").onchange=()=>{if(el("webZoom"))el("webZoom").checked=false;draw()};
 if(el("webZoom"))el("webZoom").onchange=()=>{el("zoom").checked=false;draw()};
 el("focus").onclick=()=>{
  if(run)el("play").onclick();
  el("seek").value=frames.findIndex(r=>r[4]===Math.max(...frames.map(f=>f[4])));
  if(el("webZoom"))el("webZoom").checked=false;el("zoom").checked=true;el("turn").value=0;draw();
 };
}
if(el("oldPeak"))el("oldPeak").onclick=()=>{
 if(run)el("play").onclick();
 el("zoom").checked=el("webZoom").checked=false;
 el("markSides").checked=el("flank").checked=el("pads").checked=true;
 const peak=Math.max(...frames.map(f=>f[5].sideBefore));
 el("seek").value=frames.findIndex(f=>f[5].sideBefore===peak);
 el("turn").value=135;draw();
};
if(el("flank")){
 el("flank").onchange=el("markSides").onchange=draw;
 el("peakSide").onclick=()=>{
  if(run)el("play").onclick();
  el("zoom").checked=el("webZoom").checked=false;
  el("flank").checked=el("pads").checked=el("markSides").checked=true;
  const maximum=Math.max(...frames.map(f=>f[5].side[2]));
  el("seek").value=frames.findIndex(f=>f[5].side[2]===maximum);
  el("turn").value=135;draw();
 };
}
if(el("dorsal")){
 el("dorsal").onchange=el("knuckles").onchange=draw;
 el("reverse").onclick=()=>{
  el("webZoom").checked=el("zoom").checked=false;
  el("turn").value=Math.abs(+el("turn").value)>90?15:165;
  draw()
 };
}
if(el("heat"))el("heat").onchange=draw;
if(el("seam"))el("seam").onchange=draw;
if(el("outline")){
 el("outline").onchange=draw;
 el("side").onclick=()=>{el("zoom").checked=false;el("turn").value=90;draw()};
}
if(el("bridges")){
 el("bridges").onchange=draw;
 el("flip").onclick=()=>{el("turn").value=el("flip").textContent==="看掌心"?0:180;

  el("flip").textContent=+el("turn").value===180?"看掌心":"看掌背";draw()};
}
el("play").onclick=()=>{run=!run;el("play").textContent=run?"暂停":"播放"};
el("seek").oninput=()=>{if(run)el("play").onclick();draw()};
el("turn").oninput=el("pads").onchange=draw;
draw();setInterval(()=>{if(run){el("seek").value=(+el("seek").value+1)%31;draw()}},1000/12);
</script>''')

if pinch:
    html = html.replace('</section>','<label><input type="checkbox" id="zoom"> 指尖特写</label><button id="focus">定位最长接触帧</button></section>')
    html = html.replace('29　　 60','31　　 60').replace('关节与接触检查','拇食指捏合').replace('青色为刚性骨','黄色标出本帧参与接触的肉单元所附皮面。青色为刚性骨')
if web:
    html = html.replace('31　　 60','34　　 60').replace('拇食指捏合','虎口形变').replace('</section>','<label><input type="checkbox" checked id="webZoom"> 虎口特写</label></section>').replace('黄色标出','紫色为虎口，蓝线和红线标出当前应变最小与最大的边。黄色标出')
if joined:
    html = html.replace('34　　 60','35　　 60').replace('虎口形变','虎口共享面').replace('当前应变','拇指侧当前应变').replace('</section>','<label><input type="checkbox" id="seam" checked> 绿色共享面轮廓</label></section>')
if bounded:
    html = html.replace("35　　 60","36　　 60").replace("虎口共享面","虎口应变对比").replace("紫色为虎口","横条显示两块虎口组织的边应变范围，白线为零。紫色为虎口")
if refined:
    html = html.replace('</section>','<label><input type="checkbox" id="heat" checked> 应变着色　青 0% → 红 25%</label></section>').replace('紫色为虎口','着色取每块虎口组织的最大绝对边应变，关闭着色时紫色为虎口')
    html = html.replace('36　　 60','37　　 60').replace('虎口应变对比','虎口体积细分').replace('35+j','36+j').replace('两块虎口组织','全部虎口单元')
if palm:
    html = html.replace('31　　 60','32　　 60').replace('拇食指捏合','掌侧与掌背连接').replace('掌侧皮面','皮面').replace('</section>','<button id="flip">看掌背</button><label><input type="checkbox" id="bridges" checked> 紫色标出连接组织</label></section>')
if rim:
    html = html.replace('32　　 60','33　　 60').replace('掌侧与掌背连接','掌缘与边界检查').replace('紫色标出连接组织','紫色标出掌缘').replace('</section>','<button id="side">侧视</button><label><input type="checkbox" checked id="outline"> 玫红色边界环</label></section>')
if compare:
    html = html.replace('29　　 60','30　　 60').replace('关节与接触检查','拇指双轴对掌').replace('青色为刚性骨','黄色为本版拇指骨末端轨迹，灰蓝为 V29。青色为刚性骨')
if dorsal:
    html = html.replace('35　　 60','38　　 60').replace('虎口共享面','五指指背包覆').replace('掌侧皮面','皮面')
    html = html.replace('value="35"', 'value="165"').replace('checked id="webZoom"', 'id="webZoom"')
    html = html.replace('if(el("webZoom") && !zoom)', 'if(close && !zoom)')
    html = html.replace('</section>', '<button id="reverse">翻面</button>'
        '<label><input type="checkbox" checked id="dorsal"> 指背包覆</label>'
        '<label><input type="checkbox" id="knuckles"> 蓝色标出指节组织</label></section>')
if lateral:
    html = html.replace('38　　 60','39　　 60').replace('五指指背包覆','指侧组织与侧捏')
    html = html.replace('</section>', '<label><input type="checkbox" checked id="flank"> 指侧包覆</label>'
        '<label><input type="checkbox" id="markSides"> 粉色标出指侧</label><button id="peakSide">定位最大伸长</button></section>')
if reinforced:
    html = html.replace('39　　 60','40　　 60').replace('指侧组织与侧捏','指侧最大边伸长对比')
    html = html.replace('</section>', '<button id="oldPeak">定位旧版峰值</button></section>')
(root/(stem+'.html')).write_text(html)
