"""Build a synchronized orthographic comparison from grip.py results."""
import json
from pathlib import Path
import sys

folder = Path(sys.argv[1])
root = Path(__file__).parent
units = json.loads((root/'grip.bfsu').read_text())['units']
tracks = []
for name in ('open','closed'):
    report = json.loads((folder/(name+'.json')).read_text())
    points = json.loads((folder/(name+'.points.json')).read_text())
    assert len(points)==len(report['frames'])
    tracks.append([[p,f['compressionMM'],f['contactMS'],f['offsetMM']]
                   for p,f in zip(points,report['frames'])])
assert len(tracks[0])==len(tracks[1])
html = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>双指反馈实验</title>
<style>
body{max-width:980px;margin:24px auto;padding:0 14px;background:#0b1722;color:#f2f5f6;font:16px system-ui;font-variant-numeric:tabular-nums}
small,p{color:#a3c5d2;line-height:1.6}h1{font-size:24px;margin:6px 0 16px}
section{background:#142738;margin:12px 0;padding:14px;border-radius:14px}
header,nav{display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
canvas{width:100%;display:block}button{background:#87e5d2;border:none;padding:9px 15px;border-radius:8px;cursor:pointer}
input{flex:1;min-width:100px;accent-color:#88dfcd}output{font-size:14px;color:#b6d9ef}
</style><small>BFS STUDIO　/　44　　双指压缩实验</small><h1>右侧后退时，左指能保持接触吗？</h1>
<section><header><b>固定驱动</b><output id="s0"></output></header><canvas width="1100" height="236" id="v0"></canvas></section>
<section><header><b>压缩量反馈</b><output id="s1"></output></header><canvas width="1100" height="236" id="v1"></canvas></section>
<nav><button id="play">慢放</button><input id="seek" aria-label="帧" type="range" min="1" value="39"><b id="count"></b><button id="gap">对比中断</button><button id="zoom">查看全长</button></nav>
<p>两组使用相同的右侧移动轨迹。青色是骨，暖色是三层肉单元的外皮。下方绿条表示检测到接触的帧，白线标出当前帧。初始视图放大了接触区，左右边缘仅显示部分骨段。压缩量为两侧指尖沿移动轴缩短量之和。</p>
<script>
const [units,tracks]=DATA,$=k=>document.getElementById(k),seek=$('seek'),n=tracks[0].length;
seek.max=n;let timer,closeUp=true;
function draw(){
 const i=+seek.value-1;$('count').textContent=(i+1)+' / '+n;
 tracks.forEach((frames,t)=>{
  const [pts,compression,ms,offset]=frames[i],g=$('v'+t).getContext('2d');
  $('s'+t).textContent='压缩 '+Math.max(0,compression).toFixed(3)+' mm　接触 '+ms.toFixed(2)+' ms　补偿 '+offset.toFixed(3)+' mm';
  const faces=[],scale=closeUp?35:24;
  for(const u of Object.values(units)){
   const bone=u.type==='rigidHex';
   if(!bone&&u.type!=='quad')continue;
   for(const ids of bone?['0123','4567','0154','1265','2376','3047']:['0123']){
    const xyz=[...ids].map(k=>pts[u.points[k]]);
    faces.push([xyz.reduce((s,p)=>s+p[2],0),xyz,bone?'#50b6b5':['#db8c64','#edaa7c','#ffd19e'][+u.flesh.slice(-1)]]);
   }
  }
  g.clearRect(0,0,1100,236);
  for(const [,xyz,col] of faces.sort((a,b)=>a[0]-b[0])){
   g.beginPath();for(const [x,y] of xyz)g.lineTo(550+x*scale,103+y*scale);
   g.closePath();g.fillStyle=col;g.fill();g.strokeStyle='#153143';g.stroke()
  }
  const w=1080/n;
  frames.forEach((row,j)=>{g.fillStyle=row[2]?'#82ebcb':'#36536c';g.fillRect(10+j*w,213,w-1,14)});
  g.fillStyle='#fff';g.fillRect(10+(i+.5)*w,207,3,26)
 })
}
function pause(){clearInterval(timer);timer=null;$('play').textContent='慢放'}
$('play').onclick=()=>{if(timer)return pause();$('play').textContent='暂停';timer=setInterval(()=>{seek.value=+seek.value%n+1;draw()},50)};
seek.oninput=()=>{pause();draw()};
$('gap').onclick=()=>{pause();seek.value=39;draw()};
$('zoom').onclick=()=>{closeUp=!closeUp;$('zoom').textContent=closeUp?'查看全长':'放大接触区';draw()};
draw()
</script></html>"""
(folder/'grip.html').write_text(html.replace('DATA',json.dumps([units,tracks],separators=(',',':'))))
