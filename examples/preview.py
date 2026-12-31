"""Pack any number of numbered PNG directories in an offline contact sheet."""
import base64
import json
from pathlib import Path
import sys

clips = {}
for arg in sys.argv[2:]:
    name,folder = arg.split('=',1)
    paths = sorted(Path(folder).glob('*.png'),key=lambda p:int(p.stem))
    if not paths or name in clips:
        raise ValueError('expected distinct nonempty clips')
    clips[name] = ['data:image/png;base64,'+base64.b64encode(p.read_bytes()).decode() for p in paths]
if not clips:
    raise ValueError('provide output.html and label=folder')
page = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BFS Studio · 序列预览</title>
<style>
body{max-width:1100px;margin:3vh auto;background:#101920;color:#edf5f5;font:15px system-ui;padding:0 16px}
header,nav{display:flex;gap:12px;align-items:center;flex-wrap:wrap}header{justify-content:space-between}
small{color:#86ddc9;letter-spacing:3px}h1{font-size:24px}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,400px),1fr));gap:12px}
figure{margin:0;background:#21303b;border-radius:16px;overflow:hidden}
figcaption{padding:14px 18px;color:#b3d0de}img{display:block;width:100%;max-height:60vh;object-fit:contain}
button{color:inherit;background:#294150;padding:10px 16px;border:0;border-radius:8px;cursor:pointer}
button:hover,#play{background:#87e1ce;color:#152832}nav{margin:18px 0}input{flex:1;accent-color:#87e1ce}
output{font-variant-numeric:tabular-nums}
</style><header><div><small>BFS STUDIO</small><h1>透明序列预览</h1></div>
<button id="bg">切换底色</button></header>
<main></main><nav><button id="play">慢放</button><input type="range" min="1" value="1" aria-label="帧">
<output></output></nav><script>
const clips=/*CLIPS*/,main=document.querySelector('main'),seek=document.querySelector('input');
const count=Math.max(...Object.values(clips).map(c=>c.length)),views=[];
seek.max=count;
for(const [name,frames] of Object.entries(clips)){
 const fig=document.createElement('figure'),img=new Image(),label=document.createElement('figcaption');
 label.textContent=name;fig.append(label,img);main.append(fig);views.push({img,frames,fig})
}
function show(i){
 seek.value=i;
 for(const v of views)v.img.src=v.frames[Math.min(i,v.frames.length)-1];
 document.querySelector('output').textContent=i+' / '+count
}
let timer,light=false;
const play=document.querySelector('#play');
play.onclick=()=>{
 if(timer){clearInterval(timer);timer=null;play.textContent='慢放'}
 else {timer=setInterval(()=>show(Number(seek.value)%count+1),100);play.textContent='暂停'}
};
document.querySelector('#bg').onclick=()=>{
 light=!light;for(const v of views)v.img.style.background=light?'#efece8':'transparent'
};
seek.oninput=()=>show(+seek.value);show(1)
</script></html>"""
Path(sys.argv[1]).write_text(page.replace('/*CLIPS*/',json.dumps(clips).replace('<','\\u003c')))
