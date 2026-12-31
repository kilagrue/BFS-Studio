// BFS-Units offline orthographic renderer. Node >=22.2, no graphics libraries.
const fs=require('node:fs'), path=require('node:path'), zlib=require('node:zlib');
const add=([x,y,z],[a,b,c])=>[x+a,y+b,z+c];
const sub=([x,y,z],[a,b,c])=>[x-a,y-b,z-c];
const mul=([x,y,z],k)=>[x*k,y*k,z*k];
const dot=([x,y,z],[a,b,c])=>x*a+y*b+z*c;
const cross=([x,y,z],[a,b,c])=>[y*c-z*b,z*a-x*c,x*b-y*a];
const unit=p=>mul(p,1/(Math.hypot(...p)||1));
const avg=ps=>mul(ps.reduce(add),1/ps.length);
const key=(a,b)=>a<b?a+':'+b:b+':'+a;

// Render-only Catmull-Clark. Keep boundary and ambiguous vertices fixed.
function refine(p,faces){
 const edges=new Map(), centers=faces.map(f=>avg(f.map(i=>p[i])));
 const adj=p.map(()=>({faces:[],mid:[],lock:false}));
 faces.forEach((f,j)=>f.forEach((a,k)=>{
  const b=f[(k+1)%f.length],id=key(a,b);
  if(!edges.has(id))edges.set(id,{a,b,faces:[]});
  edges.get(id).faces.push(centers[j]);
  adj[a].faces.push(centers[j]);
 }));
 const out=p.slice(),quads=[];
 for(const e of edges.values()){
  const {a,b}=e,m=avg([p[a],p[b]]);
  adj[a].mid.push(m);adj[b].mid.push(m);
  if(e.faces.length!==2)adj[a].lock=adj[b].lock=true;
  e.id=out.push(e.faces.length===2?avg([p[a],p[b],...e.faces]):m)-1;
 }
 adj.forEach(({faces,mid,lock},i)=>{
  const n=faces.length;
  if(!lock&&n>=3&&n===mid.length)
   out[i]=mul(add(add(avg(faces),mul(avg(mid),2)),mul(p[i],n-3)),1/n);
 });
 faces.forEach((f,j)=>{
  const c=out.push(centers[j])-1;
  const side=k=>edges.get(key(f[k],f[(k+1)%f.length])).id;
  f.forEach((a,k)=>quads.push([a,side(k),c,side((k+f.length-1)%f.length)]));
 });
 return [out,quads];
}

function tube(curve,r){
 const p=[],faces=[],n=10;
 let u;
 curve.forEach((v,i)=>{
  const t=unit(sub(curve[Math.min(i+1,curve.length-1)],curve[Math.max(0,i-1)]));
  if(!u||Math.abs(dot(t,u))>.999)u=Math.abs(t[0])<.8?[1,0,0]:[0,1,0];
  const w=unit(cross(t,u));u=cross(w,t);
  for(let j=0;j<n;j++){
   const a=2*Math.PI*j/n,b=i*n+j,c=i*n+(j+1)%n;
   p.push(add(v,add(mul(u,r*Math.cos(a)),mul(w,r*Math.sin(a)))));
   if(i)faces.push([b-n,c-n,c,b]);
  }
 });
 return [p,faces];
}

function meshes(model,points,opts){
 const list=[],index=new Map(),p=[],faces=[];
 const resolve=id=>{
  const v=points[id];
  if(!Array.isArray(v)||v.length!==3||!v.every(Number.isFinite))throw Error('Missing point '+id);
  return v;
 };
 for(const cell of Object.values(model.units)){
  if(['triangle','quad'].includes(cell.type)){
   faces.push(cell.points.map(id=>{
    if(!index.has(id))index.set(id,p.push(resolve(id))-1);
    return index.get(id)
   }));
  }else if(cell.type==='shell'){
   const guide=model.units[cell.strand],root=guide.points[0],delta=sub(resolve(root),model.points[root]);
   list.push([...tube([points[root],...guide.curve.map(v=>add(v,delta))],cell.outer),[60,38,32]]);
  }else if(opts.mode==='debug'&&['rigidHex','rigidTet','softHex','softTet'].includes(cell.type)){
   const sides=cell.points.length===4?['021','013','123','203']:['0321','4567','0154','1265','2376','3047'];
   list.push([cell.points.map(resolve),sides.map(f=>Array.from(f,Number)),
              cell.type.startsWith('rigid')?[52,182,182]:[207,95,94]]);
  }
 }
 if(faces.length&&opts.mode==='beauty'){
  let surface=[p,faces];
  for(let k=0;k<opts.level;k++)surface=refine(...surface);
  list.push([...surface,opts.color]);
 }
 if(!list.length)throw Error('No visible surface for '+opts.mode);
 return list;
}
function uint(n) {
  const b=Buffer.alloc(4);
  b.writeUInt32BE(n);
  return b;
}
function chunk(tag,payload) {
  const body=Buffer.concat([Buffer.from(tag),payload]);
  return Buffer.concat([uint(payload.length),body,uint(zlib.crc32(body))]);
}
function png(W,H,buf) {
  const ihdr=Buffer.concat([uint(W),uint(H),Buffer.from([8,6,0,0,0])]);
  const pixels=Buffer.from(buf.data.buffer);
  const scan=Buffer.alloc((4*W+1)*H);
  for(let j=0;j<H;j++)pixels.copy(scan,j*(4*W+1)+1,j*4*W,(j+1)*4*W);
  return Buffer.concat([Buffer.from('89504e470d0a1a0a','hex'),chunk('IHDR',ihdr),
    chunk('IDAT',zlib.deflateSync(scan)),chunk('IEND',Buffer.alloc(0))]);
}

function raster(list,size,project){
 const w=size*2,depth=new Float64Array(w*w).fill(-Infinity),rgb=new Uint8ClampedArray(w*w*3);
 const light=unit([-.5,-.65,.7]),half=unit(add(light,[0,0,1]));
 function triangle(a,b,c,na,nb,nc,color){
  const u=sub(b,a),v=sub(c,a),area=u[0]*v[1]-u[1]*v[0];
  if(Math.abs(area)<1e-9)return;
  const lo=k=>Math.max(0,Math.floor(Math.min(a[k],b[k],c[k])));
  const hi=k=>Math.min(w-1,Math.ceil(Math.max(a[k],b[k],c[k])));
  const x0=lo(0),x1=hi(0),y1=hi(1);
  for(let y=lo(1);y<=y1;y++)for(let x=x0;x<=x1;x++){
   const dx=x+.5-a[0],dy=y+.5-a[1];
   const s=(dx*v[1]-dy*v[0])/area,t=(dy*u[0]-dx*u[1])/area,r=1-s-t;
   if(Math.min(r,s,t)<-1e-8)continue;
   const i=y*w+x,z=a[2]+s*u[2]+t*v[2];
   if(z<=depth[i])continue;
   depth[i]=z;
   let n=unit(add(mul(na,r),add(mul(nb,s),mul(nc,t))));
   if(n[2]<0)n=mul(n,-1);
   const diffuse=.51+.49*Math.max(0,dot(n,light));
   const glint=19*Math.max(0,dot(n,half))**28+13*(1-n[2])**3;
   for(let j=0;j<3;j++)rgb[3*i+j]=color[j]*diffuse+glint;
  }
 }
 for(const [points,faces,color] of list){
  const p=points.map(project),norm=p.map(()=>[0,0,0]);
  for(const f of faces){
   const a=p[f[0]],b=p[f[1]],c=p[f[2]],d=p[f.at(-1)];
   const n=unit(cross(sub(c,a),sub(d,b)));
   for(const id of f)norm[id]=add(norm[id],n);
  }
  const ns=norm.map(unit);
  for(const f of faces)for(let i=2;i<f.length;i++){
   const [a,b,c]=[f[0],f[i-1],f[i]];
   triangle(p[a],p[b],p[c],ns[a],ns[b],ns[c],color);
  }
 }
 const data=new Uint8ClampedArray(4*size*size);
 for(let i=0;i<size*size;i++){
  const base=2*(i%size)+2*w*Math.floor(i/size);
  let count=0,r=0,g=0,b=0;
  for(const offset of [0,1,w,w+1]){
   const j=base+offset;
   if(depth[j]===-Infinity)continue;
   count++;r+=rgb[3*j];g+=rgb[3*j+1];b+=rgb[3*j+2];
  }
  if(count)data.set([r/count,g/count,b/count,count*255/4],i*4);
 }
 return png(size,size,{data});
}

function render(model,frames,dest,options={}){
 const o={size:640,mode:'beauty',level:1,color:[242,177,146],right:[1,0,0],up:[0,1,0],...options};
 const vec=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite);
 if(model.format!=='BFS-Units/1'||!frames.length||!['beauty','debug'].includes(o.mode)||
    ![0,1,2].includes(o.level)||!Number.isInteger(o.size)||o.size<32||o.size>2048||
    !vec(o.right)||!vec(o.up)||!vec(o.color)||o.color.some(c=>c<0||c>255))
  throw Error('Invalid render settings');
 const right=unit(o.right),front=unit(cross(right,unit(o.up))),up=cross(front,right);
 if(Math.hypot(...up)<.99)throw Error('Degenerate camera');
 let x0=Infinity,y0=Infinity,x1=-Infinity,y1=-Infinity;
 // One camera across the clip. Skin refinement uses convex combinations.
 for(const frame of frames)for(const [p] of meshes(model,frame,{...o,level:0}))
  for(const v of p){
   const x=dot(v,right),y=dot(v,up);
   x0=Math.min(x0,x);x1=Math.max(x1,x);y0=Math.min(y0,y);y1=Math.max(y1,y);
  }
 const scale=1.8*o.size/Math.max(x1-x0,y1-y0);
 if(!Number.isFinite(scale))throw Error('Empty projection');
 const project=v=>[o.size+scale*(dot(v,right)-(x0+x1)/2),
                   o.size-scale*(dot(v,up)-(y0+y1)/2),scale*dot(v,front)];
 fs.mkdirSync(dest,{recursive:true});
 frames.forEach((points,i)=>{
  const image=raster(meshes(model,points,o),o.size,project);
  fs.writeFileSync(path.join(dest,String(i+1).padStart(3,'0')+'.png'),image);
 });
}
module.exports={render,meshes,refine};
if(require.main===module){
 const [file,dest,config,trace]=process.argv.slice(2);
 const model=JSON.parse(fs.readFileSync(file));
 const opts=config?JSON.parse(fs.readFileSync(config)):{};
 const frames=trace?fs.readFileSync(trace,'utf8').trim().split(/\r?\n/).map(line=>{
  const {ok,result:r}=JSON.parse(line);
  if(!ok||r.converged===false)throw Error('Solver failed');
  return r;
 }).filter(r=>r.points&&!(r.timeS===0&&r.substeps===undefined)).map(r=>r.points):[model.points];
 render(model,frames,dest,opts);
}
