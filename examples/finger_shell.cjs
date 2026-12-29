// Node >=22.2. Pipe bfs-units JSONL output to this offline rasterizer.
const fs = require('node:fs');
const path = require('node:path');
const zlib = require('node:zlib');
const {units} = JSON.parse(fs.readFileSync(path.join(__dirname,'finger_shell.bfsu')));
const rows = fs.readFileSync(0,'utf8').trim().split(/\r?\n/).map(x => JSON.parse(x));
if (rows.length !== 42 || rows.some(x => !x.ok)) throw Error('Expected a load and 41 successful steps');
const dest = process.argv[2] || 'finger_frames';
const W=1000,H=470,buf={data:new Uint8ClampedArray(4*W*H)},depth=new Float32Array(W*H);

function uint(n) {
  const b=Buffer.alloc(4);
  b.writeUInt32BE(n);
  return b;
}
function chunk(tag,payload) {
  const body=Buffer.concat([Buffer.from(tag),payload]);
  return Buffer.concat([uint(payload.length),body,uint(zlib.crc32(body))]);
}
function png() {
  const ihdr=Buffer.concat([uint(W),uint(H),Buffer.from([8,6,0,0,0])]);
  const pixels=Buffer.from(buf.data.buffer);
  const scan=Buffer.alloc((4*W+1)*H);
  for(let j=0;j<H;j++)pixels.copy(scan,j*(4*W+1)+1,j*4*W,(j+1)*4*W);
  return Buffer.concat([Buffer.from('89504e470d0a1a0a','hex'),chunk('IHDR',ihdr),
    chunk('IDAT',zlib.deflateSync(scan)),chunk('IEND',Buffer.alloc(0))]);
}
function normal(a,b,c){
 const u=b[0]-a[0],v=b[1]-a[1],w=b[2]-a[2],l=c[0]-a[0],m=c[1]-a[1],n=c[2]-a[2];
 const x=v*n-w*m,y=w*l-u*n,z=u*m-v*l,t=Math.hypot(x,y,z)||1;
 return [x/t,y/t,z/t];
}
function face(a,b,c,color,na,nb,nc){
 const [x,y,z]=a, u=b[0]-x,v=b[1]-y,w=b[2]-z,l=c[0]-x,m=c[1]-y,n=c[2]-z;
 const det=u*m-v*l;if(Math.abs(det)<1e-6)return;
 const nx=v*n-w*m,ny=w*l-u*n,len=Math.hypot(nx,ny,det);
 const light=.59+.41*Math.max(0,Math.sign(det)*(-.32*nx-.68*ny+.65*det)/len);
 const x0=Math.max(0,Math.floor(Math.min(x,b[0],c[0]))),x1=Math.min(W-1,Math.ceil(Math.max(x,b[0],c[0])));
 const y0=Math.max(0,Math.floor(Math.min(y,b[1],c[1]))),y1=Math.min(H-1,Math.ceil(Math.max(y,b[1],c[1])));
 for(let j=y0;j<=y1;j++)for(let i=x0;i<=x1;i++){
  const f=((i-x)*m-(j-y)*l)/det,h=((j-y)*u-(i-x)*v)/det;
  if(f<0||h<0||f+h>1)continue;
  const d=z+w*f+n*h,k=j*W+i;
  if(d<=depth[k])continue;
  depth[k]=d;
  let shade=light;
  if(na){
   const blend=q=>(1-f-h)*na[q]+f*nb[q]+h*nc[q];
   const X=blend(0),Y=blend(1),Z=blend(2);
   const diffuse=Math.max(0,(-.25*X-.65*Y+.72*Z)/(Math.sqrt(X*X+Y*Y+Z*Z)||1));
   shade=.52+.48*diffuse+.08*diffuse**18;
  }
  for(let q=0;q<3;q++)buf.data[4*k+q]=color[q]*shade;
  buf.data[4*k+3]=255;
 }
}

function render(p,cut,hit) {
 const theta=16*Math.PI/180;
 depth.fill(-Infinity);buf.data.fill(0);
 function project(k){
  const [x,y,z]=p[k],u=(y-22)*Math.cos(theta)-z*Math.sin(theta),v=(y-22)*Math.sin(theta)+z*Math.cos(theta);
  return [215+6.3*(.96*x-.28*v),250+6.3*u,6.3*(.96*v+.28*x)]
 }
 // Accumulate unit face normals only on the skin. Leave rigid edges sharp.
 const normals={};
 for(const o of Object.values(units)){
  if(o.type!=='quad')continue;
  const [a,b,c,d]=o.points.map(project),first=normal(a,b,c),second=normal(c,d,a);
  for(const key of o.points){
   const sum=normals[key]??=[0,0,0];
   for(let q=0;q<3;q++)sum[q]+=first[q]+second[q];
  }
 }
 for(const sum of Object.values(normals)){
  const len=Math.hypot(...sum)||1;
  for(let q=0;q<3;q++)sum[q]/=len;
 }
 for(const [id,o] of Object.entries(units)){
  const rigid=o.type==='rigidHex';
  if(!rigid&&o.type!=='quad')continue;
  if(cut&&id.startsWith('skin_near'))continue;
  const col=rigid?(id==='stop'?[120,151,186]:[97,229,199]):(hit&&id==='skin_tip'?[255,155,70]:[255,177,154]);
  for(const f of rigid?['0321','4567','0154','1265','2376','3047']:['0123']){
   const [a,b,c,d]=[...f].map(j=>project(o.points[j]));
   const [na,nb,nc,nd]=rigid?[]:o.points.map(k=>normals[k]);
   face(a,b,c,col,na,nb,nc);face(c,d,a,col,nc,nd,na);
  }
 }

}
for(const mode of ['skin','cutaway']){
  const dir=path.join(dest,mode);
  fs.mkdirSync(dir,{recursive:true});
  rows.slice(1).forEach(({result:r},i)=>{
    const cut=mode==='cutaway';
    render(r.points,cut,cut && r.boneContacts.some(c=>c.bone==='stop'));
    fs.writeFileSync(path.join(dir,String(i+1).padStart(3,'0')+'.png'),png());
  });
}
