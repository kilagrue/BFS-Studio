// Node >=22.2. Pipe bfs-units JSONL output to this offline rasterizer.
const fs = require('node:fs');
const path = require('node:path');
const zlib = require('node:zlib');
const model = process.argv[3] || path.join(__dirname,'finger_shell.bfsu');
const {units,points:rest} = JSON.parse(fs.readFileSync(model));
const material = process.argv[4] ? JSON.parse(fs.readFileSync(process.argv[4])) : {};
const {rollDeg=16, nailUV={}, cutFaces=[]} = material;
for(const [key,uv] of Object.entries(nailUV)){
  if(units[key]?.type!=='quad' || !Array.isArray(uv) || uv.length!==4 ||
     !uv.every(pair=>Array.isArray(pair)&&pair.length===2&&pair.every(Number.isFinite)))
    throw Error('Invalid nail binding: '+key);
}
const rows = fs.readFileSync(0,'utf8').trim().split(/\r?\n/).map(x => JSON.parse(x));
// startPose is an initialization response, not an animation frame.
if(rows[1]?.ok && rows[1].result?.timeS===0 && rows[1].result.converged &&
   rows[1].result.substeps===undefined) rows.splice(1,1);
const hand=material.view==='hand';
const steps=process.argv[5]===undefined?(hand?31:41):Number(process.argv[5]);
if(!Number.isSafeInteger(steps)||steps<1)throw Error('Invalid expected frame count');
if (rows.length !== steps+1 || rows.some(x => !x.ok)) throw Error('Expected a load and '+steps+' successful steps');
const dest = process.argv[2] || 'finger_frames';
const W=hand?800:1000,H=hand?840:470,buf={data:new Uint8ClampedArray(4*W*H)},depth=new Float32Array(W*H);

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
// Procedural nail bed, pale free edge and lunula in skin-local coordinates.
function nail(u,v,skin){
 const radius=Math.pow(Math.abs(u)**3.6+Math.abs(v)**3.6,1/3.6);
 if(radius>1.035)return skin;
 if(radius>1)return [198,115,104];
 if(u>.78-.16*v*v)return [255,237,216];
 if(u<-.94+.25*Math.sqrt(Math.max(0,1-1.6*v*v)))return [255,212,202];
 const glint=25*Math.exp(-18*(v-.28)**2);
 return [255,174+glint,176+glint];
}
// Map longitudinal shortening to the two adjacent faces of each crease.
// Both share identical values on the seam, even with unequal cell lengths.
function foldMap(units,rest,bindings,areas){
 const map={};
 for(const {faces:[a,b],spanMM} of bindings){
  const left=units[a]?.points,right=units[b]?.points;
  if(units[a]?.type!=='quad'||units[b]?.type!=='quad'||
     left[3]!==right[0]||left[2]!==right[1]||!(spanMM>0))
   throw Error('Invalid crease binding: '+a);
  const strains=[areas[a]?.edgeStrain,areas[b]?.edgeStrain];
  if(!strains.every(v=>v?.length===4&&v.every(Number.isFinite)))
   throw Error('Missing edge strain: '+a);
  const strength=[3,1].map(j=>Math.min(1,Math.max(0,
    -(strains[0][j]+strains[1][j])/.14)));
  for(const key of [a,b]){
   const coords=units[key].points.map((id,i)=>{
    const edge=i===0||i===3?0:1;
    const [x,,z]=rest[id];
    return [x-rest[right[edge]][0],z/spanMM,strength[edge]];
   });
   (map[key]??=[]).push(coords);
  }
 }
 return map;
}
function wrinkle(d,t,s){
 if(Math.abs(d)>3 || s<=0)return 1;
 const x=d-.52*t*t;
 const ridge=(offset,width)=>Math.exp(-(((x-offset)/width)**2));
 return 1+s*(.13*ridge(.52,.33)-.36*ridge(0,.31)-.13*ridge(-1.03,.24));
}
function face(a,b,c,color,na,nb,nc,uv,folds,offset){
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
  if(folds)for(const coords of folds){
   const interp=q=>(1-f-h)*coords[offset][q]+f*coords[offset+1][q]+h*coords[(offset+2)%4][q];
   shade*=wrinkle(interp(0),interp(1),interp(2));
  }
  let pigment=color;
  if(uv){
   const sample=q=>(1-f-h)*uv[0][q]+f*uv[1][q]+h*uv[2][q];
   pigment=nail(sample(0),sample(1),color);
  }
  for(let q=0;q<3;q++)buf.data[4*k+q]=pigment[q]*shade;
  buf.data[4*k+3]=255;
 }
}

function render(p,cut,hit,areas) {
 const folds=foldMap(units,rest,material.creases||[],areas);
 const theta=(hand?(cut?180-rollDeg:rollDeg):(cut?16:rollDeg))*Math.PI/180;
 depth.fill(-Infinity);buf.data.fill(0);
 function project(k){
  const [x,y,z]=p[k],u=(y-22)*Math.cos(theta)-z*Math.sin(theta),v=(y-22)*Math.sin(theta)+z*Math.cos(theta);
  if(hand){
   const c=Math.cos(theta),s=Math.sin(theta);
   const horizontal=(z+28)*c+y*s;
   const px=400+4.3*horizontal,py=442-4.3*x;
   if(!(px>=1 && px<W-1 && py>=1 && py<H-1))
    throw Error('Hand point outside frame: '+k);
   return [px,py,4.3*((z+28)*s-y*c)];
  }
  return [215+6.3*(.96*x-.28*v),250+6.3*u,6.3*(.96*v+.28*x)]
 }
 // Accumulate unit face normals only on the skin. Leave rigid edges sharp.
 const normals={};
 for(const o of Object.values(units)){
  if(o.type!=='quad'&&o.type!=='triangle')continue;
  const [a,b,c,d]=o.points.map(project),first=normal(a,b,c),second=d?normal(c,d,a):[0,0,0];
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
  if(!rigid&&o.type!=='quad'&&o.type!=='triangle')continue;
  if(!hand&&cut&&(id.startsWith('skin_near')||cutFaces.includes(id)))continue;
  const col=hand?(rigid?[78,184,170]:[246,181,150]):rigid?(id==='stop'?[120,151,186]:[97,229,199]):(hit&&(id==='skin_tip'||id.startsWith('end_'))?[255,155,70]:[255,177,154]);
  for(const f of rigid?['0321','4567','0154','1265','2376','3047']:o.type==='triangle'?['012']:['0123']){
   const [a,b,c,d]=[...f].map(j=>project(o.points[j]));
   const [na,nb,nc,nd]=rigid?[]:o.points.map(k=>normals[k]);
   const uv=nailUV[id];
   face(a,b,c,col,na,nb,nc,uv,folds[id],0);
   if(d)face(c,d,a,col,nc,nd,na,uv&&[uv[2],uv[3],uv[0]],folds[id],2);
  }
 }

}
for(const mode of (hand?['back','palm']:['skin','cutaway'])){
  const dir=path.join(dest,mode);
  fs.mkdirSync(dir,{recursive:true});
  rows.slice(1).forEach(({result:r},i)=>{
    const cut=mode==='cutaway'||mode==='palm';
    render(r.points,cut,cut && r.boneContacts.some(c=>c.bone==='stop'),r.skinAreas);
    fs.writeFileSync(path.join(dir,String(i+1).padStart(3,'0')+'.png'),png());
  });
}
