const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path');
const {meshes,render}=require('../units/render.cjs');
const model=require('node:fs').readFileSync(path.join(__dirname,'../examples/four.bfsu'),'utf8');
const m=JSON.parse(model), before=JSON.stringify(m);
const beauty={mode:'beauty',level:1,color:[200,140,90]};
const surfaces=meshes(m,m.points,beauty);
assert.equal(surfaces.length,2); // one shell and the skin
assert.equal(surfaces[1][1].length,7);
assert.equal(meshes(m,m.points,{mode:'debug'}).length,5);
assert.equal(JSON.stringify(m),before);
const dir=fs.mkdtempSync(path.join(require('node:os').tmpdir(),'bfs-test-'));
try {
 const opts={size:96,right:[1,0,-1],up:[0,1,1]};
 render(m,[m.points,m.points],dir,opts);
 const read=i=>fs.readFileSync(path.join(dir,'00'+i+'.png'));
 assert.deepEqual(read(1),read(2));
 const original=read(1);
 const edited={...m.points,a:[1000,0,0]};
 render(m,[edited],dir,opts);
 assert.deepEqual(original,read(1)); // a rigid-only point cannot change beauty pixels
 render(m,[edited],dir,{...opts,mode:'debug'});
 assert.notDeepEqual(original,read(1));
 assert.throws(()=>render(m,[{}],dir,opts));
 assert.throws(()=>render(m,[m.points],dir,{up:[1,0,0]}));
} finally {fs.rmSync(dir,{recursive:true});}
