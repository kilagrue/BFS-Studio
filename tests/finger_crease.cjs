// Run the self-contained replay's rasterizer in memory, without a browser.
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const html = fs.readFileSync(path.join(__dirname,'../examples/finger_contour.html'),'utf8');
const ctx = new Proxy({
  createImageData:(w,h)=>({data:new Uint8ClampedArray(w*h*4)})
},{get:(obj,key)=>obj[key]||(()=>{})});
const controls = {
  panel:{getContext:()=>ctx},seek:{value:0},play:{},frame:{},roll:{value:37},
  cut:{checked:false},base:{checked:false},zoom:{checked:false},
  nail:{checked:true},fold:{checked:true}
};
const context = vm.createContext({
  document:{getElementById:id=>controls[id]},
  requestAnimationFrame:()=>{},performance:{now:()=>0}
});
vm.runInContext(html.split('<script>')[1].split('</script>')[0],context);
function frame(i,fold){
  controls.fold.checked=fold;
  return Buffer.from(vm.runInContext('render('+i+'); buf.data',context));
}
assert.deepEqual(frame(0,true),frame(0,false));
const flex=frame(20,true),plain=frame(20,false);
let changed=0;
for(let i=0;i<flex.length;i+=4){
  assert.equal(flex[i+3],plain[i+3]);
  if(flex[i]!==plain[i])changed++;
}
assert(changed>50);
assert.deepEqual(frame(40,true),frame(40,false));
console.log('Pixels shaded at peak flexion:',changed);
