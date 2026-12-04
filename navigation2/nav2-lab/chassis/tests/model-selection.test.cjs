const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
test('switching chassis keeps all model tabs visible and selects only related sections',()=>{
 const source=fs.readFileSync(require.resolve('../dist/app.js'),'utf8');
 const start=source.indexOf('function setModel(id) {');
 const selection=source.slice(start,source.indexOf("  $('#modelSummary')",start))+'}';
 const make=(id)=>({dataset:{model:id},hidden:false,classList:{toggle(){}},setAttribute(){}});
 const ids=['differential','ackermann','mecanum','four_wheel_steer'];
 const buttons=ids.map(make),sections=ids.map(make);
 const sandbox={renderGeometry(){},state:{},M:{byId:id=>({id})},model:()=>({}),$$:selector=>selector==='#modelTabs button'?buttons:selector==='section[data-model]'?sections:[...buttons,...sections]};
 vm.createContext(sandbox);vm.runInContext(selection,sandbox);
 for(const id of ids){sandbox.setModel(id);assert.ok(buttons.every(b=>!b.hidden),'all model buttons must remain available');assert.deepEqual(sections.filter(s=>!s.hidden).map(s=>s.dataset.model),[id]);}
});
test('geometry follows selected chassis reference point and wheel layout',()=>{
 const K=require('../dist/kinematics.js');
 const M=require('../dist/models.js');
 const source=fs.readFileSync(require.resolve('../dist/app.js'),'utf8');
 const start=source.indexOf('function renderGeometry() {');
 assert.ok(start>=0,'geometry must update when selecting a chassis');
 const end=source.indexOf('\nfunction setModel(',start);
 const nodes={'#geometryDescription':{},'#geometryRows':{}};
 let current;
 const sandbox={P:K.DEFAULTS,model:()=>current,$:id=>nodes[id],renderMath(){}};
 vm.createContext(sandbox);vm.runInContext(source.slice(start,end),sandbox);
 for(const id of ['differential','ackermann','mecanum','four_wheel_steer']){
  current=M.byId(id);sandbox.renderGeometry();
  const html=nodes['#geometryRows'].innerHTML;
  assert.equal((html.match(/<tr>/g)||[]).length,id==='differential'?2:4);
  if(id==='differential'){assert.ok(!html.includes('FL'));assert.match(nodes['#geometryDescription'].innerHTML,/驱动轮轴中心/);}
  if(id==='ackermann')assert.match(nodes['#geometryDescription'].innerHTML,/后轴中心/);
 }
});
