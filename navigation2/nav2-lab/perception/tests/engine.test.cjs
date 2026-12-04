const {test}=require('node:test');
const assert=require('node:assert/strict');
const E=require('../dist/engine.js');

test('raytrace clears stale observations before all endpoints are marked',()=>{
  const old=E.grid(10,5);old.data[2*10+4]=254;
  const out=E.obstacle(old,[1,2],[[4,2],[7,2]]);
  assert.equal(out.data[2*10+4],254);
  assert.equal(out.data[2*10+7],254);
  const next=E.obstacle(old,[1,2],[[7,2]]);
  assert.equal(next.data[2*10+4],0);
  assert.equal(old.data[2*10+4],254);
});
test('max merge treats unknown as absence, not a numeric maximum',()=>{
  assert.equal(E.mergeCost(255,0),0);
  assert.equal(E.mergeCost(100,255),100);
  assert.equal(E.mergeCost(254,0),254);
  assert.equal(E.mergeCost(254,0,'overwrite'),0);
});
test('inflation decays with distance and leaves the input unchanged',()=>{
  const g=E.grid(11,9);g.data[4*11+5]=254;
  const out=E.inflate(g,{radius:4,inscribed:1,scaling:1});
  assert.equal(out.data[4*11+5],254);
  assert.equal(out.data[4*11+6],253);
  assert(out.data[4*11+7]>out.data[4*11+8]);
  assert.equal(out.data[4*11+10],0);
  assert.equal(g.data[4*11+6],0);
});
test('denoise respects four versus eight connectivity and keeps whole groups',()=>{
  const g=E.grid(5,5);g.data[6]=254;g.data[12]=254;g.data[4]=254;
  const four=E.denoise(g,2,4),eight=E.denoise(g,2,8);
  assert.equal(four.data.filter(v=>v===254).length,0);
  assert.equal(eight.data.filter(v=>v===254).length,2);
  assert.equal(g.data.filter(v=>v===254).length,3);
});
test('voxel projection uses strict marked and unknown thresholds',()=>{
  assert.equal(E.projectColumn([1,0,0],1,2),0);
  assert.equal(E.projectColumn([1,1,0],1,2),254);
  assert.equal(E.projectColumn([-1,-1,-1],1,2),255);
  assert.equal(E.projectColumn([-1,-1,0],1,2),0);
});
test('speed mask zero releases the limit, unknown holds, invalid output releases',()=>{
  assert.equal(E.speedLimit(0,{base:10,multiplier:1,percentage:true}).limit,0);
  assert.equal(E.speedLimit(-1,{previous:35}).limit,35);
  assert.equal(E.speedLimit(40,{base:0,multiplier:1,percentage:true}).limit,40);
  assert.equal(E.speedLimit(40,{base:0,multiplier:.01,percentage:false}).limit,.4);
  assert.equal(E.speedLimit(100,{base:10,multiplier:1,percentage:true}).limit,0);
});
test('binary flips relative to default strictly above threshold and holds unknown',()=>{
  assert.equal(E.binaryState(50,{threshold:50,defaultState:false}).state,false);
  assert.equal(E.binaryState(51,{threshold:50,defaultState:false}).state,true);
  assert.equal(E.binaryState(51,{threshold:50,defaultState:true}).state,false);
  assert.equal(E.binaryState(-1,{previous:true}).state,true);
});
test('filter writes to combined only and is not inflated by preceding plugins',()=>{
  const cycle=E.pipeline({filters:true,radius:2});
  const primary=cycle.find(s=>s.id==='copy').grid;
  const final=cycle.find(s=>s.id==='filter').grid;
  assert.equal(primary.data[6*24+17],0);
  assert.equal(final.data[6*24+17],254);
  assert.equal(final.data[6*24+16],0);
  const plain=E.pipeline({filters:false,radius:2});
  assert(!plain.some(s=>s.id==='copy'||s.id==='filter'));
  assert.equal(primary.data[6*24+17],0);
});

test('Keepout rounds OccupancyGrid conversion and cannot erase an existing obstacle',()=>{
  const g=E.grid(3,1);g.data=[0,254,255];
  const mask={w:3,h:1,data:[40,0,-1]};
  assert.deepEqual(E.keepout(g,mask).data,[102,254,255]);
});
