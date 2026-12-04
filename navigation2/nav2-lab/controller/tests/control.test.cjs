const {test}=require('node:test');
const assert=require('node:assert/strict');
const C=require('../dist/control.js');
const base={yaw:0,offset:0,obstacle:false,speed:.5,lookahead:1.2,weight:5,temperature:.3,heading:.5};
test('straight pursuit and graceful produce no turning on aligned straight path',()=>{
 for(const id of ['rpp','graceful']){const r=C.compute(id,{...base,heading:0});assert.ok(r.command.v>0);assert.ok(Math.abs(r.command.w)<1e-9)}
});
test('pursuit turns toward left target and curvature limits speed',()=>{
 const r=C.compute('rpp',{...base,offset:1,lookahead:.6});assert.ok(r.command.w>0);assert.ok(r.command.v<base.speed);
});
test('DWB chooses lowest valid score; MPPI forms a normalized weighted control',()=>{
 const d=C.compute('dwb',{...base,offset:.4});assert.equal(d.best.score,Math.min(...d.candidates.filter(c=>c.valid).map(c=>c.score)));
 const r=C.compute('mppi',{...base,offset:.4});assert.ok(Math.abs(r.candidates.reduce((s,c)=>s+c.weight,0)-1)<1e-9);
 assert.ok(Math.abs(r.command.v-r.candidates.reduce((s,c)=>s+c.weight*c.controls[0].v,0))<1e-9);
});
test('shim rotates above threshold and delegates below it',()=>{
 assert.equal(C.compute('shim',{...base,yaw:1.2}).phase,'rotate');
 assert.equal(C.compute('shim',base).phase,'track');
});
test('shim teaching commands respect the Qilin FollowPathRPP rotation speed in both directions',()=>{
 for(const yaw of [-1.2,1.2]){
  const r=C.compute('shim',{...base,yaw});
  assert.deepEqual(r.command,{v:0,w:-Math.sign(yaw)*1.0});
 }
});
test('all controllers return finite outputs and reject predicted collisions',()=>{
 for(const id of ['dwb','mppi','rpp','graceful','shim']){
  const r=C.compute(id,{...base,obstacle:true});assert.ok(Number.isFinite(r.command.v)&&Number.isFinite(r.command.w));
  assert.ok(r.trajectory.length>1);if(!r.safe)assert.deepEqual(r.command,{v:0,w:0});
 }
});
test('Graceful responds to target orientation independently of target position',()=>{
 const aligned=C.compute('graceful',{...base,heading:0});
 const rotated=C.compute('graceful',{...base,heading:.6});
 assert.notEqual(rotated.command.w,aligned.command.w);
});
test('MPPI lower temperature concentrates probability mass',()=>{
 const cold=C.compute('mppi',{...base,offset:.6,temperature:.05});
 const warm=C.compute('mppi',{...base,offset:.6,temperature:2});
 assert.ok(Math.max(...cold.candidates.map(c=>c.weight))>Math.max(...warm.candidates.map(c=>c.weight)));
});
test('accepted controls keep predicted circular footprint clear of obstacle',()=>{
 for(const id of ['dwb','mppi','rpp','graceful','shim']){
  const r=C.compute(id,{...base,obstacle:true});
  if(r.safe)assert.ok(r.trajectory.every(p=>Math.hypot(p.x-r.scene.obstacle.x,p.y-r.scene.obstacle.y)>r.scene.obstacle.r+C.RADIUS));
 }
 const blocked=C.compute('rpp',{...base,obstacle:true});
 assert.equal(blocked.safe,false);assert.deepEqual(blocked.command,{v:0,w:0});
});
