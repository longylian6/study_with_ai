const {test}=require('node:test');const assert=require('node:assert/strict');
const P=require('../dist/pipeline.js');
test('smoother obeys acceleration, signed deceleration and absolute bounds',()=>{
 assert.equal(P.smooth([0,0],[2,0],{dt:.1,accel:.5,decel:1,max:1,deadband:0,scale:false}).internal[0],.05);
 assert.ok(Math.abs(P.smooth([.5,0],[-1,0],{dt:.1,accel:.5,decel:1,max:1,deadband:0,scale:false}).internal[0]-.4)<1e-9);
});
test('proportional smoothing scales velocity increments, not absolute velocities',()=>{
 const r=P.smooth([0,0],[1,1],{dt:.1,accel:.5,decel:1,max:1,deadband:0,scale:true});
 assert.deepEqual(r.internal,[.05,.05]);
});
test('deadband applies to publication after preserving internal smoothed state',()=>{
 const r=P.smooth([0,0],[.5,0],{dt:.1,accel:.5,decel:1,max:1,deadband:.1,scale:false});
 assert.equal(r.internal[0],.05);assert.equal(r.output[0],0);
});
test('monitor stop overrides smoothed command immediately; threshold is strictly greater',()=>{
 assert.deepEqual(P.monitor([.5,.4],{action:'stop',distance:.3,points:4}).output,[0,0]);
 assert.deepEqual(P.monitor([.5,.4],{action:'stop',distance:.3,points:3}).output,[.5,.4]);
});
test('slowdown scales all components and approach uses time-to-collision',()=>{
 assert.deepEqual(P.monitor([.5,.4],{action:'slowdown',distance:.8,points:4}).output,[.15,.12]);
 const r=P.monitor([.5,0],{action:'approach',distance:.7,points:4});assert.ok(Math.abs(r.output[0]-.25)<1e-9);
});
test('pipeline timeout ramps smoother down and final disconnection activates watchdog',()=>{
 const config={speed:.7,accel:.5,decel:1,deadband:0,scale:false,distance:.3,points:5,action:'stop'};
 const timed=P.simulate({...config,scenario:'timeout'});assert.equal(timed.at(-1).smooth,0);
 const stop=P.simulate({...config,scenario:'obstacle'});const first=stop.find(s=>s.t>=3);assert.ok(first.smooth>0);assert.equal(first.safe,0);
 const disconnected=P.simulate({...config,scenario:'disconnect'});assert.equal(disconnected.at(-1).base,0);assert.ok(disconnected.some(r=>r.watchdog));
});
