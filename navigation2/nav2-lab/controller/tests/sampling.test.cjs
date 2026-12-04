const {test}=require('node:test');
const assert=require('node:assert/strict');
const S=require('../dist/sampling.js');
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-9,`${a} vs ${b}`);
test('Standard and LimitedAccel use sim_time and sim_period for reachable windows',()=>{
 const standard=S.example('standard'),limited=S.example('limited');
 assert.deepEqual(standard.bounds,[[0,.8],[-1.2,1.2]]);
 near(limited.bounds[0][0],.25);near(limited.bounds[0][1],.35);
 near(limited.bounds[1][0],.1);near(limited.bounds[1][1],.3);
 assert.ok(standard.samples.some(s=>Math.abs(s[0]-.3)<1e-9&&Math.abs(s[1]-.5)<1e-9));
 assert.ok(!limited.samples.some(s=>Math.abs(s[1]-.5)<1e-9));
});
test('one-axis iterator includes endpoints, inserts crossed zero and collapses fixed axes',()=>{
 const samples=S.axis(.1,-1,1,1,-1,2,4);assert.equal(samples.length,5);samples.forEach((v,i)=>near(v,[-1,-1/3,0,1/3,1][i]));
 assert.deepEqual(S.axis(0,0,0,0,0,1,5),[0]);
});
test('reachable bounds clamp current speed before projecting toward limits',()=>{
 const samples=S.axis(2,0,1,.5,-.5,.1,3);
 near(samples[0],.95);near(samples.at(-1),1);
});
