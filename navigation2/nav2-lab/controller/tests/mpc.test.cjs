const {test}=require('node:test');
const assert=require('node:assert/strict');
const M=require('../dist/mpc.js');
const near=(a,b,e=1e-6)=>assert.ok(Math.abs(a-b)<e,`${a} vs ${b}`);
test('three-step MPC matches the analytic solution of the worked example',()=>{
 const r=M.solve({n:3,dt:1,speed:1,offset:.3,yaw:0,q:0,qYaw:0,terminal:1,r:1,s:0,maxW:.2,iterations:120});
 near(r.controls[0],.1);near(r.controls[1],.05);near(r.controls[2],0);near(r.cost,.015);
 near(r.path.at(-1).y,.25);near(r.path.at(-1).yaw,.15);
});
test('MPC respects angular bounds, reduces objective and has finite predictions',()=>{
 const r=M.solve({n:24,dt:.1,speed:.5,offset:1,yaw:0,q:5,qYaw:.8,terminal:10,r:.2,s:.1,maxW:.4,iterations:80});
 assert.ok(r.controls.every(w=>Math.abs(w)<=.4+1e-10));assert.ok(r.cost<r.initialCost);
 assert.ok(r.history.every((v,i)=>!i||v.cost<=r.history[i-1].cost+1e-9));assert.equal(r.path.length,25);
});
test('straight aligned path needs zero angular control; next period reoptimizes',()=>{
 const a=M.solve({n:3,dt:1,speed:1,offset:0,yaw:0,q:0,qYaw:0,terminal:1,r:1,s:0,maxW:.2,iterations:120});
 a.controls.forEach(w=>near(w,0));
 const b=M.solve({n:3,dt:1,speed:1,offset:.3,yaw:.1,q:0,qYaw:0,terminal:1,r:1,s:0,maxW:.2,iterations:120});
 b.controls.forEach(w=>near(w,0));
});
test('MPC integrates with controller output and collision validation',()=>{
 const C=require('../dist/control.js');const r=C.compute('mpc',{speed:.5,offset:.3,yaw:0,lookahead:1.2,weight:5,obstacle:false,horizon:12,mpcSmooth:.1,maxW:.6});
 assert.ok(r.safe);assert.equal(r.trajectory.length,13);assert.ok(Math.abs(r.command.w)<=.6);assert.ok(r.extra.cost<r.extra.initialCost);
 const hit=C.compute('mpc',{speed:.5,offset:0,yaw:0,lookahead:1.2,weight:5,obstacle:true,horizon:24,mpcSmooth:.1,maxW:.6});assert.equal(hit.safe,false);assert.deepEqual(hit.command,{v:0,w:0});
});
test('MPC content and reference NMPC equations render as LaTeX',()=>{
 const katex=require('../../vendor/katex/katex.min.js');const {lesson,example}=require('../dist/mpc-content.js');const R=require('../dist/mpc-reference.js');
 for(const row of lesson.stages)katex.renderToString(row[2],{throwOnError:true,strict:false});
 for(const row of example.steps)for(const tex of [...row.math,...row.symbols.map(x=>x[0])])katex.renderToString(tex,{throwOnError:true,strict:false});
 for(const row of R.rows)for(const tex of [...row.math,...row.exampleMath])katex.renderToString(tex,{throwOnError:true,strict:false});
 const f=R.fixture();near(f.states[1][0],.04);near(f.states[1][3],.41);near(f.states[3][4],.20040987017387565);near(f.total,.34839276650723183);assert.equal(f.states.length,4);
});
