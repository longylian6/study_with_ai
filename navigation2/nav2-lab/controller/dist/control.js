/* Small deterministic teaching models; source algorithms are documented in lessons.js. */
(function(root){
'use strict';
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
const DT=.1,N=24,RADIUS=.20;
function rollout(controls,yaw){const path=[{x:0,y:0,yaw}];for(const u of controls){const p=path.at(-1),t=p.yaw+u.w*DT;path.push({x:p.x+u.v*DT*Math.cos(p.yaw),y:p.y+u.v*DT*Math.sin(p.yaw),yaw:t})}return path}
const repeated=u=>Array.from({length:N},()=>({...u}));
function scene(p){return {path:Array.from({length:61},(_,i)=>({x:i*.06,y:p.offset})),target:{x:p.lookahead,y:p.offset,yaw:p.heading},obstacle:p.obstacle?{x:.95,y:.06,r:.22}:null}}
function valid(path,obstacle){return !obstacle||path.every(p=>Math.hypot(p.x-obstacle.x,p.y-obstacle.y)>obstacle.r+RADIUS)}
function score(path,u,p,s){const end=path.at(-1);const tracking=path.reduce((v,a)=>v+(a.y-p.offset)**2,0)/path.length;const goal=Math.hypot(end.x-2.4,end.y-p.offset);const obstacle=s.obstacle?path.reduce((v,a)=>v+Math.exp(-4*Math.max(0,Math.hypot(a.x-s.obstacle.x,a.y-s.obstacle.y)-s.obstacle.r-RADIUS)),0)/path.length:0;return {tracking,goal,obstacle,total:p.weight*tracking+goal+4*obstacle+.08*u.w*u.w}}
function pursuit(p,s){const c=Math.cos(p.yaw),sn=Math.sin(p.yaw),x=c*s.target.x+sn*s.target.y,y=-sn*s.target.x+c*s.target.y,k=2*y/Math.max(.0001,x*x+y*y);const v=p.speed*Math.min(1,1/(Math.max(.0001,Math.abs(k))*.9));return {v,w:v*k,k,x,y}}
function compute(id,p){const s=scene(p);let command={v:0,w:0},candidates=[],extra={},phase='track',best=null;
 if(id==='dwb'||id==='mppi'){
  let seed=48271;const random=()=>{seed=(seed*16807)%2147483647;return seed/2147483647};
  const gaussian=()=>Math.sqrt(-2*Math.log(Math.max(random(),1e-8)))*Math.cos(2*Math.PI*random());
  const nominal=pursuit(p,s);
  const count=id==='dwb'?45:64;
  for(let i=0;i<count;i++){
   const controls=id==='dwb'?repeated({v:p.speed*(.2+.8*Math.floor(i/9)/4),w:-1.6+(i%9)*.4}):Array.from({length:N},()=>({v:clamp(p.speed+gaussian()*.18,0,p.speed),w:clamp(nominal.w+gaussian()*.6,-1.8,1.8)}));
   const path=rollout(controls,p.yaw),parts=score(path,controls[0],p,s),ok=valid(path,s.obstacle);
   candidates.push({controls,path,score:parts.total,parts,valid:ok,weight:0});
  }
  const feasible=candidates.filter(c=>c.valid);best=feasible.reduce((a,c)=>!a||c.score<a.score?c:a,null);
  if(best&&id==='dwb')command={...best.controls[0]};
  if(best&&id==='mppi'){
   const weights=candidates.map(c=>c.valid?Math.exp(-(c.score-best.score)/p.temperature):0),sum=weights.reduce((a,b)=>a+b,0);
   candidates.forEach((c,i)=>c.weight=weights[i]/sum);
   const controls=Array.from({length:N},(_,t)=>candidates.reduce((u,c)=>({v:u.v+c.weight*c.controls[t].v,w:u.w+c.weight*c.controls[t].w}),{v:0,w:0}));
   command={...controls[0]};extra.controls=controls;
  }
  extra.validCount=feasible.length;
 }else if(id==='mpc'){
  const solver=root.TrackingMPC||(typeof require==='function'?require('./mpc.js'):null);
  const solved=solver.solve({n:p.horizon??24,dt:DT,speed:p.speed,offset:p.offset,yaw:p.yaw,q:p.weight,qYaw:.8,terminal:2*p.weight,r:.2,s:p.mpcSmooth??.1,maxW:p.maxW??1.2,iterations:80});
  extra={...solved,linearPath:solved.path,controls:solved.controls.map(w=>({v:p.speed,w}))};
  command={...extra.controls[0]};
  candidates=solved.history.map(h=>({path:h.path,controls:h.controls.map(w=>({v:p.speed,w})),valid:true,score:h.cost,weight:0,iteration:h.iteration}));
 }else if(id==='graceful'){
  const r=Math.hypot(s.target.x,s.target.y),line=-Math.atan2(s.target.y,s.target.x),phi=wrap(p.heading+line),delta=wrap(p.yaw+line),k=-(2*(delta-Math.atan(-3*phi))+(1+3/(1+(3*phi)**2))*Math.sin(delta))/Math.max(.001,r);
  let v=clamp(Math.min(p.speed/(1+.2*k*k),p.speed*r/1.5),.1,p.speed),w=clamp(k*v,-1,1);if(Math.abs(k)>1e-8)v=w/k;
  command={v,w};extra={r,phi,delta,k};
 }else if(id==='shim'){
  // Qilin target speed only; feedback ramp and stateful disengagement are explained below.
  const error=wrap(Math.atan2(s.target.y,s.target.x)-p.yaw);phase=Math.abs(error)>.785?'rotate':'track';command=phase==='rotate'?{v:0,w:Math.sign(error)*1.0}:pursuit(p,s);extra={error,threshold:.785,primary:'RPP'};
 }else{const u=pursuit(p,s);command=u;extra={...u}}
 command={v:command.v,w:command.w};
 const trajectory=rollout(extra.controls||repeated(command),p.yaw),safe=valid(trajectory,s.obstacle)&&(!(id==='dwb'||id==='mppi')||!!best);
 if(!safe)command={v:0,w:0};
 return {id,scene:s,command,trajectory,candidates,best,extra,phase,safe};
}
const api={compute,rollout,wrap,DT,N,RADIUS};root.ControlLab=api;if(typeof module!=='undefined'&&module.exports)module.exports=api;
})(typeof globalThis!=='undefined'?globalThis:this);
