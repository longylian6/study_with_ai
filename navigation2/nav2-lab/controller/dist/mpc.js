/* Small-angle, fixed-forward-speed tracking MPC; deterministic box-constrained QP.
 * Coordinate minimization is for the browser lesson, not a Nav2 plugin or OSQP binding. */
(function(root){
'use strict';
const clip=(v,a,b)=>Math.max(a,Math.min(b,v));
function predict(w,p){let y=0,yaw=p.yaw;const path=[{x:0,y,yaw}];for(let t=0;t<w.length;t++){y+=p.speed*p.dt*yaw;yaw+=p.dt*w[t];path.push({x:(t+1)*p.speed*p.dt,y,yaw})}return path}
function objective(w,p){const path=predict(w,p);let cost=0,previous=0;for(let t=0;t<w.length;t++){const a=path[t+1];cost+=p.q*(a.y-p.offset)**2+p.qYaw*a.yaw**2+p.r*w[t]**2+p.s*(w[t]-previous)**2;previous=w[t]}return cost+p.terminal*(path.at(-1).y-p.offset)**2}
function solve(p){const n=p.n,H=Array.from({length:n},()=>Array(n).fill(0)),g=Array(n).fill(0);
 function term(a,b,weight){for(let i=0;i<n;i++){g[i]+=weight*b*a[i];for(let j=0;j<n;j++)H[i][j]+=weight*a[i]*a[j]}}
 for(let i=1;i<=n;i++){
  const ay=Array.from({length:n},(_,j)=>j<i-1?p.speed*p.dt*p.dt*(i-1-j):0),at=Array.from({length:n},(_,j)=>j<i?p.dt:0);
  term(ay,i*p.speed*p.dt*p.yaw-p.offset,p.q+(i===n?p.terminal:0));term(at,p.yaw,p.qYaw);
 }
 for(let i=0;i<n;i++){const a=Array(n).fill(0);a[i]=1;term(a,0,p.r);if(i)a[i-1]=-1;term(a,0,p.s)}
 const w=Array(n).fill(0),initialCost=objective(w,p),history=[{controls:[...w],path:predict(w,p),cost:initialCost,iteration:0}];let count=0,converged=false;
 for(let it=1;it<=p.iterations;it++){let change=0;for(let i=0;i<n;i++){let b=g[i];for(let j=0;j<n;j++)if(j!==i)b+=H[i][j]*w[j];const next=clip(-b/Math.max(H[i][i],1e-12),-p.maxW,p.maxW);change=Math.max(change,Math.abs(next-w[i]));w[i]=next}count=it;
  const done=change<1e-8;if([1,2,5,10,20,40,80].includes(it)||done||it===p.iterations)history.push({controls:[...w],path:predict(w,p),cost:objective(w,p),iteration:it});
  if(done){converged=true;break}
 }
 return {controls:w,path:predict(w,p),cost:objective(w,p),initialCost,history,iterations:count,converged};
}
const api={solve,predict,objective};root.TrackingMPC=api;if(typeof module!=='undefined'&&module.exports)module.exports=api;
})(typeof globalThis!=='undefined'?globalThis:this);
