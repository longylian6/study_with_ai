(function(root){
'use strict';
const clip=(x,a,b)=>Math.max(a,Math.min(b,x));
function smooth(current,target,p){
 const desired=[clip(target[0],-p.max,p.max),clip(target[1],-1.5,1.5)];
 const limits=desired.map((v,i)=>((Math.abs(v)>=Math.abs(current[i])&&v*current[i]>=0)?(i===0?p.accel:1.2):(i===0?p.decel:1.8))*p.dt);
 const eta=p.scale?Math.min(1,...desired.map((v,i)=>Math.abs(v-current[i])>limits[i]?limits[i]/Math.abs(v-current[i]):1)):1;
 const internal=desired.map((v,i)=>current[i]+clip(eta*(v-current[i]),-limits[i],limits[i]));
 return {internal,output:internal.map((v,i)=>Math.abs(v)<(i===0?p.deadband:0)?0:v),eta};
}
function monitor(velocity,p){let ratio=1,reason='通行',ttc=null;
 if(p.points>3){
  if(p.action==='stop'&&p.distance<.6){ratio=0;reason='stop：进入停止区'}
  if(p.action==='slowdown'&&p.distance<1){ratio=.3;reason='slowdown：进入减速区'}
  if(p.action==='approach'&&velocity[0]>0){ttc=Math.max(0,p.distance-.2)/velocity[0];if(ttc<2){ratio=ttc/2;reason='approach：预测碰撞时间不足 2 s'}}
 }
 return {output:velocity.map(v=>v*ratio),ratio,reason,ttc};
}
function simulate(p){const rows=[];let state=[0,0],base=0,lastMessage=0;
 for(let i=0;i<=160;i++){const t=i*.05;const active=t>=.5,timeout=p.scenario==='timeout'&&t>5;
  const raw=active?p.speed:0,desired=timeout?0:raw;
  const r=smooth(state,[desired,0],{...p,dt:.05,max:.8});state=r.internal;
  const present=p.scenario==='obstacle'&&t>=3;
  const m=monitor(r.output,{...p,points:present?p.points:0});
  const disconnected=p.scenario==='disconnect'&&t>=3;
  if(!disconnected){base=m.output[0];lastMessage=t}
  const watchdog=t-lastMessage>.5;if(watchdog)base=0;
  rows.push({t,raw:p.scenario==='timeout'&&t>4?null:raw,target:desired,smooth:r.output[0],safe:disconnected?null:m.output[0],base,watchdog,reason:disconnected?(watchdog?'底盘指令超时 → 轮速归零':'末级断流 → 等待超时'):timeout?'上游超时 → 平滑减速':m.reason,ratio:m.ratio,obstacle:present,ttc:m.ttc});
 }
 return rows;
}
const api={smooth,monitor,simulate};root.SpeedPipeline=api;if(typeof module!=='undefined'&&module.exports)module.exports=api;
})(typeof globalThis!=='undefined'?globalThis:this);
