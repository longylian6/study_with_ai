/* Mirrors reachable interval / uniform sampling in OneDVelocityIterator.
 * Illustrates configured windows; does not change the live DWB teaching engine. */
(function(root){
'use strict';
const clamp=(v,min,max)=>Math.max(min,Math.min(max,v));
function axis(current,min,max,accel,decel,time,count){
 current=clamp(current,min,max);
 const low=Math.max(min,current+decel*time),high=Math.min(max,current+accel*time);
 if(Math.abs(high-low)<1e-5)return [low];
 count=Math.max(2,count);const step=(high-low)/(count-1),samples=[];let inserted=false;
 for(let i=0;i<count;i++){
  const v=low+i*step;samples.push(v);
  const next=v+step;
  if(!inserted&&v<0&&next>0&&next<=high+1e-5){samples.push(0);inserted=true}
 }
 return samples;
}
function example(type){
 const time=type==='limited'?.1:1.7;
 const vx=axis(.3,0,.8,.5,-.5,time,9),w=axis(.2,-1.2,1.2,1,-1,time,25);
 const samples=vx.flatMap(v=>w.filter(a=>!(v===0&&a===0)).map(a=>[v,a]));
 return {type,time,vx,w,bounds:[[vx[0],vx.at(-1)],[w[0],w.at(-1)]],samples};
}
const fmt=x=>Math.abs(x)<1e-8?'0':x.toFixed(2).replace(/0+$/,'').replace(/\.$/,'');
function diagram(type){const d=example(type),x=v=>65+v/.8*450,y=w=>245-(w+1.2)/2.4*195;const [[lo,hi],[wl,wh]]=d.bounds;
 let grid='';for(const v of [0,.2,.4,.6,.8])grid+=`<line x1="${x(v)}" y1="50" x2="${x(v)}" y2="245" stroke="#dbe1ea"/><text x="${x(v)}" y="268" text-anchor="middle">${v}</text>`;
 for(const a of [-1.2,-.6,0,.6,1.2])grid+=`<line x1="65" y1="${y(a)}" x2="515" y2="${y(a)}" stroke="#dbe1ea"/><text x="54" y="${y(a)+5}" text-anchor="end">${a}</text>`;
 return `<svg viewBox="0 0 570 305" role="img" aria-label="${type==='limited'?'下一周期动态窗口':'预测时域可达窗口'}的纵向速度与角速度采样点"><rect width="570" height="305" fill="#f8fafc" rx="6"/><g fill="#64748b" font-size="12">${grid}</g><rect x="${x(lo)}" y="${y(wh)}" width="${x(hi)-x(lo)}" height="${y(wl)-y(wh)}" fill="#dce8fb88" stroke="#527cc6" stroke-width="2"/>${d.samples.map(([v,a])=>`<circle cx="${x(v)}" cy="${y(a)}" r="1.8" fill="#527cc6"/>`).join('')}<path d="M${x(.3)-5} ${y(.2)-5}l10 10m-10 0l10 -10" stroke="#c55353" stroke-width="3"/><text x="${x(.3)+12}" y="${y(.2)-15}" fill="#a73636" font-size="13">当前 (0.3, 0.2)</text><text x="20" y="25" fill="#475569" font-size="13">ω / rad/s</text><text x="450" y="294" fill="#475569" font-size="13">v_x / m/s</text></svg>`;
}
function mount(container){
 container.innerHTML='<h3>1 · 速度窗口怎样采样</h3><p>同一辆差速车：当前前进 0.3 m/s、左转 0.2 rad/s；v_y 固定为 0。纵向加 / 减速度为 +0.5 / −0.5 m/s²，角加 / 减速度为 +1 / −1 rad/s²。</p><div class="math sampling-limits"></div><div class="sampling-tabs" role="group" aria-label="选择速度窗口采样方式"><button data-sampler="standard">Standard</button><button data-sampler="limited">LimitedAccel</button></div><p class="sampling-description"></p><div class="math sampling-window"></div><div class="sampling-diagram"></div><p class="sampling-note"></p><p>后续四步统一使用 Standard 窗口中的三个代表样本：</p><div class="math sampling-representatives"></div><details><summary>采样点从哪里来</summary><p>XYThetaIterator 分别调用 OneDVelocityIterator，在每轴窗口内等间距取样后做笛卡尔积。本图配置 vx_samples=9、vy_samples=1、vtheta_samples=25；点数是示例配置，不是默认值。</p><p>跨过 0 时会补取 0；固定的轴只返回一个值。组合后还要检查 max_speed_xy、最小线 / 角速度等条件，并过滤完全静止 (0,0,0)，所以候选数不一定等于三个采样数的乘积。</p></details><p class="source">源码：dwb_plugins/src/{standard_traj_generator,limited_accel_generator,xy_theta_iterator}.cpp；include/dwb_plugins/one_d_velocity_iterator.hpp</p>';
 root.katex.render(String.raw`v_x\in[0,0.8]\ \mathrm{m/s},\qquad\omega\in[-1.2,1.2]\ \mathrm{rad/s}`,container.querySelector('.sampling-limits'),{displayMode:true,throwOnError:false});
 root.katex.render(String.raw`A:(0.4,0),\quad B:(0.3,0.5),\quad C:(0.5,-0.5)`,container.querySelector('.sampling-representatives'),{displayMode:true,throwOnError:false});
 function choose(type){const d=example(type);container.querySelectorAll('[data-sampler]').forEach(b=>{const on=b.dataset.sampler===type;b.classList.toggle('active',on);b.setAttribute('aria-pressed',String(on))});
 container.querySelector('.sampling-description').textContent=type==='limited'?'LimitedAccelGenerator：假设控制频率 10 Hz，sim_period=0.1 s，只采下一控制周期能达到的速度。窗口紧贴当前速度。':'StandardTrajectoryGenerator：sim_time=1.7 s，用整个预测时域计算可达目标速度。本例最终被速度上下限截到完整配置范围；加速度较小或预测时长较短时也会缩窄。';
 const [[lo,hi],[wl,wh]]=d.bounds;
 root.katex.render(String.raw`v_x\in[${fmt(lo)},${fmt(hi)}],\qquad\omega\in[${fmt(wl)},${fmt(wh)}]`,container.querySelector('.sampling-window'),{displayMode:true,throwOnError:false});
 container.querySelector('.sampling-diagram').innerHTML=diagram(type);
 container.querySelector('.sampling-note').textContent=type==='limited'?'蓝框是 0.1 s 动态窗口：0.3±0.5×0.1、0.2±1×0.1。蓝点集中在小框内；(0.3,0.5) 的角速度下一周期不可达，因此不在本窗口。窗口窄并不代表轨迹预测只有 0.1 s，预测仍使用 sim_time；LimitedAccel 将已筛出的采样速度按恒速向前外推。':'纵向原始可达范围为 0.3±0.5×1.7=[−0.55,1.15]，与 [0,0.8] 取交集后得到蓝框范围；角速度同理。蓝点构成速度网格，红叉是当前速度。后续例子的 A、B、C 均来自这个网格。预测轨迹时，Standard 会从当前速度逐步加减速逼近这些目标；不是瞬间跳到它们。';
 }
 container.querySelectorAll('[data-sampler]').forEach(b=>b.onclick=()=>choose(b.dataset.sampler));choose('standard');
}
const api={axis,example,diagram,mount};root.DWBSampling=api;if(typeof module!=='undefined'&&module.exports)module.exports=api;
})(typeof globalThis!=='undefined'?globalThis:this);
