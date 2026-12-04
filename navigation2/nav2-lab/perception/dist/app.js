'use strict';
const E=window.CostmapEngine,L=window.CostmapLessons.plugins;
const $=id=>document.getElementById(id);
const state={view:'pipeline',layer:'static',filter:'keepout',stage:0,frames:[],timer:null,p:{filters:true,radius:3,scaling:.9,hitX:12,clearing:true,noise:2,connectivity:8,markThreshold:0,range:8,maskValue:40,zoneValue:100,robotX:18,percentage:true,threshold:50,unknown:true}};
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const activePlugin=()=>state.view==='layers'?state.layer:state.filter;
const isPlugin=()=>state.view==='layers'||state.view==='filters';
const colors=v=>v===255?'#c8cfda':v===254?'#c65a61':v===253?'#edb76c':v===0?'#f4f7fb':`hsl(212 63% ${91-v/252*42}%)`;
function stop(){if(state.timer){clearInterval(state.timer);state.timer=null}$('play').textContent='播放'}
function pluginFrames(id){
  const p=state.p,s=E.scene(p.hitX),lesson=L[id],frames=[];
  const contexts={static:['宿主 executor','回调 / 地图更新线程'],obstacle:['观测 executor / TF 通知'],voxel:['配置 / 初始化上下文'],range:['宿主 executor'],keepout:['生命周期 / 宿主 executor','宿主 executor'],speed:['生命周期 / 宿主 executor'],binary:['生命周期 / 宿主 executor']};
  const add=(g,extra={})=>{const n=frames.length;frames.push({id:id+n,title:lesson.steps[n][0],note:lesson.steps[n][1],grid:E.clone(g),execution:contexts[id]?.[n]||'地图更新线程',...extra})};
  if(id==='static'){
    const raw=E.clone(s.base);for(let y=10;y<15;y++)for(let x=2;x<8;x++)E.set(raw,x,y,255);
    const converted=E.clone(raw);if(!p.unknown)converted.data=converted.data.map(v=>v===255?0:v);
    add(raw);add(converted);add(converted,{bounds:[0,0,24,16]});add(converted);
  }else if(id==='obstacle'){
    const cleared=E.obstacle(s.old,s.origin,s.endpoints,{clearing:p.clearing,marking:false});
    const marked=E.obstacle(s.old,s.origin,s.endpoints,{clearing:p.clearing});
    add(s.old,{rays:s.endpoints,origin:s.origin});add(cleared,{rays:s.endpoints,origin:s.origin});add(marked,{rays:s.endpoints,origin:s.origin});add(E.combine(s.base,marked));
  }else if(id==='voxel'){
    const columns=[[1,0,0,0],[1,1,0,0],[-1,-1,-1,0]],g=E.grid(24,16,255),projected=E.grid();
    columns.forEach((c,i)=>E.set(projected,10+i*3,7,E.projectColumn(c,p.markThreshold,2)));
    add(g,{columns});add(g,{columns});add(projected,{columns});add(E.combine(s.base,projected),{columns});
  }else if(id==='range'){
    const prob=E.rangeEvidence(E.grid(24,16,255),s.origin,p.range),combined=E.combine(s.base,prob.grid);
    add(E.grid(24,16,255),{origin:s.origin});add(prob.grid,{origin:s.origin,cone:p.range,probabilities:prob.probabilities});add(prob.grid,{origin:s.origin,cone:p.range});add(combined,{origin:s.origin});
  }else if(id==='denoise'){
    const g=E.clone(s.base);for(const point of [[9,6],[10,7],[6,11],[15,9],[15,10],[16,10]])E.set(g,...point,254);
    const cleaned=E.denoise(g,p.noise,p.connectivity);
    add(g);add(g,{groups:true});add(cleaned);add(E.inflate(cleaned,{radius:p.radius,scaling:p.scaling}));
  }else if(id==='inflation'){
    const g=E.combine(s.base,E.obstacle(E.grid(),s.origin,s.endpoints)),inflated=E.inflate(g,{radius:p.radius,scaling:p.scaling});
    add(g,{bounds:[0,0,24,16]});add(g);add(inflated);add(inflated);
  }else{
    const base=E.inflate(s.base,{radius:2}),mask=E.maskGrid(24,16,p.zoneValue);
    const origin=[p.robotX,8],maskValue=p.robotX>=17&&p.robotX<20?p.maskValue:0;
    const result=id==='speed'?E.speedLimit(maskValue,{percentage:p.percentage,multiplier:p.percentage?1:.01}):E.binaryState(maskValue,{threshold:p.threshold});
    add(base,{origin});add(base,{origin,mask:true});
    add(id==='keepout'?E.keepout(base,mask):base,{origin,mask:true,result,maskValue});
    add(id==='keepout'?E.keepout(base,mask):base,{origin,mask:true,result,maskValue});
  }
  return frames;
}
function buildFrames(){state.frames=isPlugin()?pluginFrames(activePlugin()):E.pipeline(state.p);state.stage=Math.min(state.stage,state.frames.length-1)}
function renderMap(frame){
  const g=frame.grid,cell=25,pad=26,w=g.w*cell,h=g.h*cell;
  let svg=`<svg viewBox="0 0 ${w+pad*2} ${h+pad*2}" role="img" aria-label="${esc(frame.title)}，可视化代价栅格" class="${state.view==='layers'&&activePlugin()==='obstacle'?'clickable':''}"><title>${esc(frame.title)}：${esc(frame.note)}</title>`;
  svg+=`<g transform="translate(${pad},${pad})">`;
  for(let y=0;y<g.h;y++)for(let x=0;x<g.w;x++){const v=g.data[y*g.w+x];svg+=`<rect x="${x*cell}" y="${y*cell}" width="${cell}" height="${cell}" fill="${colors(v)}" stroke="#dfe6ef" stroke-width=".7"><title>(${x}, ${y})：${v}</title></rect>`}
  if(frame.mask)svg+=`<rect x="${17*cell}" y="${4*cell}" width="${3*cell}" height="${8*cell}" fill="#8b6cc51a" stroke="#8968bb" stroke-width="2" stroke-dasharray="6 4"/><text x="${17*cell}" y="${4*cell-9}" font-size="11" fill="#7854a7">区域 mask</text>`;
  if(frame.bounds){const [x,y,xn,yn]=frame.bounds;svg+=`<rect x="${x*cell}" y="${y*cell}" width="${(xn-x)*cell}" height="${(yn-y)*cell}" fill="none" stroke="#3e73c3" stroke-width="2.5" stroke-dasharray="7 4"/>`}
  const origin=frame.origin||[5,8],ox=(origin[0]+.5)*cell,oy=(origin[1]+.5)*cell;
  if(frame.rays)for(const [x,y] of frame.rays)svg+=`<line x1="${ox}" y1="${oy}" x2="${(x+.5)*cell}" y2="${(y+.5)*cell}" stroke="#258b76" opacity=".65" stroke-width="1.7"/>`;
  if(frame.cone){const r=frame.cone*cell,a=.45;svg+=`<path d="M${ox} ${oy} L${ox+r*Math.cos(a)} ${oy-r*Math.sin(a)} A${r} ${r} 0 0 1 ${ox+r*Math.cos(a)} ${oy+r*Math.sin(a)} Z" fill="#258b7610" stroke="#258b76" stroke-width="1.5"/>`}
  svg+=`<circle cx="${ox}" cy="${oy}" r="10" fill="#258b76" stroke="#fff" stroke-width="2"/><path d="M${ox+3} ${oy-4}L${ox+8} ${oy}L${ox+3} ${oy+4}" fill="none" stroke="#fff" stroke-width="1.5"/>`;
  for(let x=0;x<g.w;x+=4)svg+=`<text x="${(x+.5)*cell}" y="${h+18}" text-anchor="middle" font-size="10" fill="#8b98ac">${x}</text>`;
  for(let y=0;y<g.h;y+=4)svg+=`<text x="-10" y="${(y+.7)*cell}" text-anchor="middle" font-size="10" fill="#8b98ac">${y}</text>`;
  svg+='</g></svg>';$('map').innerHTML=svg;
  let extra='';
  if(frame.columns){extra='<div class="columns">'+frame.columns.map((c,i)=>`<div class="voxel-column"><span>柱 ${i+1} / z↑</span>${c.slice().reverse().map(v=>`<i style="background:${colors(v===1?254:v===-1?255:0)}" title="${v===1?'marked':v===-1?'unknown':'free'}"></i>`).join('')}<b>↓ ${E.projectColumn(c,state.p.markThreshold,2)}</b></div>`).join('')+'</div>'}
  if(frame.result&&activePlugin()==='speed')extra=`<div class="signal">mask(${state.p.robotX}, 8) = ${frame.maskValue} → ${frame.result.limit===0?'无额外限速':frame.result.limit+(state.p.percentage?' %':' m/s')}<br>SpeedLimit → Controller Server → setSpeedLimit()</div>`;
  if(frame.result&&activePlugin()==='binary')extra=`<div class="signal">${frame.maskValue} &gt; ${state.p.threshold} → Bool(${frame.result.state})<br>下游业务节点订阅 · costmap 数值不变</div>`;
  $('extraVisual').innerHTML=extra;
}
function renderStage(){
  const frames=state.frames,frame=frames[state.stage];
  $('steps').innerHTML=frames.map((s,i)=>`<button data-step="${i}" class="${i===state.stage?'active':i<state.stage?'done':''}" aria-pressed="${i===state.stage}"><b>${String(i+1).padStart(2,'0')}</b>${esc(s.title)}</button>`).join('');
  $('stageNumber').textContent=`STEP ${String(state.stage+1).padStart(2,'0')} / ${frames.length}`;
  $('stageTitle').textContent=frame.title;$('stageText').textContent=frame.note;
  $('timeline').max=frames.length-1;$('timeline').value=state.stage;$('position').textContent=`${state.stage+1} / ${frames.length}`;
  $('back').disabled=state.stage===0;$('next').disabled=state.stage===frames.length-1;
  const data=frame.grid.data,counts=[['致命障碍',data.filter(v=>v===254).length+' 格'],['膨胀代价',data.filter(v=>v>0&&v<254).length+' 格'],['未知区域',data.filter(v=>v===255).length+' 格'],['执行位置',frame.execution||(frame.id==='buffer'?'回调 / 缓存':frame.id==='input'?'输入侧':'地图更新线程')]];
  $('metrics').innerHTML=counts.map(([k,v])=>`<div class="metric"><span>${k}</span><b>${esc(v)}</b></div>`).join('');
  renderMap(frame);
}
const rangeControl=(key,label,min,max,step=1,suffix='')=>`<label class="control">${label}<output id="value-${key}">${state.p[key]}${suffix}</output><input data-param="${key}" type="range" min="${min}" max="${max}" step="${step}" value="${state.p[key]}" data-suffix="${suffix}"></label>`;
const checkControl=(key,label)=>`<label class="control check"><input data-param="${key}" type="checkbox" ${state.p[key]?'checked':''}>${label}</label>`;
function renderControls(){
  let html='';const id=isPlugin()?activePlugin():'pipeline';
  if(id==='pipeline'){html+=checkControl('filters','启用 filters（查看 primary / combined）')+checkControl('clearing','启用 raytrace clearing')+rangeControl('hitX','观测命中点 x',10,16)}
  if(['pipeline','inflation'].includes(id))html+=rangeControl('radius','膨胀半径 R',1,5,1,' 格')+rangeControl('scaling','衰减系数 k',.2,2,.1);
  if(id==='static')html+=checkControl('unknown','track_unknown_space：保留未知格');
  if(id==='obstacle')html+=checkControl('clearing','启用 clearing（关闭看残影）')+rangeControl('hitX','观测命中点 x',10,16);
  if(id==='voxel')html+=rangeControl('markThreshold','mark_threshold',0,3);
  if(id==='range')html+=rangeControl('range','测距距离',4,12,1,' 格');
  if(id==='denoise')html+=rangeControl('noise','minimal_group_size',1,5)+`<label class="control">连通方式<select data-param="connectivity"><option value="4" ${state.p.connectivity===4?'selected':''}>4 连通 · 上下左右</option><option value="8" ${state.p.connectivity===8?'selected':''}>8 连通 · 加上对角</option></select></label>`;
  if(id==='keepout')html+=rangeControl('zoneValue','禁行 mask 值',0,100)+rangeControl('robotX','机器人位置 x',3,21);
  if(['speed','binary'].includes(id))html+=rangeControl('robotX','机器人位置 x（区域 17～19）',3,21)+rangeControl('maskValue','区域 mask 值',0,100);
  if(id==='speed')html+=checkControl('percentage','百分比模式（关闭为 mask × .01 m/s）');
  if(id==='binary')html+=rangeControl('threshold','flip_threshold',0,100);
  $('controls').innerHTML=html;
}
function renderPluginDetail(id){
  const l=L[id];$('algorithm').innerHTML=l.steps.map(([title,text])=>`<li><b>${esc(title)}</b>${esc(text)}</li>`).join('');
  $('formula').textContent=l.formula;$('pluginThread').textContent=l.thread;
  const flow=l.type==='layer'?['订阅回调 / 前序合成图','缓存数据 / 层 mutex','updateBounds：准备数据与边界','updateCosts：按序合成']:['FilterInfo → mask 订阅回调','filter mutex：共享 mask / 配置','updateBounds：记录位姿 / 边界','updateCosts → process → 地图或消息'];
  $('pluginDataflow').innerHTML=flow.map((s,i)=>`${i?'<i>→</i>':''}<span>${esc(s)}</span>`).join('');
  $('params').innerHTML=l.params.map(row=>'<tr>'+row.map(cell=>`<td>${esc(cell)}</td>`).join('')+'</tr>').join('');
  $('source').innerHTML=`本地源码：<code>${esc(l.source)}</code> · <a href="https://github.com/ros-navigation/navigation2/blob/main/${esc(l.source)}" target="_blank" rel="noreferrer">上游同名文件 ↗</a>（上游 main 可能与本地版本不同）`;
}
function renderThreads(){
  $('swimlanes').innerHTML=window.CostmapLessons.threads.map((t,i)=>`<div class="lane-label">${esc(t.name)}<small>${esc(t.sub)}</small></div>`+t.events.map((e,j)=>`<button data-thread="${i}" data-event="${j}">${esc(e)}</button>`).join('')).join('');
  selectThread(3,2);
}
function selectThread(i,j){
  const t=window.CostmapLessons.threads[i];
  $('threadDetail').innerHTML=`<b>${esc(t.name)} · ${esc(t.events[j])}</b><p>${esc(t.text)}</p>`;
  $('swimlanes').querySelectorAll('button').forEach(b=>{const on=Number(b.dataset.thread)===i&&Number(b.dataset.event)===j;b.classList.toggle('active',on);b.setAttribute('aria-pressed',String(on))});
}
function renderView(){
  stop();const plugin=isPlugin(),thread=state.view==='threads';
  document.querySelectorAll('[data-view]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.view===state.view)));
  $('simulation').hidden=thread;$('threadView').hidden=!thread;$('plugins').hidden=!plugin;$('pluginDetail').hidden=!plugin;
  $('architecture').hidden=state.view!=='pipeline';
  if(plugin){
    const id=activePlugin(),l=L[id];
    $('lessonTag').textContent=`${l.type==='layer'?'LAYER':'FILTER'} / nav2_costmap_2d`;$('lessonTitle').textContent=l.name;$('lessonSummary').textContent=l.summary;
    $('io').innerHTML=`<div><span>INPUT</span>${esc(l.input)}</div><div><span>OUTPUT</span>${esc(l.output)}</div>`;
    $('plugins').innerHTML=Object.entries(L).filter(([,v])=>v.type===(state.view==='layers'?'layer':'filter')).map(([k,v])=>`<button data-plugin="${k}" aria-pressed="${k===id}">${esc(v.name)}</button>`).join('');
    $('experimentTitle').textContent=l.tag;$('demoLimit').textContent='演示范围：'+l.limit;renderPluginDetail(id);
  }else{
    $('lessonTag').textContent=thread?'EXECUTION / THREADS':'OVERVIEW / ONE UPDATE';
    $('lessonTitle').textContent=thread?'并发收数据，按序更新地图。':'从一帧观测，到一轮地图更新。';
    $('lessonSummary').textContent=thread?'区分线程、回调与插件，沿锁和缓存看清数据怎么交接。':'输入异步到达，更新线程按周期读取缓存，计算脏窗口，再依配置顺序完成合层与过滤。下图展开一轮更新，不代表每一帧传感器消息都对应一轮更新。';
    $('io').innerHTML='<div><span>INPUT</span>Map + Scan / PointCloud2 + TF + Filter mask + Footprint</div><div><span>OUTPUT</span>Global / Local Costmap → Planner / Controller</div>';
    $('experimentTitle').textContent='一次更新 / 按源码调用顺序展开';
    $('demoLimit').textContent='教学模拟：小地图每轮重建整个演示窗口（蓝框示意脏边界），真实实现只重建计算出的窗口。距离按格计；未实现实时 TF、消息队列、rolling 移位和完整足迹。切换视角查看各插件的具体边界。';
  }
  if(thread)renderThreads();else{buildFrames();renderControls();renderStage()}
}
$('views').addEventListener('click',e=>{const b=e.target.closest('[data-view]');if(!b)return;state.view=b.dataset.view;state.stage=0;renderView()});
$('plugins').addEventListener('click',e=>{const b=e.target.closest('[data-plugin]');if(!b)return;state[state.view==='layers'?'layer':'filter']=b.dataset.plugin;state.stage=0;renderView()});
$('steps').addEventListener('click',e=>{const b=e.target.closest('[data-step]');if(!b)return;stop();state.stage=Number(b.dataset.step);renderStage()});
$('swimlanes').addEventListener('click',e=>{const b=e.target.closest('[data-thread]');if(b)selectThread(Number(b.dataset.thread),Number(b.dataset.event))});
$('timeline').addEventListener('input',e=>{stop();state.stage=Number(e.target.value);renderStage()});
$('controls').addEventListener('input',e=>{
  const t=e.target,key=t.dataset.param;if(!key)return;stop();state.p[key]=t.type==='checkbox'?t.checked:Number(t.value);
  const output=$('value-'+key);if(output)output.textContent=t.value+(t.dataset.suffix||'');buildFrames();renderStage();
});
$('map').addEventListener('click',e=>{
  if(state.view!=='layers'||activePlugin()!=='obstacle')return;
  const svg=$('map').querySelector('svg'),rect=svg.getBoundingClientRect(),x=Math.floor(((e.clientX-rect.left)/rect.width*652-26)/25);
  state.p.hitX=Math.max(10,Math.min(16,x));stop();buildFrames();renderControls();renderStage();
});
$('play').addEventListener('click',()=>{
  if(state.timer){stop();return}if(state.stage===state.frames.length-1)state.stage=0;renderStage();$('play').textContent='暂停';
  state.timer=setInterval(()=>{state.stage++;renderStage();if(state.stage===state.frames.length-1)stop()},850);
});
$('back').addEventListener('click',()=>{stop();state.stage=Math.max(0,state.stage-1);renderStage()});
$('next').addEventListener('click',()=>{stop();state.stage=Math.min(state.frames.length-1,state.stage+1);renderStage()});
$('reset').addEventListener('click',()=>{stop();state.stage=0;renderStage()});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop()});
renderView();
