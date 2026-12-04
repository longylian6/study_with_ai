(function(root){
'use strict';
const FREE=0,LETHAL=254,UNKNOWN=255;
function grid(w=24,h=16,value=FREE){return {w,h,data:Array(w*h).fill(value)}}
function clone(g){return {w:g.w,h:g.h,data:g.data.slice()}}
function inside(g,x,y){return Number.isInteger(x)&&Number.isInteger(y)&&x>=0&&y>=0&&x<g.w&&y<g.h}
function set(g,x,y,v){if(inside(g,x,y))g.data[y*g.w+x]=v}
function line(a,b){
  let [x,y]=a;const [tx,ty]=b,dx=Math.abs(tx-x),dy=-Math.abs(ty-y),sx=x<tx?1:-1,sy=y<ty?1:-1;
  let err=dx+dy;const cells=[];
  while(true){cells.push([x,y]);if(x===tx&&y===ty)break;const e=2*err;if(e>=dy){err+=dy;x+=sx}if(e<=dx){err+=dx;y+=sy}}
  return cells;
}
function mergeCost(old,value,method='max'){
  if(value===UNKNOWN)return old;
  if(method==='overwrite'||old===UNKNOWN)return value;
  return Math.max(old,value);
}
function combine(a,b,method='max'){const out=clone(a);out.data=out.data.map((v,i)=>mergeCost(v,b.data[i],method));return out}
function obstacle(previous,origin,endpoints,{clearing=true,marking=true}={}){
  const out=clone(previous);
  if(clearing)for(const p of endpoints)for(const [x,y] of line(origin,p))set(out,x,y,FREE);
  if(marking)for(const [x,y] of endpoints)set(out,x,y,LETHAL);
  return out;
}
function inflate(g,{radius=3,inscribed=1,scaling=.9}={}){
  const out=clone(g),seeds=[];
  g.data.forEach((v,i)=>{if(v===LETHAL)seeds.push([i%g.w,Math.floor(i/g.w)])});
  for(let y=0;y<g.h;y++)for(let x=0;x<g.w;x++){
    if(g.data[y*g.w+x]===UNKNOWN)continue;
    let d=Infinity;for(const [sx,sy] of seeds)d=Math.min(d,Math.hypot(x-sx,y-sy));
    if(d<=radius){const cost=d===0?LETHAL:d<=inscribed?253:Math.floor(252*Math.exp(-scaling*(d-inscribed)));set(out,x,y,Math.max(g.data[y*g.w+x],cost))}
  }
  return out;
}
function denoise(g,minSize=2,connectivity=8){
  const out=clone(g),seen=new Set(),dirs=[[1,0],[-1,0],[0,1],[0,-1]];
  if(connectivity===8)dirs.push([1,1],[1,-1],[-1,1],[-1,-1]);
  for(let i=0;i<g.data.length;i++){
    if(g.data[i]!==LETHAL||seen.has(i))continue;
    const group=[i];seen.add(i);
    for(let n=0;n<group.length;n++){const k=group[n],x=k%g.w,y=Math.floor(k/g.w);
      for(const [dx,dy] of dirs){const nx=x+dx,ny=y+dy,j=ny*g.w+nx;
        if(inside(g,nx,ny)&&g.data[j]===LETHAL&&!seen.has(j)){seen.add(j);group.push(j)}
      }
    }
    if(group.length<minSize)for(const k of group)out.data[k]=FREE;
  }
  return out;
}
// -1 unknown, 0 cleared, 1 marked; thresholds count effective cells in this teaching column.
function projectColumn(column,markThreshold=0,unknownThreshold=2){
  if(column.filter(v=>v===1).length>markThreshold)return LETHAL;
  if(column.filter(v=>v===-1).length>unknownThreshold)return UNKNOWN;
  return FREE;
}
function rangeEvidence(g,origin,range=8,fov=.9){
  const out=clone(g),probabilities=Array(g.data.length).fill(.5);
  for(let y=0;y<g.h;y++)for(let x=0;x<g.w;x++){
    const dx=x-origin[0],dy=y-origin[1],d=Math.hypot(dx,dy),angle=Math.atan2(dy,dx);
    if(d>range+.8||Math.abs(angle)>fov/2)continue;
    const p=Math.abs(d-range)<.8?.9:d<range-.8?.1:.5;
    probabilities[y*g.w+x]=p;set(out,x,y,p>.8?LETHAL:p<.2?FREE:UNKNOWN);
  }
  return {grid:out,probabilities};
}
function speedLimit(mask,{base=0,multiplier=1,percentage=true,previous=0}={}){
  if(mask===-1)return {limit:previous,valid:false,reason:'unknown：保留先前限制'};
  if(mask===0)return {limit:0,valid:true,reason:'mask=0：解除限速（0 是无额外限速标记）'};
  const v=base+multiplier*mask,valid=v>=0&&(!percentage||v<=100);
  return {limit:valid?v:0,valid,reason:valid?'发布 SpeedLimit，由控制器执行':'结果越界：退回无额外限速'};
}
function binaryState(mask,{base=0,multiplier=1,threshold=50,defaultState=false,previous=defaultState}={}){
  if(mask===-1)return {state:previous,hold:true};
  return {state:base+multiplier*mask>threshold?!defaultState:defaultState,hold:false};
}
function maskGrid(w=24,h=16,value=100){const g=grid(w,h);for(let y=4;y<12;y++)for(let x=17;x<20;x++)set(g,x,y,value);return g}
function keepout(g,mask){const out=clone(g);out.data=out.data.map((v,i)=>mergeCost(v,mask.data[i]===-1?UNKNOWN:Math.round(mask.data[i]*254/100)));return out}
function scene(hitX=12){
  const base=grid(),old=grid();
  for(let y=2;y<14;y++)set(base,22,y,LETHAL);
  for(let x=2;x<10;x++)set(base,x,2,LETHAL);
  for(const [x,y] of [[hitX,6],[hitX+1,6],[15,10],[15,11],[8,12]])set(old,x,y,LETHAL);
  set(old,9,8,LETHAL);
  return {base,old,origin:[5,8],endpoints:[[hitX,6],[hitX+1,6],[15,10],[15,11],[8,12],[17,8]]};
}
function pipeline({filters=true,radius=3,scaling=.9,hitX=12,clearing=true,noise=2}={}){
  const s=scene(hitX),frames=[];
  const push=(id,title,g,note,extra={})=>frames.push({id,title,grid:clone(g),note,...extra});
  push('input','输入与 TF',s.old,'地图、LaserScan / PointCloud2、TF 各自到达；红格含上一周期遗留障碍。');
  push('buffer','回调 → 缓存',s.old,'观测回调变换点云、按高度筛选，写入带时间戳的 ObservationBuffer。',{rays:s.endpoints,origin:s.origin});
  const obs=obstacle(s.old,s.origin,s.endpoints,{clearing});
  push('bounds','全部 updateBounds',obs,'顺序调用全部 layers，再调用 filters 的 updateBounds；障碍层在此读取观测、先清除再 marking，膨胀层扩大更新边界。',{rays:s.endpoints,origin:s.origin,bounds:[1,1,23,15]});
  push('reset','重置脏窗口',grid(),'把这一窗口的合成目标重置为默认值；各层自己的持久数据保留。',{bounds:[1,1,23,15]});
  push('static','Static → 合成',s.base,'从静态层拷入地图代价，形成墙体。');
  const merged=combine(s.base,obs);
  push('obstacle','Obstacle → 合成',merged,'在 updateCosts 中把本层栅格合进目标。max 合并不会让观测空闲格覆盖静态墙。');
  const clean=denoise(merged,noise,8);
  push('denoise','Denoise → 去噪',clean,'按连通域大小清除小障碍组。位于 inflation 前，避免噪声先被扩大。');
  const inflated=inflate(clean,{radius,scaling});
  push('inflation','Inflation → 代价场',inflated,'对 lethal 障碍计算距离衰减；不超过 inflation_radius。');
  if(filters){
    push('copy','primary → combined',inflated,'复制脏窗口；保留未经 filter 修改的 primary，避免 filter 结果进入下一轮 layer 计算。');
    push('filter','依次执行 filters',keepout(inflated,maskGrid()),'Keepout 最后写入禁行条带。前面的 Inflation 不会自动为它补上膨胀。',{mask:true});
  }
  push('publish','完成 / 按频率发布',frames[frames.length-1].grid,'规划器 / 控制器可在同进程直接读取地图；ROS costmap 的发布频率与 update_frequency 独立。');
  return frames;
}
const api={grid,clone,set,line,mergeCost,combine,obstacle,inflate,denoise,projectColumn,rangeEvidence,speedLimit,binaryState,maskGrid,keepout,scene,pipeline};
root.CostmapEngine=api;if(typeof module!=='undefined'&&module.exports)module.exports=api;
})(typeof globalThis!=='undefined'?globalThis:this);
