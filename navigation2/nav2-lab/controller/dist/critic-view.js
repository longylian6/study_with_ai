(function(root){
'use strict';
const line=(x,y,a,b,color='#527cc6',dash='')=>`<line x1="${x}" y1="${y}" x2="${a}" y2="${b}" stroke="${color}" stroke-width="3" ${dash?'stroke-dasharray="'+dash+'"':''}/>`;
const text=(x,y,s,color='#475569')=>`<text x="${x}" y="${y}" fill="${color}" font-size="15">${s}</text>`;
const dot=(x,y,color='#2457a7')=>`<circle cx="${x}" cy="${y}" r="6" fill="${color}"/>`;
const box=(x,y,w,h,s,color='#eaf0f8')=>`<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="7" fill="${color}" stroke="#94a3b8"/>${text(x+12,y+h/2+5,s)}`;
function diagram(id){const d=root.DWBCritics[id];let content='';
 if(['path','pathAlign'].includes(d.kind)){
  for(let y=50;y<=250;y+=40){content+=text(25,y+5,String(Math.abs(y-130)/40));content+=line(55,y,535,y,y===130?'#527cc6':'#dbe3ef',y===130?'':'3,5')}
  content+=text(365,115,'路径：距离 0','#527cc6');
  if(d.kind==='path'){content+=dot(220,170)+dot(370,250)+line(220,170,220,130,'#7c5bab','5,5')+line(370,250,370,130,'#7c5bab','5,5')+text(225,185,'A：1 格')+text(375,265,'B：3 格')}
  else{content+=dot(190,170)+line(190,170,270,170,'#1e8064')+dot(270,170,'#1e8064')+line(190,170,247,113,'#7c5bab')+dot(247,113,'#7c5bab')+text(130,208,'同一中心 p')+text(280,173,'前伸点 A')+text(255,91,'前伸点 B')+text(295,240,'p_f = p + 朝向 × d_f')}
 }else if(['goal','goalAlign'].includes(d.kind)){
  const gx=400,gy=100;content+=dot(gx,gy)+text(gx+10,gy-15,'G 局部目标');
  if(d.kind==='goal'){for(let y=60;y<=260;y+=40)for(let x=120;x<=520;x+=40){content+=text(x,y,String((Math.abs(x-gx)+Math.abs(y-gy))/40),'#8c9bb0')};content+=dot(240,180,'#1e8064')+line(240,180,400,180,'#1e8064','5,4')+line(400,180,400,100,'#1e8064','5,4')+text(145,295,'A 到目标：横向 4 格 + 纵向 2 格 = 6 格')}
  else{content+=line(100,220,gx,gy,'#94a3b8','5,5')+dot(100,220)+line(gx,gy,465,74,'#7c5bab')+dot(465,74,'#7c5bab')+text(465,55,'G_f')+line(210,176,275,150,'#1e8064')+dot(275,150,'#1e8064')+text(180,210,'预测位姿与前伸点')+text(75,285,'G_f 沿指向目标的方向前移，不使用目标 yaw')}
 }else if(['obstacle','footprint'].includes(d.kind)){
  content+=`<circle cx="365" cy="125" r="85" fill="#fce5ee"/><circle cx="365" cy="125" r="60" fill="#efb2d5"/><circle cx="365" cy="125" r="30" fill="#c55383"/>`+text(350,40,'障碍 / 膨胀区');
  if(d.kind==='obstacle'){content+=line(70,210,485,180,'#1e8064');for(const [x,y,n]of [[100,208,'0'],[220,199,'0'],[330,191,'80'],[400,186,'60'],[480,181,'0']])content+=dot(x,y)+text(x-8,y+30,n);content+=text(65,280,'逐点检查：任一点非法则拒绝；默认取末点分数')}
  else{content+=`<polygon points="200,190 345,103 395,186 250,273" fill="#dce8fb88" stroke="#2457a7" stroke-width="3"/>`+dot(297,188)+text(130,310,'中心未碰撞；前角接触障碍 → 拒绝')+dot(345,103,'#c55353')+text(290,85,'前角碰撞','#c55353')}
 }else if(['forward','twirling'].includes(d.kind)){
  const values=d.kind==='forward'?[0,1,1,4]:[.8,.4,0,.4,.8];const labels=d.kind==='forward'?['直行','倒车','低速平移','转弯 ω=.4']:['−0.8','−0.4','0','+0.4','+0.8'];const max=Math.max(...values);content+=line(45,260,540,260,'#94a3b8');values.forEach((v,i)=>{const x=65+i*450/values.length,w=55,h=v/max*160;content+=`<rect x="${x}" y="${260-h}" width="${w}" height="${Math.max(2,h)}" rx="3" fill="#527cc6"/>`+text(x+15,245-h,String(v))+text(x-5,290,labels[i])});content+=text(60,40,'原始分数（未乘 critic scale）')
 }else if(d.kind==='oscillation'){
  content+=box(25,80,125,65,'命令：前进')+line(150,112,192,112)+box(195,80,145,65,'命令：后退')+line(340,112,380,112)+box(385,80,150,65,'前进：拒绝','#fee2e2')+text(200,180,'锁定后退方向')+line(270,190,270,225,'#94a3b8')+box(90,230,390,55,'位移 / 转角 / 时间满足任一阈值 → 复位','#e4f3ed')
 }else{
  content+=box(20,95,145,65,'正常跟踪')+line(165,127,202,127)+box(205,95,145,65,'平移减速')+line(350,127,387,127)+box(390,95,150,65,'仅允许旋转','#e4f3ed')+text(35,65,'位置未进窗口')+text(205,200,'进入位置容差')+text(360,65,'当前平移速度已低于阈值')+text(65,275,'减速：v²_candidate < v²_current；旋转：v_x = v_y = 0')
 }
 return `<svg viewBox="0 0 570 340" role="img" aria-label="${d.caption}" xmlns="http://www.w3.org/2000/svg"><rect width="570" height="340" fill="#f8fafc" rx="8"/>${content}</svg>`;
}
function render(id){const d=root.DWBCritics[id],q=s=>document.querySelector(s);q('#criticTabs').querySelectorAll('button').forEach(b=>{const on=b.dataset.critic===id;b.classList.toggle('active',on);b.setAttribute('aria-pressed',String(on))});q('#criticDiagram').innerHTML=diagram(id);q('#criticCaption').textContent=d.caption;q('#criticTitle').textContent=id+' · '+d.title;q('#criticWhat').textContent=d.what;q('#criticLogic').textContent=d.logic;q('#criticNote').textContent=d.note;root.katex.render(d.formula,q('#criticFormula'),{displayMode:true,throwOnError:false,strict:false});q('#criticParams').innerHTML=d.params.map(row=>`<tr>${row.map(v=>`<td>${v}</td>`).join('')}</tr>`).join('');q('#criticSource').textContent='dwb_critics/src/'+d.file;}
function init(){const tabs=document.querySelector('#criticTabs');tabs.innerHTML=Object.keys(root.DWBCritics).map(id=>`<button data-critic="${id}" aria-pressed="false">${id}</button>`).join('');tabs.querySelectorAll('button').forEach(b=>b.onclick=()=>render(b.dataset.critic));render('PathDist')}
root.CriticView={diagram,render,init};if(typeof module!=='undefined'&&module.exports)module.exports={diagram};
})(typeof globalThis!=='undefined'?globalThis:this);
