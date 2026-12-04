"use strict";
const main=document.querySelector('main');
const principles=document.querySelector('#principles');
const usage=document.querySelector('#usage');
const operations=document.querySelector('#operations');
const sensorArticles=[...principles.querySelectorAll('.grid > article')];
const sensorNames=sensorArticles.map(a=>a.querySelector('h3').textContent);
const data=[
 ['激光数据','LaserScan · 距离与角度','检查扫描角度、角分辨率、扫描周期、量程与 frame_id。每束距离与其采样时刻相关；无效值应按驱动约定区分，不能统一改成零距离。','处理链：字段与时间检查 → 无效量程处理 → 安装遮挡 / 角度筛选 → 必要时运动补偿 → TF 变换 → 定位或代价地图。','保留障碍标记与自由空间清除的区别；过滤回波不等于确认该方向没有障碍。'],
 ['点云数据','PointCloud2 · 三维空间观测'],
 ['超声波数据','Range · 近距离补盲','检查 radiation_type、field_of_view、min_range、max_range 和时间戳；单个距离不能当成精确方位上的三维点。','处理链：量程检查 → 串扰与异常跳变检查 → 适量时域滤波 → TF 与波束范围建模 → 近障判断。','滤波引入的延迟需要计入停车距离；多探头需协调触发时序，不应让平滑掩盖快速接近的障碍。'],
 ['IMU 数据','Imu · 角速度与比力','核对坐标轴、rad/s 与 m/s² 单位、重力约定、协方差及时间戳；orientation 是否有效取决于设备与驱动。','处理链：静态标定 → 零偏 / 温漂评估 → 外参转换 → 按用途去噪 → 姿态 / 里程计融合，或为点云去畸变提供运动约束。','不要直接将加速度二次积分当作可靠位置；滤波相位延迟和时间不同步会影响去畸变。'],
 ['编码器数据','轮轴角度 · 轮式里程计','区分电机侧和轮侧，检查计数方向、减速比、轮径、回绕与采样时间。','处理链：计数展开 → 角位移 / 角速度 → 底盘正运动学 → 位姿积分 → 协方差与融合。','低速量化、打滑和轮径误差影响结果；编码器能测到车轮转动，无法独立判断地面相对滑动。'],
 ['RGBD 数据','彩色 / 深度 · 三维重建','确认深度单位、无效像素约定、相机内参、畸变模型和彩色 / 深度外参与同步。','处理链：无效深度与量程筛选 → 按需保边滤波 → 图像对齐 → 深度反投影 → TF 变换 → 点云 / 障碍观测。','不要跨越物体边缘过度平滑深度；透明与反光区域的空洞不代表自由空间。'],
 ['防撞条数据','接触事件 · 状态处理','明确有效电平、触发区域与故障状态；区分接触事件、持续接触和恢复条件。','处理链：输入采样 → 去抖 → 触发锁存 / 状态机 → 停止请求 → 故障与恢复检查。','去抖时间不能无限增加；断线与通信超时应有明确策略，普通消息处理不自动构成安全等级的急停链。']
];
const browser=document.createElement('section');browser.id='browser';main.insertBefore(browser,principles);
const detail=document.createElement('section');detail.id='detail';main.insertBefore(detail,principles);
function button(label,view,sub=''){const b=document.createElement('button');b.className='choice';b.dataset.view=view;const title=document.createElement('strong');title.textContent=label;b.append(title);if(sub){const p=document.createElement('span');p.textContent=sub;b.append(p);}return b;}
function diagram(kind){
 const wrap=document.createElement('div');wrap.className='diagram';
 const plots=[
 ['2D 激光：一个高度截面',`<path d="M130 150L420 45M130 150L430 95M130 150L430 150M130 150L430 205M130 150L420 255" stroke="#6698d2"/><path d="M430 40V260" stroke="#d29b64" stroke-width="14"/><circle cx="130" cy="150" r="24" fill="#286ac0"/><text x="130" y="205">雷达</text><text x="470" y="150">障碍表面</text><text x="300" y="285">同一平面内按角度采样距离</text>`],
 ['3D 激光：不同方向的空间采样',`<path d="M110 160L420 50M110 160L480 90M110 160L440 140M110 160L490 185M110 160L410 245" stroke="#90b1d8"/><circle cx="110" cy="160" r="22" fill="#286ac0"/>${[[420,50],[480,90],[440,140],[490,185],[410,245],[400,100],[450,210],[470,150]].map(([x,y])=>`<circle cx="${x}" cy="${y}" r="7" fill="#299079"/>`).join('')}<text x="110" y="210">发射原点</text><text x="510" y="270">XYZ 点云</text><text x="300" y="30">不同线束 / 扫描角</text>`],
 ['IMU：三个轴上的运动测量',`<rect x="235" y="115" width="110" height="80" rx="12" fill="#e5eefb" stroke="#286ac0"/><path d="M290 155H480M290 155V35M290 155L155 250" stroke="#286ac0" stroke-width="3" marker-end="url(#arr)"/><text x="500" y="160">X</text><text x="290" y="25">Z</text><text x="135" y="270">Y</text><text x="290" y="163">IMU</text><text x="480" y="220">角速度 ω</text><text x="480" y="250">比力 f</text>`],
 ['编码器：转角变成轮位移',`<circle cx="200" cy="150" r="85" fill="#eaf1fa" stroke="#286ac0" stroke-width="6"/>${Array.from({length:12},(_,i)=>{const a=i*Math.PI/6;return `<path d="M${200+65*Math.cos(a)} ${150+65*Math.sin(a)}L${200+80*Math.cos(a)} ${150+80*Math.sin(a)}" stroke="#286ac0" stroke-width="4"/>`}).join('')}<path d="M200 150L255 100" stroke="#c68d50" stroke-width="5"/><path d="M320 150H450" stroke="#286ac0" marker-end="url(#arr)"/><text x="200" y="265">轮半径 r · 转角 Δθ</text><text x="500" y="135">Δs = r · Δθ</text><text x="500" y="175">轮位移 → 底盘正解</text>`],
 ['超声：往返时间与宽波束',`<path d="M100 150L450 45V255Z" fill="#e2f1ee"/><path d="M100 150H445M440 175H120" stroke="#2c927a" stroke-width="3" marker-end="url(#arr)"/><rect x="80" y="120" width="35" height="60" rx="8" fill="#2c927a"/><path d="M450 40V260" stroke="#c58d55" stroke-width="12"/><text x="280" y="125">发射</text><text x="280" y="210">回波</text><text x="555" y="150">d = c · Δt / 2</text><text x="280" y="285">距离落在波束内，方位不精确</text>`],
 ['防撞条：接触后触发',`<rect x="100" y="75" width="220" height="150" rx="25" fill="#e7eef9" stroke="#286ac0"/><path d="M325 95Q360 150 325 205" fill="none" stroke="#d68b4b" stroke-width="14"/><rect x="390" y="70" width="55" height="160" fill="#bcc9d9"/><path d="M380 150H345" stroke="#cf5e57" stroke-width="4" marker-end="url(#arr)"/><text x="210" y="155">机器人</text><text x="350" y="260">接触形变</text><text x="550" y="130">触发 → 停止请求</text><text x="550" y="175">不是提前测距</text>`],
 ['RGBD：像素与深度反投影',`<path d="M110 150L350 45V255Z" fill="#e7effa" stroke="#8caed5"/><rect x="340" y="45" width="30" height="210" fill="#d5e1f3"/><circle cx="110" cy="150" r="15" fill="#286ac0"/><circle cx="355" cy="105" r="7" fill="#ce8a4b"/><path d="M110 150L530 72" stroke="#ce8a4b" stroke-width="2"/><circle cx="530" cy="72" r="9" fill="#299079"/><text x="110" y="205">光心</text><text x="355" y="285">像素 (u,v)</text><text x="535" y="125">深度 Z → 三维点</text><text x="535" y="165">X = (u−cx) Z / fx</text><text x="535" y="200">Y = (v−cy) Z / fy</text>`]
 ];
 const [title,body]=plots[kind];wrap.innerHTML=`<svg viewBox="0 0 720 320" role="img" aria-label="${title}"><defs><marker id="arr" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0 0L10 5L0 10Z" fill="#286ac0"/></marker></defs><g font-family="system-ui,sans-serif" font-size="17" fill="#345574" text-anchor="middle">${body}</g></svg><p class="caption">${title} · 原理示意，非实际视场比例</p>`;return wrap;
}
const flowSteps=[['扫描角 / 距离','量程与异常检查','遮挡筛选 / 运动补偿','TF → 定位 / Costmap'],['原始点云','过滤 / 去畸变','自体遮挡 / 体素 / ROR','导航点云'],['距离 / 波束','量程 / 串扰检查','时域滤波','近障判断'],['角速度 / 比力','标定 / 零偏评估','外参 / 时间对齐','融合 / 点云去畸变'],['计数 / 转角','回绕 / 单位换算','底盘正运动学','里程计积分'],['彩色 / 深度','有效深度 / 标定','对齐 / 反投影','点云 / 障碍观测'],['触点信号','去抖 / 故障检查','接触状态机','停止 / 恢复逻辑']];
function flow(index){const el=document.createElement('div');el.className='visual-flow';flowSteps[index].forEach((label,i)=>{const box=document.createElement('div');box.innerHTML='<small>0'+(i+1)+'</small>';const text=document.createElement('strong');text.textContent=label;box.append(text);el.append(box);});el.setAttribute('aria-label',flowSteps[index].join(' → '));return el;}
function render(){
 const view=location.hash.slice(1)||'home';
 principles.hidden=true;usage.hidden=true;operations.hidden=true;browser.hidden=false;detail.hidden=true;browser.replaceChildren();detail.replaceChildren();
 document.querySelectorAll('.major-nav button').forEach(b=>{const active=b.dataset.view===(view.startsWith('sensor')?'sensor-list':view.startsWith('data')?'data-list':'');b.classList.toggle('active',active);b.setAttribute('aria-pressed',String(active));});
 if(view==='home'){const grid=document.createElement('div');grid.className='entry-grid';grid.append(button('常用传感器','sensor-list','2D / 3D 激光 · IMU · 编码器 · 超声 · 防撞条 · RGBD →'),button('数据处理','data-list','按数据类型查看处理流程、使用方法与注意事项 →'));browser.append(grid);return;}
 const isSensor=view.startsWith('sensor');const list=isSensor?sensorNames:data.map(d=>d[0]);const listView=isSensor?'sensor-list':'data-list';const idx=Number(view.split('-')[1]);
 if(view===listView){browser.append(button('← 返回学习首页','home'));const h=document.createElement('h2');h.textContent=isSensor?'常用传感器':'数据处理';browser.append(h);const p=document.createElement('p');p.textContent='';const grid=document.createElement('div');grid.className='grid';list.forEach((name,i)=>{const card=button(name,(isSensor?'sensor-':'data-')+i,isSensor?'原理 · 常见问题 →':data[i][1]+' →');if(isSensor)card.prepend(diagram(i));else card.prepend(flow(i));grid.append(card);});browser.append(grid);return;}
 if(!Number.isInteger(idx)||idx<0||idx>=list.length){location.hash='home';return;}
 browser.append(button('← 返回'+(isSensor?'常用传感器':'数据处理'),listView));
 detail.hidden=false;
 if(isSensor){const article=sensorArticles[idx].cloneNode(true);article.querySelector('.mini').replaceWith(diagram(idx));detail.append(article);}
 else if(idx===1){detail.append(flow(1));usage.hidden=false;operations.hidden=false;}
 else {const d=data[idx];const h=document.createElement('h2');h.textContent=d[0]+'处理';detail.append(h,flow(idx));['输入检查','处理流程','使用注意'].forEach((title,i)=>{const article=document.createElement('article');const heading=document.createElement('h3');heading.textContent=title;const p=document.createElement('p');p.textContent=d[i+2];article.append(heading,p);detail.append(article);});}
}
document.addEventListener('click',e=>{const b=e.target.closest('[data-view]');if(b)location.hash=b.dataset.view;});
window.addEventListener('hashchange',()=>{render();window.scrollTo({top:0,behavior:'auto'});});render();
