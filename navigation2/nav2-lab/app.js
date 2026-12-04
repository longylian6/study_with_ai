'use strict';

/* 版块清单：新增实验室时，只需在这里加一条，并在 index.html 里加上对应的 .panel。 */
const SECTIONS = [
  {id:'overview', index:'00', title:'总览', sub:'导航链路全景', status:'ready'},
  {id:'chassis', index:'01', title:'底盘运动学', sub:'差分 · 阿克曼 · 麦轮 · 四轮四转', status:'ready'},
  {id:'sensors', index:'02', title:'传感器', sub:'原理与问题 · 点云预处理 · 使用诊断', status:'ready'},
  {id:'perception', index:'03', title:'感知', sub:'Costmap · 线程 · Layers · Filters', status:'ready'},
  {id:'planner', index:'04', title:'全局路径', sub:'NavFn · Theta* · Smac · Hybrid · Lattice', status:'ready'},
  {id:'controller', index:'05', title:'局部控制', sub:'DWB · MPPI · MPC · RPP · Graceful · Shim', status:'ready'},
  {id:'postprocess', index:'06', title:'速度后处理', sub:'Smoother → Monitor → 底盘', status:'ready'},
];

const nav = document.querySelector('#sections');
const panels = new Map([...document.querySelectorAll('.panel')].map(p => [p.dataset.section, p]));

nav.innerHTML = SECTIONS.map(s => `
  <button class="nav-item ${s.status}" data-section="${s.id}" aria-pressed="false">
    <span class="idx">${s.index}</span>
    <span class="title"><i class="dot"></i>${s.title}</span>
    <span class="sub">${s.sub}</span>
  </button>`).join('');

const buttons = [...nav.querySelectorAll('.nav-item')];

function activate(id, options = {}) {
  if (!panels.has(id)) id = 'overview';
  for (const [key, panel] of panels) panel.classList.toggle('active', key === id);
  for (const button of buttons) {
    const on = button.dataset.section === id;
    button.classList.toggle('active', on);
    button.setAttribute('aria-pressed', String(on));
  }
  const panel = panels.get(id);
  const frame = panel.querySelector('iframe[data-src]');
  if (frame && !frame.src) {
    frame.src = frame.dataset.src;
    frame.addEventListener('load', () => panel.classList.add('loaded'), {once: true});
  }
  if (options.scroll !== false) window.scrollTo({top: 0, behavior: 'auto'});
  document.title = `${SECTIONS.find(s => s.id === id)?.title ?? 'NAV LAB'} · NAV LAB`;
}

/* 路由：#/chassis 之类；iframe 只挂载一次，切回来时保留内部状态。 */
function route() {
  const id = (location.hash || '#/overview').replace(/^#\/?/, '') || 'overview';
  activate(id);
}

nav.addEventListener('click', e => {
  const button = e.target.closest('.nav-item');
  if (!button) return;
  location.hash = `#/${button.dataset.section}`;
});

document.addEventListener('click', e => {
  const target = e.target.closest('[data-go]');
  if (!target) return;
  location.hash = `#/${target.dataset.go}`;
});

document.addEventListener('keydown', e => {
  const target = e.target.closest('[data-go][role="link"]');
  if (!target || (e.key !== 'Enter' && e.key !== ' ')) return;
  e.preventDefault();
  location.hash = `#/${target.dataset.go}`;
});

window.addEventListener('hashchange', route);
route();
