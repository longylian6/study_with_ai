/* Explanations and parameters of the browser implementations in engine.js. */
(function(root){
 'use strict';
 const common=[['代价权重 k','0 / 2 / 6','每步代价中的地图惩罚，由上方控件选择。']];
 const navSteps=[
  ['输入与状态','状态为栅格 (x, y)，起点势值 P=0，其余为 ∞。地图代价 C 转为通行代价 c。',String.raw`c = 1 + k\frac{C}{252}`],
  ['四邻域势值更新','取左右最小势值 a、上下最小势值 b，令 L=min(a,b)，z=|a−b|/c。根据两个方向的势值更新当前格。',String.raw`P=\begin{cases}L+c,&|a-b|\ge c\\L+c(-0.2301z^2+0.5307z+0.7040),&|a-b|<c\end{cases}`],
  ['梯度与路径恢复','目标势值确定后，从目标沿下降方向前进，再反转路径。梯度退化或碰撞时尝试相邻的较低势值点。',String.raw`\mathbf p_{k+1}=\mathbf p_k-0.32\frac{\nabla P}{\lVert\nabla P\rVert}`]
 ];
 const lessons={
  'nav-dijkstra':{title:'NavFn · Dijkstra',steps:[navSteps[0],['传播顺序','每次处理累计势值最小的栅格，不使用目标方向的启发估计。',String.raw`\operatorname{priority}=P,\qquad h=0`],navSteps[1],navSteps[2]],params:[...common,['传播邻域','4 邻域','上下左右更新势值。'],['提取步长','0.32 格','沿插值后的势场下降。'],['传播预算','12000 次','本页搜索状态处理上限。']]},
  'nav-astar':{title:'NavFn · A*',steps:[navSteps[0],['传播顺序','目标的欧氏距离作为启发项，只改变处理顺序，不写入累计势值 P。',String.raw`\operatorname{priority}=P+h,\qquad h=\lVert\mathbf p-\mathbf p_{\mathrm{goal}}\rVert`],navSteps[1],navSteps[2]],params:[...common,['启发估计','欧氏距离','优先处理朝向目标的栅格。'],['传播邻域','4 邻域','与 Dijkstra 使用相同势值更新。'],['提取步长','0.32 格','路径沿势场下降提取。'],['传播预算','12000 次','本页搜索状态处理上限。']]},
  theta:{title:'Theta*',steps:[
   ['输入与状态','每个栅格保存累计代价 g 和父节点 parent。按 g+h 选择当前节点。',String.raw`f=g+\lVert\mathbf p-\mathbf p_{\mathrm{goal}}\rVert`],
   ['八邻域扩展','检查邻居的可通行性与连接线碰撞，计算沿线累计代价。',String.raw`g_{\mathrm{new}}=g(n)+\operatorname{cost}(n,n^\prime)`],
   ['视线检查与父节点重连','当前节点与父节点的父节点之间若可直连，比较重连代价；更低时更新父节点。',String.raw`g_{\mathrm{candidate}}=g(a)+\operatorname{cost}(a,n)`],
   ['路径恢复','从目标逐个访问父节点直到起点，反转后输出折线路径。',String.raw`n\leftarrow\operatorname{parent}(n)`]
  ],params:[...common,['邻域','8 邻域','直连允许跨越中间栅格。'],['线段采样','每格 10 段','检查碰撞并累加沿线代价。'],['启发估计','欧氏距离','估计到目标的剩余距离。']]},
  smac:{title:'Smac 2D',steps:[
   ['输入与状态','搜索状态为 (x,y)，每个栅格保存 g 和父节点。',String.raw`f=g+\lVert\mathbf p-\mathbf p_{\mathrm{goal}}\rVert`],
   ['八邻域扩展','直行距离为 1，对角距离为 √2；以邻居的地图代价惩罚本步距离。',String.raw`\Delta g=d\left(1+k\frac{C}{252}\right)`],
   ['父节点回溯','到达目标后沿父节点恢复原始路径。朝向不属于二维搜索状态。',String.raw`n\leftarrow\operatorname{parent}(n)`],
   ['位置平滑与朝向','端点固定，数据项限制偏离，平滑项减小折角。碰撞则保留上一轮安全路径，最后按路径切线赋朝向。',String.raw`\mathbf q_i\leftarrow\mathbf q_i+0.2(\mathbf p_i-\mathbf q_i)+0.3(\mathbf q_{i-1}+\mathbf q_{i+1}-2\mathbf q_i)`]
  ],params:[...common,['邻域','8 邻域','直行和对角移动。'],['平滑门槛','≥12 个路径点','不足时直接保留原始路径。'],['平滑迭代','最多 22 轮','候选碰撞时停止。'],['数据 / 平滑权重','0.2 / 0.3','分别控制贴近原路径和减小折角。']]},
  hybrid:{title:'Hybrid-A*',steps:[
   ['输入与状态','状态为 (x,y,θ)，起点和目标均包含朝向。空间位置连续，朝向分桶用于搜索去重。',String.raw`\mathbf s=(x,y,\theta)`],
   ['车辆运动投影','从当前位姿生成直行、左弧、右弧。沿每段曲线采样检查足迹和线段碰撞。',String.raw`\begin{aligned}x^\prime&=x+R(\sin\theta^\prime-\sin\theta)\\y^\prime&=y-R(\cos\theta^\prime-\cos\theta)\end{aligned}`],
   ['代价与优先队列','运动长度叠加平均地图代价和转弯惩罚；启发项包含目标距离与朝向差。',String.raw`\Delta g=\ell\left(1+k\frac{\bar C}{252}\right)p_{\mathrm{turn}}`],
   ['运动序列恢复','目标位置和朝向满足容差后，回溯父状态，拼接各段采样位姿。',String.raw`\mathcal P=\mathcal S_0\oplus\mathcal S_1\oplus\cdots`]
  ],params:[...common,['朝向分桶','16 档','每档 22.5°。'],['运动长度','1.18 格','每段采样 10 个位姿。'],['转弯惩罚','1.08','直行系数为 1。'],['位置 / 朝向容差','0.7 格 / 约 12°','共同判断到达目标。']]},
  lattice:{title:'State Lattice',steps:[
   ['输入与状态','状态为 (x,y,θ)，起终朝向对齐到离散档位。',String.raw`\theta_j=j\frac{\pi}{4}`],
   ['选择运动基元','按当前朝向选择预定义的直行、转弯、原地旋转动作，展开其采样点。',String.raw`\operatorname{successors}(\mathbf s)=\operatorname{primitives}(\theta)`],
   ['碰撞与累计代价','沿基元检查足迹与连接线，按长度、平均地图代价和转弯惩罚计算 g。',String.raw`f=g+h(x,y,\theta)`],
   ['基元路径恢复','回溯父状态，按顺序拼接每条基元内的采样点。',String.raw`\mathcal P=\mathcal M_0\oplus\mathcal M_1\oplus\cdots`]
  ],params:[...common,['朝向分桶','8 档','每档 45°。'],['基元集合','直行 / 转弯 / 原地旋转','本页内置，未加载外部基元文件。'],['转弯惩罚','1.08','保持直行代价较低。'],['位置 / 朝向容差','0.7 格 / 约 25°','共同判断到达目标。']]}
 };
 // Selected Nav2 parameters, verified against this workspace's plugin declarations.
 const navParams=[['use_astar','false / true','选择 Dijkstra / A* 势传播。'],['tolerance','0.5 m','目标容差。'],['allow_unknown','true','允许搜索未知区域。'],['use_final_approach_orientation','false','是否以末段方向作为终点朝向。']];
 const pluginParams={
  'nav-dijkstra':navParams,'nav-astar':navParams,
  theta:[['how_many_corners','8','邻域数量，可取 4 或 8。'],['w_euc_cost','1.0','路径长度权重。'],['w_traversal_cost','2.0','地图通行代价权重。'],['allow_unknown','true','是否允许未知区域。'],['use_final_approach_orientation','false','末端朝向策略。']],
  hybrid:[['motion_model_for_search','DUBIN','搜索运动模型。'],['angle_quantization_bins','72','朝向离散数量。'],['minimum_turning_radius','0.4 m','车辆最小转弯半径。'],['reverse_penalty','2.0','倒车惩罚。'],['change_penalty','0.0','转向变化惩罚。'],['non_straight_penalty','1.2','非直行惩罚。'],['cost_penalty','2.0','地图代价惩罚。'],['analytic_expansion_ratio','3.5','解析连接尝试频率。'],['tolerance','0.25 m','目标容差。']],
  lattice:[['lattice_filepath','运动基元 JSON','定义车型、朝向档位与可行动作。'],['allow_reverse_expansion','false','是否扩展反向基元。'],['rotation_penalty','5.0','原地旋转惩罚。'],['reverse_penalty','2.0','倒车惩罚。'],['change_penalty','0.05','转向变化惩罚。'],['non_straight_penalty','1.05','非直行惩罚。'],['cost_penalty','2.0','地图代价惩罚。'],['analytic_expansion_ratio','3.5','解析连接尝试频率。'],['tolerance','0.25 m','目标容差。']]
 };
 for(const [id,params] of Object.entries(pluginParams))lessons[id].pluginParams=params;
 root.PlannerLessons=lessons;
 if(typeof module!=='undefined'&&module.exports)module.exports=lessons;
})(typeof globalThis!=='undefined'?globalThis:this);
