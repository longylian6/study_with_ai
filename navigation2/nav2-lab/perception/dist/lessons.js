(function(root){
'use strict';
const layerPath='nav2_costmap_2d/plugins/',filterPath=layerPath+'costmap_filters/';
const L={
static:{name:'Static Layer',type:'layer',tag:'占据地图 → 代价底图',input:'map / map_updates（OccupancyGrid）',output:'本层二维栅格 → 合成目标',summary:'把 SLAM / Map Server 给出的占据地图转换为导航代价；静态表示数据来源，不表示地图永远不会变化。',steps:[
['接收地图','incomingMap 接收分辨率、原点、尺寸与占据值；后续完整地图可先缓存在 map_buffer_。incomingUpdate 只更新消息指定的子窗口。'],
['占据值转换','未知值按 track_unknown_space 转为 255 或 0；达到 lethal_cost_threshold 转为 254。trinary_costmap=true 时，其余已知占据值为 0；false 时按占据值缩放。'],
['报告脏窗口','updateBounds 消费待处理地图，并把地图变化范围加入公共边界。rolling costmap 与静态地图的窗口、坐标系可以不同。'],
['拷入合成地图','非 rolling 且 use_maximum=false 时 true overwrite；启用 use_maximum 时取 max。rolling 时按坐标对应逐格取样。后续障碍与膨胀继续处理这个结果。']
],formula:'unknown → 255 / 0；occupied ≥ threshold → 254；其余 → 0（trinary）',thread:'地图订阅使用节点默认 callback group，由宿主 executor 调度；incomingMap / incomingUpdate 与更新路径用本层 mutex 协作。updateBounds、updateCosts 都在地图更新线程。',params:[['map_topic / map_subscribe_transient_local','地图话题 / 持久订阅','持久订阅可接收 Map Server 已发布的最新地图。'],['subscribe_to_updates','bool','是否接收 map_updates 的局部更新。'],['track_unknown_space / trinary_costmap','costmap 级参数','决定未知区域与非致命占据值的转换。'],['use_maximum','costmap 级参数','决定 Static 的 overwrite / max 合并。']],source:layerPath+'static_layer.cpp',limit:'上方演示固定已有二维地图，只展示已知 / 未知转换和全窗合成；不模拟异尺寸地图重采样或 map_updates 的消息传输。',scene:'static'},
obstacle:{name:'Obstacle Layer',type:'layer',tag:'射线清除 → 端点标记',input:'LaserScan / PointCloud2 + TF',output:'二维障碍缓存 → master',summary:'把观测命中点标成障碍，把传感器到命中点之间可见的射线清为空闲。上一周期的障碍不会仅因为没有新命中就自动消失。',steps:[
['回调缓存观测','message_filters 等待所需 TF；LaserScan 投影成点云。ObservationBuffer 把点转换到 global_frame，按高度筛选，并保留传感器原点、时间和作用距离。'],
['读取观测 / raytrace','updateBounds 获取 marking 与 clearing 观测，检查 freshness。先对全部 clearing 观测 raytrace，清除射线沿途的旧障碍。关闭 clearing 可观察红色残影。'],
['marking 命中点','随后遍历全部 marking 点，在 obstacle_min/max_range 和高度范围内写 254。先清后标避免另一条射线抹掉本周期有效命中。可配置机器人足迹清除。'],
['合并障碍层','updateCosts 根据 combination_method 将本层栅格合入合成目标。max 模式下，观测空闲不能清除 Static Layer 的墙；未知值 255 需要特殊语义，不能直接 Math.max。']
],formula:'本层：先 clear(ray) = 0，再 mark(hit) = 254 → merge(master, layer)',thread:'带 callback_group_ 的传感器订阅由 costmap 专用 SingleThreadedExecutor 调度。若消息等待 TF，MessageFilter 放行后的处理也可能在 TF 通知路径执行；因此不能把所有点云处理绝对限定在观测线程。ObservationBuffer::lock/unlock 保护写入与更新线程读取，本层栅格也有 mutex。Voxel 继承这条观测通路。',params:[['observation_sources / data_type','输入源 / 消息类型','LaserScan 或 PointCloud2；每个源可独立配置。'],['marking / clearing','bool / bool','命中点标记与自由空间射线清除分别开关。'],['obstacle_max_range / raytrace_max_range','m','标记距离与清除距离是两种限制。'],['observation_persistence','s','0 表示只保留最近一次观测，不是立即删除全部观测。'],['expected_update_rate','s（该源码实现）','允许的观测间隔；用于 isCurrent，不是调节订阅 Hz。'],['combination_method','0 overwrite / 1 max','按本地源码选择覆盖或最大代价。']],source:layerPath+'obstacle_layer.cpp',limit:'图中使用整格 Bresenham 射线与固定点云，不模拟 TF 等待、时间队列、高度筛选和距离截断。点击栅格可改变命中点横坐标。',scene:'obstacle'},
voxel:{name:'Voxel Layer',type:'layer',tag:'三维体素 → 二维投影',input:'点云观测 + TF + 高度范围',output:'3D voxel grid + 2D costmap',summary:'在二维地图每个 (x,y) 上保留一列三维占据状态；先在 3D 中清除 / 标记，再按阈值投影成二维障碍，适合桌面、悬空物体等有高度差的场景。',steps:[
['建立体素柱','origin_z 与 z_resolution 决定高度离散，z_voxels 决定有效高度格数。未观测的体素是 unknown；本地紧凑实现每柱最多 16 个高度格。'],
['三维清除与标记','继承 Obstacle 的观测缓存。updateBounds 先做 3D raytrace，再把高度与范围内命中写到相应 voxel；不是先把所有点压扁再清除。'],
['按柱投影','一柱 marked 数量严格大于 mark_threshold 才判二维 lethal；否则 unknown 数量超过 unknown_threshold 判未知，剩余为 free。演示可增加阈值，看有命中的柱仍被判为空闲。'],
['合入二维代价图','继承障碍层的 updateCosts 合并二维投影。可选发布 voxel_map 供调试，但规划器通常仍使用二维 master，不直接在 3D 体素中搜索。']
],formula:'n_mark > mark_threshold → 254；否则 n_unknown > unknown_threshold → 255；否则 → 0',thread:'不额外为每列或每个插件启动线程。沿用专用观测 executor + ObservationBuffer；3D 更新、2D 投影、合层在 map_update_thread_ 顺序执行。',params:[['origin_z / z_resolution','m / m','体素高度起点 / 每格高度。'],['z_voxels','1～16','有效体素层数，决定覆盖高度。'],['mark_threshold','计数','超过阈值才投影为 lethal，默认 0。'],['unknown_threshold','计数','超过阈值才投影为 unknown；源码补偿未使用的 16 位高度。'],['publish_voxel_map','bool','发布调试三维数据，增加通信成本。']],source:layerPath+'voxel_layer.cpp',limit:'图旁展示三根 4 格体素柱与严格阈值投影；不复刻位压缩存储、3D 射线或无效高度位补偿。',scene:'voxel'},
range:{name:'Range Sensor Layer',type:'layer',tag:'测距扇区 → 概率 → 阈值',input:'sensor_msgs/Range（超声 / 红外）',output:'概率栅格 → 二维代价',summary:'Range 的 field_of_view 表示一片扇区内的距离约束，不能当作有明确方位的单束激光。该层根据传感器模型更新占据概率，再阈值化为可合并的代价。',steps:[
['缓冲测距消息','默认 callback group 中的订阅回调，把 Range 消息加入队列；输入可区分 variable、fixed 或 all。'],
['扇区证据更新','updateBounds 取出消息并变换传感器坐标，按角度和距离权重更新扇区格的概率。回波附近倾向 occupied，回波前倾向 free；不是整个扇区都标成障碍。'],
['按概率阈值分类','概率严格高于 mark_threshold 标记 254，严格低于 clear_threshold 得到 0，中间概率保持不写。上方调节测距，观察障碍弧前移。'],
['最大代价合成','updateCosts 在脏窗口中逐格合入；只提高已知 master 代价（或补充 unknown）。低概率 free 不能覆盖其他层的 lethal。']
],formula:'p > mark_threshold → 254；p < clear_threshold → 0；中间范围不写入',thread:'Range 订阅由宿主 executor 调度；range_message_mutex_ 保护消息队列交接；实际概率更新在地图线程的 updateBounds 内执行，updateCosts 随后合层。',params:[['topics / input_sensor_type','列表 / ALL、FIXED、VARIABLE','按 Range 传感器类型接收数据。'],['phi / inflate_cone','模型参数','控制概率模型与扇区覆盖。'],['mark_threshold / clear_threshold','默认 .8 / .2','占据与空闲的概率阈值。'],['no_readings_timeout / clear_on_max_reading','s / bool','数据超时与最大测距时的清除策略。']],source:layerPath+'range_sensor_layer.cpp',limit:'交互使用三档概率 .1 / .5 / .9 的扇区示意，不实现源码的角度权重、连续贝叶斯积累或固定测距的 ±Inf 分支。',scene:'range'},
denoise:{name:'Denoise Layer',type:'layer',tag:'连通域 → 删除小障碍组',input:'前序 layer 已写入的合成窗口',output:'原位清除噪声后的合成窗口',summary:'没有传感器订阅，也不持有独立观测地图。直接在前序层输出上寻找孤立小障碍组，因此在 plugins 中的位置决定它处理什么。',steps:[
['读取前序结果','updateBounds 不扩大窗口。updateCosts 对合成目标的当前 ROI 建立图像视图；应放在产生障碍的层之后、Inflation 之前。'],
['识别邻接关系','4 连通只认上下左右；8 连通也认对角。调节连通方式，观察对角接触的两个格被拆成两组还是连成一组。'],
['过滤小组','组大小小于 minimal_group_size 才清为 0；等于阈值保留。阈值为 2 时源码使用单点快速过滤，更大值走连通域分割。'],
['交给后续膨胀','清除噪声后，后续 Inflation 只围绕剩余 lethal 构造代价场。去噪可能删除真实小物体，需要按传感器分辨率与最小目标尺寸选择阈值。']
],formula:'|connected_component| < minimal_group_size → 清为 0',thread:'没有专用线程与回调；只在地图更新线程执行。它直接访问本轮 master 的 ROI，依靠外层地图锁序列化。',params:[['minimal_group_size','格数，默认 2','小于此大小的组被清除；≤1 时不处理。'],['group_connectivity_type','4 / 8，默认 8','是否把对角邻居视为同一组。'],['plugins 顺序','Obstacle → Denoise → Inflation','放错位置会对已经膨胀的图去噪，含义不同。']],source:layerPath+'denoise_layer.cpp',limit:'模拟对已知 free 背景上的 254 格分组；源码还根据 track_unknown_space 处理未知背景，并在 ROI 边缘存在窗口语义。',scene:'denoise'},
inflation:{name:'Inflation Layer',type:'layer',tag:'障碍距离 → 指数衰减代价',input:'前序 layer 写入的 lethal 障碍',output:'带安全梯度的二维代价场',summary:'从 254 障碍向外扩散，把机器人内切半径与离障距离转换成代价，让规划和控制不仅知道“撞不撞”，也能偏好远离障碍。',steps:[
['扩张更新边界','updateBounds 给本轮与上一轮变化范围加 inflation_radius，确保障碍移动后，旧膨胀区也会重算；参数变化可触发全图重膨胀。'],
['收集障碍种子','updateCosts 从前序层写出的 lethal 格出发，使用距离与代价缓存传播。实现按到种子距离处理格子，不是反复对相邻 cost 求平均。'],
['计算衰减代价','d=0 为 254，0<d≤r_inscribed 为 253，外圈按 252·exp(−k(d−r_inscribed)) 取整；超过 inflation_radius 不增加代价。k 越大衰减越快。'],
['供规划与控制读取','代价梯度影响规划代价与局部障碍评价，但 1～252 不是碰撞概率。多边形足迹的方向碰撞仍需足迹检测；内切半径不能替代完整外形。']
],formula:'C(d) = 254 [d=0]；253 [d≤rᵢ]；⌊252 exp(−k(d−rᵢ))⌋ [d≤R]',thread:'本地 Inflation 不创建工作线程；由 map_update_thread_ 串行调用，内部 mutex 保护缓存与参数。其它 Nav2 版本的并行实现不能套到本地线程计数。',params:[['inflation_radius','m','膨胀作用半径 R。'],['cost_scaling_factor','m⁻¹','指数衰减系数 k；增大使外圈代价更快降低。'],['robot_radius / footprint','costmap 级参数','决定机器人内切半径。'],['inflate_unknown / inflate_around_unknown','bool','控制是否写入未知区、是否围绕未知格膨胀。']],source:layerPath+'inflation_layer.cpp',limit:'图中距离以格为单位，r_inscribed=1 格；使用直接最近障碍距离求值，便于看清公式，不复刻源码的缓存队列与未知空间选项。',scene:'inflation'},
keepout:{name:'Keepout Filter',type:'filter',tag:'区域掩膜 → 禁行代价',input:'CostmapFilterInfo + OccupancyGrid mask',output:'写 combined costmap 的区域代价',summary:'把业务定义的禁行区加到最终导航地图。区域来自独立 mask，不要求传感器在那里看到真实障碍。',steps:[
['订阅 FilterInfo','activate → initializeFilter。先接收 CostmapFilterInfo，获得 filter_mask_topic；Keepout 要求默认 base / multiplier。'],
['缓存区域掩膜','收到 OccupancyGrid 后转换为 mask_costmap_ 并记录坐标系与变化范围。mask 的 100 转为 254；unknown 不写入。'],
['对齐坐标 / 叠加','updateBounds 报告变化；updateCosts → process 把 combined 的窗口坐标映射到 mask，按最大代价叠加，不能用自由 mask 清除已有障碍。'],
['禁行结果交给导航','只改最终 combined，primary 保留纯 layer 结果。前序 Inflation 不会再处理新增禁行格；禁行边缘的足迹安全要单独设计，不能假设已有普通膨胀。']
],formula:'combined(i,j) ← max_known(combined(i,j), mask_cost(i,j))',thread:'info / mask 回调在宿主默认 executor；maskCallback 与 process 通过 CostmapFilter::mutex_t 保护共享 mask。process 在地图更新线程执行，无独立 filter 工作线程。',params:[['filter_info_topic','话题','先找到 FilterInfo，再由它指定 mask 话题。'],['enabled / transform_tolerance','bool / s','控制开关与 mask 坐标变换容差。'],['mask 值','0～100 / -1','100 为完全禁行，0 不加代价，-1 跳过。'],['filters 顺序','配置顺序','全部 layer 合成后再逐个处理 filter。']],source:filterPath+'keepout_filter.cpp',limit:'演示 mask 与 costmap 同分辨率、同坐标系且无旋转，保留 max 合并与 primary 隔离。',scene:'keepout'},
speed:{name:'Speed Filter',type:'filter',tag:'当前位置 → 区域限速消息',input:'FilterInfo(type 1 / 2) + mask + robot pose',output:'nav2_msgs/SpeedLimit → Controller Server',summary:'查询机器人当前位置的区域编号，把 mask 数值转换为百分比或绝对速度限制；不把整片区域写成障碍，也不直接发布 cmd_vel。',steps:[
['接收配置与掩膜','FilterInfo 的 type=1 为最大速度百分比，type=2 为 m/s；base、multiplier 定义 mask 值到限速的线性映射。'],
['定位机器人所在格','updateBounds 记录机器人位姿；updateCosts → process 把位姿变换到 mask_frame，取当前位置一个 mask 格，不扫描整张图来生成速度。'],
['解码限速 / 特殊值','mask∈[1,100] 时 L=base+multiplier·mask。mask=0 直接表示无额外限速；unknown=-1、TF 失败或越界时本地代码不产生新限速。结果非法则回退无额外限速。'],
['变化时发布消息','限速值变化时发布 SpeedLimit（含 percentage）。Controller Server 订阅后调用控制器 setSpeedLimit；限速执行能力取决于控制器。最终地图数值不变。']
],formula:'mask > 0：limit = base + multiplier × mask；mask = 0：NO_SPEED_LIMIT',thread:'FilterInfo / mask 由宿主 executor 更新，filter mutex 保护缓存。process 与限速发布在地图更新线程内运行；Controller Server 在自己的 executor 中接收消息。',params:[['filter_info_topic / speed_limit_topic','输入 / 输出话题','默认输出 speed_limit，需与 Controller Server 订阅连接。'],['type（FilterInfo）','1 百分比 / 2 m/s','这是消息字段，不是 SpeedFilter 的本地参数。'],['base / multiplier（FilterInfo）','线性映射','百分比结果要求 0～100，绝对值要求非负。']],source:filterPath+'speed_filter.cpp',limit:'演示同一坐标系与有效掩膜。图中 0 显示为“无额外限速”，不解释成停车；不模拟消息 QoS 与控制器内部限速实现。',scene:'speed'},
binary:{name:'Binary Filter',type:'filter',tag:'区域值 → 布尔状态',input:'FilterInfo(type 3) + mask + robot pose',output:'std_msgs/Bool 区域状态话题',summary:'用机器人当前位置的区域值触发布尔状态，供任务节点启停设备等业务使用；Binary 不把区域变成致命障碍。',steps:[
['接收配置与初始状态','FilterInfo 提供 mask 话题、base / multiplier。Binary 要求 type=3；default_state 决定未触发时的状态，binary_state_topic 指定输出。'],
['读取当前位置 mask','与 Speed 相似，把机器人位姿变换到 mask_frame 并取当前格。unknown 不改变状态；机器人走到 mask 范围外时恢复 default_state。'],
['严格阈值比较','若 base+multiplier·mask > flip_threshold，状态变为 !default_state；相等或更小时恢复 default_state。不是每个周期都再次取反。'],
['状态变化发布 Bool','只在需要切换时 changeState 发布 Bool；初始化和 reset 也会发布默认状态。下游任务节点消费，combined 地图数值保持原样。']
],formula:'state = (base + multiplier × mask > threshold) ? !default_state : default_state',thread:'宿主 executor 的配置 / mask 回调与更新线程 process 使用 filter mutex 协作；Bool 在地图更新线程发出，业务消费者独立运行。没有插件私有线程。',params:[['flip_threshold','数值','严格大于阈值触发；等于不触发。'],['default_state','bool','触发状态总是它的反值，而不是不断翻转。'],['binary_state_topic','话题','std_msgs/Bool 输出，需下游业务订阅。'],['type / base / multiplier','FilterInfo 字段','type=3，线性转换后再比较。']],source:filterPath+'binary_filter.cpp',limit:'上方 default_state=false，base=0、multiplier=1。模拟稳定 mask 与位置；不连接真实业务设备。',scene:'binary'}
};
const threads=[
{name:'宿主 executor',sub:'默认 callback group',events:['map / info / mask','更新层缓存（锁）','Range 消息入队','动态参数 / 服务','等待新回调','消费者回调独立'],text:'Static、Range 与三个 filter 的订阅使用默认 callback group，由外部节点 executor 调度。宿主是否单线程由启动方式决定。'},
{name:'观测 executor',sub:'Costmap 专用线程 ①',events:['Scan / PointCloud2','MessageFilter 等 TF','投影 / 高度筛选','写 ObservationBuffer','释放观测锁','等待下一帧'],text:'on_configure 创建 SingleThreadedExecutor 与 NodeThread，专门调度显式 callback_group_；Obstacle / Voxel 的传感器订阅在此执行。图中展示 TF 已可用的常见路径；等待中的消息由 TF 通知放行时，MessageFilter 的输出处理也可能在 TF 通知路径运行。'},
{name:'TF listener',sub:'默认自带 spin 线程',events:['接收 /tf、/tf_static','写入 TF Buffer','解锁可变换消息','提供机器人位姿','提供 mask 变换','继续监听'],text:'本地 TransformListener 使用默认 spin_thread=true，一般另有 TF 线程。它提供变换缓存，不生成 costmap 栅格。'},
{name:'地图更新',sub:'Costmap 专用线程 ②',events:['读机器人位姿 / TF','加 master 锁','全部 updateBounds','reset → 全部 updateCosts','copy → filters','按发布频率发布 / sleep'],text:'on_activate 启动 map_update_thread_。锁内顺序执行 layer 与 filter；mapUpdateLoop 同时负责按 publish_frequency 发布，没有额外的发布线程。'},
{name:'规划 / 控制',sub:'Costmap 外部执行上下文',events:['等待各自周期','检查 current / 有效性','获取地图访问锁','读取 combined','算路径 / 速度','释放锁 / 输出'],text:'Planner / Controller 有自己的调度和访问方式。它们通常直接使用进程内 Costmap2DROS，不必等待 RViz 对应的 costmap topic 发布。'}
];
root.CostmapLessons={plugins:L,threads};if(typeof module!=='undefined'&&module.exports)module.exports={plugins:L,threads};
})(typeof globalThis!=='undefined'?globalThis:this);
