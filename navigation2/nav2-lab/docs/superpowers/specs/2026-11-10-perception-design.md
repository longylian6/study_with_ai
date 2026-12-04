# 感知与 Costmap 更新教学设计

在底盘运动学与全局路径之间增加感知入口，保留纯静态、无依赖、file:// 可直接打开的使用方式。新增 perception/dist，与其它实验室使用相同的 iframe 懒加载方式。

页面有四个视角：更新流水线、线程协作、Layer 插件、Filter 插件。流水线用栅格快照展示传感器缓存、更新边界、窗口重置、顺序合层、primary 到 combined 的复制、filter 和发布；可播放、暂停、单步和拖动。线程图按本地源码区分宿主 executor、costmap 专用观测 executor、TF listener、地图更新线程和外部消费者，明确不是一个插件一个线程，发布在地图更新线程中按另一频率触发。

Layer 依本地 costmap_plugins.xml 覆盖 Static、Obstacle、Voxel、RangeSensor、Denoise、Inflation。Filter 覆盖 Keepout、Speed、Binary。每个条目包括输入输出、算法步骤、交互图、关键参数、执行线程与共享数据、适用限制、源码入口。说明层的缓存与合成分离、updateBounds 与 updateCosts 的两遍顺序遍历、未知值语义、raytrace 清除和标记顺序、filter 结果不反馈到 primary，以及 Speed/Binary 发布消息而非修改代价。

模拟计算放在 engine.js，可由浏览器普通 script 或 Node require 使用；教学数据在 lessons.js；DOM 与 SVG 绘制在 app.js。采用可复现的小栅格演示，不连接 ROS，不宣称逐行复刻 Nav2。算法测试核对清除、未知合并、膨胀、连通域、体素阈值与 filter 输出；浏览器检查路由、所有插件、播放和移动端布局。

技术依据以工作区 src/navigation2/nav2_costmap_2d 为准，官方文档用于交叉核对。新版本存在但本地未注册的插件不混入本地清单。
