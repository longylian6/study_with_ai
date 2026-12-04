# 感知与 Costmap 实验室

从根页面 `#/perception` 进入，或直接打开 `dist/index.html`。纯静态、无依赖、无需 ROS，可通过 file:// 离线使用。

四个视角：

- **更新流水线**：回调缓存、两遍 bounds / costs 遍历、窗口重建、合层、过滤、发布；可播放、单步、拖动，调整命中位置、clearing、膨胀与 filter 开关。
- **线程协作**：宿主 executor、costmap 专用观测线程、TF listener、地图更新线程、规划 / 控制；点击泳道事件查看职责。线程数量按每个实例和外部执行器分别说明，不假定每个插件独占线程。
- **Layer 插件**：Static、Obstacle、Voxel、Range Sensor、Denoise、Inflation。包含算法步骤、栅格图、参数实验、线程与锁、参数表、源码路径与简化边界。
- **Filter 插件**：Keepout（修改最终地图）、Speed（发布 SpeedLimit）、Binary（发布 Bool）。包含 FilterInfo → mask 的订阅顺序、primary / combined 隔离与消费者链路。

内容依据同工作区 `src/navigation2/nav2_costmap_2d`，基线提交 `1f46d1e`，并以本地 `costmap_plugins.xml` 为插件范围。官方资料：<https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/>。页面提供上游同名源码链接，上游 main 可能不同于本地版本。

`engine.js` 是可测试的小栅格计算，`lessons.js` 保存内容，`app.js` 处理 DOM / SVG 与播放。演示不是 Nav2 运行时：用整格坐标与全演示窗口重建，省略实时消息、完整 TF、rolling 移位和多边形足迹；体素柱、Range 概率和未知值细节的简化在每个插件页明确说明。

在仓库根目录运行 `npm test`；单独验证本模块：

```sh
node --test perception/tests/*.test.cjs
```

测试覆盖射线清除和标记顺序、未知合并、膨胀、4 / 8 连通去噪、体素严格阈值、限速 / 布尔特殊值以及 filter 不污染 primary。
