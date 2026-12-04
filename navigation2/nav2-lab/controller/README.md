# 局部控制实验室

覆盖当前工作区 `src/navigation2` 中的五类控制器：DWB、MPPI、Regulated Pure Pursuit、Graceful 和 Rotation Shim；另提供独立的 MPC 教学实现。

打开根目录 `index.html#/controller`，或单独打开 `controller/dist/index.html`。无需安装依赖，支持 `file://`。可用 `?algorithm=dwb|mppi|mpc|rpp|graceful|shim` 直接选中控制器。

选择算法后，图示、控件、控制阶段、LaTeX 公式、参数表和源码位置同步切换。点击“下一阶段”查看单个控制周期的输入、预测、评价与输出。修改路径偏差、机器人朝向、速度和算法专属参数可立即重算；障碍复选框展示足迹碰撞对控制输出的影响。

## 内容与源码

| 控制器 | 演示 | 本地 Navigation2 来源 |
| --- | --- | --- |
| DWB | 45 条速度候选、critic 简化评分、合法候选中取最优 | `nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp` |
| MPPI | 64 条含高斯扰动的控制序列、Softmax 权重、加权更新 | `nav2_mppi_controller/src/optimizer.cpp` |
| RPP | 前视点、追踪曲率、曲率调速、预测碰撞 | `nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp` |
| Graceful | 运动目标位姿、极坐标误差、曲率反馈、调速 | `nav2_graceful_controller/src/smooth_control_law.cpp` 与 `include/nav2_graceful_controller/ego_polar_coords.hpp` |
| Rotation Shim | 方向误差、旋转接管、向主控制器交接 | `nav2_rotation_shim_controller/src/nav2_rotation_shim_controller.cpp` |

页面采用 0.20 m 圆形足迹、差速模型，24 步 × 0.1 s 的预测时域，显示当前周期的预测而非闭环运行。每种算法的“演示范围”说明其具体简化。参数表介绍实际插件的参数作用，不将本页采样数量和固定参数写作 Nav2 默认值。TEB 未包含在当前 Navigation2 源码中，因此未作为本地控制器收录。

## 文件

- `dist/control.js`：可测试的纯函数教学引擎。
- `dist/lessons.js`：每种控制器的逻辑、LaTeX、参数和演示范围。
- `dist/examples.js`：与四步控制逻辑逐行对应的符号释义和连续数值算例。
- `dist/app.js`：切换、控件、Canvas 俯视图和阶段显示。
- `tests/control.test.cjs`：控制方向、评分选择、MPPI 权重、Shim 接管和碰撞回归。

运行 `node --test controller/tests/*.test.cjs`，或仓库根目录 `npm test`。

## DWB Critics 图解

DWB 标签下提供全部 10 个已导出 critic 的独立图解：PathDist、PathAlign、GoalDist、GoalAlign、BaseObstacle、ObstacleFootprint、Oscillation、RotateToGoal、PreferForward、Twirling。来源为本地 `dwb_critics/default_critics.xml`、`src/*.cpp` 与相关头文件。

`dist/critics.js` 保存公式、默认参数、评分与淘汰逻辑，`dist/critic-view.js` 生成 SVG 距离场、前伸点、轮廓碰撞、状态机和分数柱形图。这些图解独立于上方的简化控制周期，未把完整 critics 注入教学采样器。

控制逻辑区按 1–4 步纵向排列，每行左侧解释计算与符号，右侧给出固定数值算例；移动端每步先讲解再显示例子。算例独立于上方实时滑杆。

DWB 第一步右侧提供 StandardTrajectoryGenerator / LimitedAccelGenerator 速度窗口对照，固定当前速度和加减速度，分别按 sim_time 与 sim_period 计算范围，并绘制 XYThetaIterator 的速度网格。`dist/sampling.js` 复现单轴可达范围、等距采样和过零补点；后续 A/B/C 算例采用 Standard 窗口，预测时按加速度逐步逼近目标速度。

每种控制器的文章末尾按计算资源、底盘适配、场景和局限给出定性评价；切换算法同步替换，DWB 评价位于完整 critics 图解之后。资源等级不是网页计时或固定性能排名。

## MPC 与参考 NMPC

`MPC · 约束优化` 标签以线性横向 MPC 作入门。`dist/mpc.js` 使用固定前进速度与小角度模型，显式构建有界凸二次规划，坐标最小化角速度序列；可调预测步数、路径权重、控制变化权重、角速度上限。图示区分求解迭代轨迹、线性预测和非线性差速验证；碰撞时拒绝输出，未在优化器内加入障碍约束。

`dist/mpc-content.js` 提供四步原理、符号释义、三步手算、参数和评价。手算使用不同于交互区的显式配置，并用解析解测试校验。

按用户提供的 [kuralme/mpc_ros2 humble-dev](https://github.com/kuralme/mpc_ros2/tree/humble-dev) 增加非线性 MPC 源码对照，固定版本 `2eec826d307ddf8799310640f9976eac45365868`。`dist/mpc-reference.js` 对照六维状态、角速度 / 加速度控制、七类代价、CppAD / IPOPT 与首项命令换算，并逐步计算指定序列。这是源码结构学习，不是浏览器运行 IPOPT。原项目 MIT 许可，页面提供固定版本源码链接。

参考分支是独立 ROS2 节点，README 的仿真与 Nav2 插件仍为 TODO；检查发现的控制状态门控、求解器成员遮蔽及速度反馈问题在页面折叠说明，未将其视为已验证可部署的插件，也未在工作区安装或修复外部仓库。
