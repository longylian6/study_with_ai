# 速度后处理实验室

按顺序解释完整指令链：速度来源 → Velocity Smoother → Collision Monitor → 底盘执行与超时。入口为根目录 `index.html#/postprocess`，也可直接打开 `dist/index.html`。

本地 `nav2_bringup/launch/navigation_launch.py` 默认只有 controller/behavior → `cmd_vel_nav` → smoother → `cmd_vel`，未自动串入 Collision Monitor。页面给出扩展链的正确话题连接：smoother 输出 `cmd_vel_smoothed`，Monitor 接收后独占最终 `cmd_vel`；不修改 ROS 的实际配置。

## 演示

- 正常速度阶跃：观察绝对速度限幅、斜率限制和发布死区。
- 3 s 出现障碍：比较 stop、slowdown、approach 对平滑输出的进一步限制。
- 4 s 上游断流：保留最后目标至输入超时 1 s，随后按减速度降为零。
- 3 s 最终话题断流：底盘保留最后命令，超过 0.5 s 后速度目标归零。

时序图显示速度命令 / 目标，不表示真实车速。拖动时间线查看每级数值；点击 pipeline 阶段切换公式、源码逻辑和参数。

## 模型

`dist/pipeline.js` 提供可测试的两轴平滑器与纵向场景模拟。平滑器复现绝对限幅、同号加速 / 反向减速选择、速度增量同比缩放，以及死区前内部状态保存。页面模拟 OPEN_LOOP 和纵向速度；CLOSED_LOOP / odom 在说明中解析。

本地 Collision Monitor 源码只有 stop、slowdown、approach 三种动作。模型以固定相对距离的点障碍演示；区域阈值采用源码的 `points > max_points`。Approach 以直线和圆形足迹的 TTC 近似代替源码的完整足迹前向模拟；不会模拟机器人或障碍实际运动。多个区域选更保守结果的逻辑在页面解释。

源码来源：

- `src/navigation2/nav2_velocity_smoother/src/velocity_smoother.cpp`
- `src/navigation2/nav2_collision_monitor/src/{collision_monitor_node,polygon,source}.cpp`
- `src/navigation2/nav2_bringup/launch/navigation_launch.py`
- `src/qilin_robot/chassis_node/src/chassis_node.cpp`
- `src/qilin_robot/chassis_node/config/chassis_node_params.yaml`

测试：仓库根目录 `npm test` 或 `node --test postprocess/tests/*.test.cjs`。
