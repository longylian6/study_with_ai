# 底盘运动学实验室

四种底盘的**正解 / 逆解 / Odom** 对照演示：差速、阿克曼、麦克纳姆轮、四轮四转（4WIS4WID）。页面在浏览器本地复现 `qilin_robot` 底盘（第四种）的正逆解，不连接 ROS。

讲解结构统一按「**先理解机器人整体怎么运动 → 再计算每个轮子所在位置的运动 → 最后才计算电机和舵机该怎么动作**」组织，四种底盘共用同一条公式起手：

$$\vec v_i = \vec v_O + \vec\omega \times \vec r_i \quad\Longrightarrow\quad v_{ix} = v_x - \omega_z y_i,\ \ v_{iy} = v_y + \omega_z x_i$$

区别只在**每个轮子能提供几条约束**：差速 2 条、阿克曼 3 条、麦轮 4 条、四轮四转 8 条；约束越多越需要最小二乘。

公式与源码一致（第四种底盘）：

- `src/qilin_robot/chassis_node/src/chassis_node.cpp`：cmd_vel / joint_states 桥接、舵角滤波、话题发布
- `chassis_base.cpp`（tool_chain 里的运动学库）：`kinematics3D()` 逆解、`solveBodyVelocityFromWheelTwist()` 正解、`integrateOdometryBodyTwist()` 积分
- `qilin_hardware/include/qilin_hardware/rdf/keya_joint_units.hpp`：rad/s ↔ rpm、舵角 ↔ Keya 位置增量

## 打开

纯静态页面，双击仓库根目录的 `index.html` 后切到「底盘运动学」即可，不需要服务器；也可以单独打开本目录的 `dist/index.html`。URL 参数：`?model=differential|ackermann|mecanum|four_wheel_steer`、`?dir=inverse|forward`，例如 `dist/index.html?model=mecanum&dir=forward`。

## 四种底盘

| 底盘 | 自由度 | 约束 | 逆解 | 正解 |
|---|---|---|---|---|
| 差速 | 2（$v_y \equiv 0$） | 非完整 | $v_{L,R} = v_x \mp \omega_z b$ | 2 方程 2 未知，恰好定解 |
| 阿克曼 | 2（$v_y \equiv 0$） | 非完整 | $\delta = \arctan(\omega_z L/v)$，内外轮角不同 | 3 方程 2 未知（后轮差速 + 转向几何） |
| 麦轮 | 3 | 完整 | $q_i = \hat n_i \cdot \vec v_i = r\dot\phi_i\cos45^{\circ}$，$\beta_i = \pm 45^\circ$ | 4 方程 3 未知，最小二乘 |
| 四轮四转 | 3 | 完整 | $\alpha_i = \operatorname{atan2}(v_{iy}, v_{ix})$，$\dot\phi_i = \lVert\vec v_i\rVert/r$ | 8 方程 3 未知，最小二乘 |

页面上半部分是**输入 → 输出**：左边是当前输入（逆解为 twist，正解为编码器反馈），右边是算出来的结果（逆解为各轮舵角 / 轮速 / 关节角速度，正解为 $v_x$、$v_y$、$\omega_z$ 与位姿、残差），中间一行是该底盘的核心公式。**不做逐步推导**——逐步推导在下方每种底盘的讲解区里。

## 讲解区结构（每种底盘）

1. **坐标系与几何参数**（四种底盘共用，含叉乘的完整展开）
2. **从电机反馈定义变量**：$\phi_i$（滚动角，决定距离）与 $\alpha_i / \delta$（转向角，决定朝向）要分清
3. **核心刚体速度关系**：叉乘展开 → $v_{ix}, v_{iy}$
4. **正运动学**：观测矩阵 $A$、右端项 $b$、最小二乘 $\boldsymbol{\xi} = A^{+}\mathbf b$（工程建议 QR / SVD，不要显式求逆）
5. **Odom**：用编码器 position 增量（不是拿 velocity 积分）→ 位移最小二乘 → 旋到 odom 世界系 → 更新位姿；附精度提醒
6. **逆运动学**：各轮目标速度表 → 舵角 / 轮速 → 电机单位；舵角优化（$\alpha$ 与 $\alpha+\pi$ 等价支路）、速度限幅（统一缩放，不要逐轮截断）
7. **工程实现检查项** + 模型适用假设（纯滚动、无侧滑、忽略主销偏距）
8. 四轮四转另有：**8 个电机分两层**（4 个转向电机位置控制 + 4 个行走电机速度控制）、**A / B 链路**（cmd_vel → 8 电机、8 电机 → odom）、减速器补充

## 操作

- 顶部选底盘类型，下面选「逆解 / 正解」。
- 逆解：拖 $v_x / v_y / \omega_z$ 滑杆或点预设动作（直行 / 横移 / 自转 / 弧线…）；四轮四转可切三种转向支路策略。俯视图画出瞬心 ICR、各轮朝向与轮速矢量，右图是按当前 twist 积分 3 s 的理想轨迹。
- 正解：拖各轮反馈量，「用逆解结果填入」做一次逆解→正解闭环，「扰动一个轮」演示残差，「编码器量化」叠加量化误差，「开始积分」按 50 Hz 积分出 odom 轨迹。

## 页面顺序

- **01 控制条**（全宽）：当前底盘的输入滑杆 + 预设动作（四轮四转另有转向策略下拉）。
- **01 车身俯视图 + 01 预期/odom 轨迹图**：左右等宽并排。
- **02 输入 → 输出**（全宽）：两张实时表格 + 核心公式。
- **03 一、坐标系与几何参数**：四种底盘共用。
- **04 每种底盘的讲解**：只显示当前选中的那一种（正解 → Odom → 逆解 → 检查项）。
- **05 参数与接口**：参数表、话题表、代码位置。

## 公式渲染

页面里的公式都是 LaTeX，用 **[KaTeX](https://katex.org/) 0.16.11** 在本地渲染：`vendor/katex/` 自带 `katex.min.js`、`auto-render.min.js`、CSS 和 woff2 字体（604 KB，MIT 协议，见 `vendor/katex/LICENSE`）。**不联网、不需要 CDN**，`file://` 直接打开也是排版后的公式。

写法：正文里用 `$...$` 行内公式，独立公式用 `<div class="math-block">$$…$$</div>`，加载完由 `renderMathInElement()` 统一渲染；每次重算面板后对面板再渲染一次。源码里用 `String.raw` 写公式，省掉反斜杠转义。

## 文件

- `dist/kinematics.js`：纯函数引擎（4WIS4WID 的逆解、三种策略、最小二乘正解、量化、积分），兼容浏览器与 Node。
- `dist/models.js`：四种底盘的模型定义——布局 `layout()`、逆解 `inverse()`、正解 `forward()`、反馈量 `fbSpec()`、核心公式 `formula`，同样兼容 Node。
- `dist/app.js`：Canvas 渲染（俯视图 + 轨迹图）、输入 / 输出面板、交互。
- `dist/index.html` / `style.css`：页面结构与响应式布局。
- `tests/kinematics.test.cjs`：4WIS4WID 引擎的回归用例。
- `tests/models.test.cjs`：四种底盘——模型齐备性、特例数值、IK → FK 往返、闭式解 = 最小二乘解、残差与 Odom 积分。

运行测试（Node 18+）：

```sh
npm test          # 或 node --test chassis/tests/*.test.cjs
```

## 教学简化

- 几何按对称近似建模（L/W/r），实车 CAD 前后不对称未建模（URDF v2 中前轮 x = 0.16632、后轮 x = −0.23368）。
- 阿克曼的 base_link 取在后轴中心（车辆动力学习惯），所以前轮画在 $x = +L$ 处。
- 麦轮用理想 45° 辊子模型，未建模辊子打滑与接触几何。
- 未模拟舵角到位门控、加速度 ramp、指令超时停车等执行层细节（默认 `ChangeDirectly` 模式下实车也不启用 ramp）。
- 所有数值仅用于理解公式，不能作为实车标定或性能基准。
