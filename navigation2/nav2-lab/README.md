# Nav2 Lab

Navigation2 算法的中文交互教学实验室。统一入口在仓库根目录的 `index.html`，左侧导航分版块：总览、底盘运动学、感知、全局路径、局部控制与速度后处理。

仓库：<https://github.com/congleetea/nav2-lab>

## 目录结构

```text
nav2-lab/                       # 本地仓库根目录
├── index.html                  # 统一入口：版块导航 + 总览数据流（hash 路由 #/chassis 等）
├── style.css / app.js          # 入口页样式与版块切换逻辑
├── package.json                # 统一测试与启动入口，无 npm 依赖
├── vendor/katex/               # 本地 KaTeX 0.16.11（公式渲染，离线可用，MIT）
├── chassis/                    # 底盘运动学实验室（正解 / 逆解）
│   ├── dist/                   # 手写 HTML / CSS / JS，可直接打开，不是可删除的构建缓存
│   ├── tests/                  # Node 内置测试
│   └── README.md
├── perception/                 # 感知与 Costmap（更新流水线 / 线程 / Layer / Filter）
│   ├── dist/
│   ├── tests/
│   └── README.md
├── planner/                    # 全局规划教学实验室
│   ├── dist/
│   ├── tests/
│   └── README.md
├── controller/                 # 局部控制教学实验室（DWB / MPPI / MPC / RPP / Graceful / Shim）
│   ├── dist/
│   ├── tests/
│   └── README.md
└── postprocess/                # 速度后处理 pipeline（Smoother / Monitor / 底盘）
    ├── dist/
    ├── tests/
    └── README.md
```

## 打开方式

纯静态页面：不需要服务器、不需要构建、不需要 `npm install`，也不连接 ROS。直接双击仓库根目录的 `index.html` 打开即可——`file://` 下各版块（含用 iframe 嵌入的实验室）都能正常工作，因为所有脚本都是普通 `<script>`，没有 ES module、`fetch` 或跨文档访问。

如果想让同网段的其它设备访问，再起一个静态服务器：

```sh
git clone git@github.com:congleetea/nav2-lab.git nav2-lab
cd nav2-lab
python3 -m http.server 8765      # 或 npm start，两者等价
```

然后访问 <http://localhost:8765>。单独某个实验室也可以直接打开它自己的 `dist/index.html`。

## 测试

需要 Node.js 18 或以上版本，建议 Node.js 22。

```sh
npm test
# 或
node --test */tests/*.test.cjs
```

## 版块

### 底盘运动学（chassis/）

四种底盘的**正解 / 逆解 / Odom** 对照：差速（2 自由度）、阿克曼（前轮转向）、麦克纳姆轮（全向）、四轮四转 4WIS4WID（每轮一个行走电机 + 一个转向电机，共 8 个电机）。

- 统一从刚体叉乘公式 $\vec v_i = \vec v_O + \vec\omega \times \vec r_i$ 起手：先理解整车怎么动，再算每个轮子所在位置的运动，最后才算电机和舵机。四种底盘的区别只在"每个轮子能提供几条约束"：差速 2 条、阿克曼 3 条、麦轮 4 条、四轮四转 8 条。
- 上半部分是**输入 → 输出**（不做逐步推导）：逆解给 twist 看各轮舵角 / 轮速 / 关节角速度，正解给编码器反馈看解出的 $(v_x, v_y, \omega_z)$、位姿与残差。
- 下半部分是每种底盘的完整讲解：坐标系列 → 反馈变量 → 叉乘 → 舵角投影 → 正运动学最小二乘 → Odom（编码器 position 增量积分）→ 逆运动学 → 工程检查项与模型假设。
- 参数与话题表对应 `chassis_node_params.yaml` 与 `chassis_base.cpp` 的实际数值。

详细说明见 [底盘运动学 README](chassis/README.md)。

### 感知（perception/）

用可播放、单步、拖动的栅格快照展示 Costmap 更新：观测缓存 → updateBounds → 重置窗口 → 顺序合层 → primary / combined → filters → 发布。线程泳道图区分宿主 executor、专用观测 executor、TF listener、地图更新线程与规划 / 控制消费者。

覆盖本地注册的 Static、Obstacle、Voxel、Range Sensor、Denoise、Inflation 六个 Layer，以及 Keepout、Speed、Binary 三个 Filter。每个插件都有分步图解、交互参数、输入输出、线程交接、参数表、源码与教学简化说明。详细说明见 [感知 README](perception/README.md)。

### 全局路径（planner/）

包含 NavFn Dijkstra / A*、Theta*、Smac 2D、Hybrid-A*、State Lattice 六种教学模式：设置起终点、位姿朝向，编辑障碍，切换地图代价权重；可播放、暂停、单步或拖动时间线。详细说明见 [全局规划 README](planner/README.md)。

## 扩展约定

每个实验室是一个顶层短名目录（现有 `chassis/`、`planner/`），拥有独立页面、测试和说明文档。新增版块时：

1. 新建目录与 `dist/` 页面（纯静态，本地计算）；
2. 在根目录 `index.html` 增加一个 `.panel`（含 iframe 的用 `data-src` 懒加载）；
3. 在根目录 `app.js` 的 `SECTIONS` 中加入导航项，`status` 用 `ready` / `planned`；
4. 把新测试纳入根目录测试命令（`*/tests/*.test.cjs` 会自动包含）。

局部控制已接入五种本地控制器、MPC 教学实现及全部 DWB critics 图解；速度后处理按 smoother → monitor → 底盘的完整链路讲解。

### 传感器（sensors/）

位于底盘运动学之后，介绍 2D / 3D 激光、IMU、编码器、超声、防撞条和 RGBD 的原理及常见问题。首篇使用教程依据工作区 pointcloud_preprocessor 源码，包含处理流程、自体遮挡示意、默认配置、生命周期、调试点云和性能诊断。可直接打开 `index.html#/sensors`，或独立打开 `sensors/dist/index.html`。
