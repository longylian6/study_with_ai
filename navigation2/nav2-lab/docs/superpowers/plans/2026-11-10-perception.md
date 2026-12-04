# 感知实验室实施计划

**Goal:** 在 NAV LAB 的底盘运动学后加入完整的 Costmap 流程、线程与插件交互教学。

**Architecture:** 独立静态实验室 perception/dist；engine.js 处理可测试的栅格与滤镜计算，lessons.js 保存源码核对过的教学内容，app.js 负责交互和 SVG。根路由只增加 perception 并顺延编号。

**Tech Stack:** HTML、CSS、普通 JavaScript、SVG、Node 内置测试、Python Playwright 浏览器验证。

- [x] 新建 perception/tests/engine.test.cjs，以真实输入断言 raytrace 清除、marking 覆盖、未知值合并、膨胀单调、连通域、体素阈值、Speed/Binary 边界、primary/combined 隔离。运行 `node --test perception/tests/engine.test.cjs`，确认因模块不存在而失败。
- [x] 实现 perception/dist/engine.js 并通过上述测试。每个快照深拷贝，滤镜不污染输入，清除和 marking 分两遍执行。
- [x] 编写 perception/dist/lessons.js，覆盖六个 layer 与三个 filter，包含步骤、输入输出、线程、参数、源码与简化边界。
- [x] 新建 perception/dist/index.html、style.css、app.js，连接四种视角、插件切换、SVG 栅格、参数调整、时间轴与泳道图。所有资源使用相对路径并避免 fetch / ES module。
- [x] 修改根 app.js、index.html 和 README.md，插入 02 感知及新的数据流；新增 perception/README.md，说明演示范围与验证命令。
- [x] 运行 `npm test`；以浏览器检查根路由、全部插件、播放、重置、参数、窄屏与 file://。执行代码审查并修复有效发现，保留用户已有改动。

验证结果：全仓 108 项 Node 测试通过；file:// 浏览器完成根路由与键盘入口、9 个插件、播放 / 单步 / 拖动、参数与滤镜输出检查；390 / 768 / 1024 px 的四个视角均无页面级横向溢出，无脚本错误。独立审查发现的阶段线程标注和 Keepout 取整问题已修复并复核。
