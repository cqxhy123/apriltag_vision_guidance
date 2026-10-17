# 项目维护说明

## 构建与分层

Windows x64 / C++20 / Qt 6.8.2 Widgets、OpenGLWidgets / OpenCV ≥ 4.5 / AprilTag3 ≥ 3.4 / CMake ≥ 3.21。GUI 目标 `apriltag_vision_guidance`，核心静态库 `agv_core`。命令见 [构建与打包](docs/build_and_distribution.md)。本机路径只放在忽略的 `CMakeUserPresets.json`。

`include/core/`、`src/core/` 为 Qt 无关的检测、融合、滤波、制导、采集、串口和 CSV；`include/gui/`、`src/gui/` 为 Qt 界面、检测 worker、设备选择和标定。核心源码不在 GUI 构建中重复编译。

`DetectionWorker` 在独立 QThread；相机采集、串口发送、CSV 写入各有独立线程。显示帧与状态分别限制在途数量；预览间隔至少 25 ms，副本宽度不超过 640，原始检测分辨率不变。

`tests/` 只链接核心库。临时 Qt 验证放在忽略的目录，QSettings 与会话路径必须显式隔离，不能写真实用户参数。

## 界面与生命周期

调试模式为参数、串口页加视频/三维小窗；飞行模式只有 MonitorPage 实时监控。FlightView 和 `config/flight_channels.txt` 属历史实现，当前可执行程序不使用。

设备登记和标定通过设备选择器进入模态 CalibrationDialog。空格在预览区或捕获按钮聚焦时捕获，不覆盖其他控件操作；同一帧只采一次。采样后锁定标定参数，重新采集后解锁。

启动、检测、停止确认期间禁止重复启动或打开来源。停止由 worker 发 Idle 确认后解除忙状态；旧帧和旧状态不能恢复已停止界面。标定计算失败需恢复可重试状态。

## 参数与提示

- 参数唯一入口 SettingsWidget。应用前提交数值编辑，规范化范围，再更新 worker 并同步保存。
- 参数使用 `QSettings("BUAA", "AprilTagTest")`，Windows 存于当前用户注册表。未应用的输入不保存；飞控下行启动默认关闭。
- 制导参数与 vel_alpha 可热更新；其他视觉参数、检测设置和串口连接设置运行时锁定。
- 相同 PID 参数重复应用不能复位积分；实际修改时清积分并保留受新限幅约束的输出。
- 横滚/俯仰共用单轴限幅 0.5～30°，默认 2°；偏航为目标角速度，限幅 1～45°/s，默认 20°/s，Ki/Kd 固定零。
- 悬停文案唯一来源 `include/gui/tooltip_text.h`。标签与输入框使用相同键，动态值通过格式函数加入，停止/重启清除旧统计。

## 通信与数据

串口固定 115200 8N1，只发送类型 0x07、80 字节的完整视觉数据报文：真实位置/姿态、速度估计、制导目标、时间和质量状态。关闭制导仍发送测量，分量有效位独立；核心不提供格式选择。PC 不发送油门或模式。见[测量说明](docs/visual_measurements.md)与[串口协议](docs/serial_protocol.md)。

发送线程 50 Hz 轮询，只发新提交；载荷和提交时刻一起快照，获得 I/O 锁后扣除 TTL，默认预算 200 ms。关闭制导撤销旧目标并发不可用通知；停止和重新启动不能重发旧指令。串口写有总超时，接收非阻塞；状态快照锁与 I/O 锁分开。GUI 原始 RX 不解析飞控状态或应答。线上仅有必要有效位，详细状态、收帧时刻和质量诊断写CSV；wire flags是packet_status的子集。

重置标记由发送器保留到图像报文成功写入，快照覆盖、写失败与状态通知不能消费标记。源时间异常时清除样本时间有效位并重建速度差分基准。

资源用 resolvePath（exe 优先、CWD 后备）。标定和日志用 resolveRuntimePath（只在 exe 旁）；不要把标定加入 post-build 拷贝。制导会话位于 Qt AppLocalDataLocation，文件锁保护递增并同步保存。见[保存位置](docs/data_and_logs.md)。

## 发布与主题

打包从 Visual Studio 开发者命令提示符运行，使 VCToolsRedistDir 生效。`scripts/package.bat` 使用 GBK（CP936），修改时保留编码，其他文本使用 UTF-8。版本同步顶层与核心 CMakeLists、打包脚本和 packaged/setup.iss。

发布不携带本机标定、设备登记、试验日志或 backup。单一暗色主题，颜色 token 在 `include/gui/theme.h`，`assets/style_dark.qss` 编入资源，修改后重建。见[界面规范](design-system/MASTER.md)。
