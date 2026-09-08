# AprilTag 视觉位姿检测 v2.0 (apriltag_vision_guidance)

北航水面飞行器项目 — 并列双喷管 VTOL 制导

## 概述

基于 AprilTag 标签阵列的视觉位姿估计系统，用于水面飞行器的自主着陆引导。支持多标签融合定位、EWMA 时序滤波、ROI 加速检测、CSV 记录，以及视觉制导 PID 把平台位置偏差映射为**目标姿态角**下行（MSG_GUIDANCE_TARGET）。

## 界面

顶部系统栏常驻（LIVE/IDLE · FPS · CAM · 延迟 · TX · 串口三态 · 开始/停止 · 模式切换）。两种视图可切换（系统栏按钮或 `Ctrl+1`；按钮文字显示**当前模式**；命令行加 `--flight` 直接进入飞行视图）：

- **调试视图**：左侧栏 `标定 / 参数 / 串口` 三页（内嵌页），主区显示当前工具页，底部常驻**实拍 + 3D** 双小窗。适合标定、调参与视频回放。
- **飞行视图**：左侧栏 `实时监控 / 数据显示`。
  - 实时监控：大 3D 姿态 + 右下实拍画中画。
  - 数据显示：左通道卡片（状态徽标 + 数值，显示项由 `config/flight_channels.txt` 决定，改配置无需重编译）+ 右串口收发；底部「参数」弹窗。

串口反馈：系统栏与串口面板状态行三态着色（绿=已连接 / 黄=自动重连 / 红=失败原因），失败自动重试。串口面板为**跟随检测**（实时 TX/RX，无独立终端）。

## 系统要求

| 依赖 | 版本 | 用途 |
|------|------|------|
| Qt 6 | ≥ 6.5 | GUI（Widgets + OpenGLWidgets） |
| OpenCV | ≥ 4.5 | 图像处理、相机标定、EPnP 位姿估计 |
| AprilTag 3 | ≥ 3.4 | AprilTag 检测 |
| CMake | ≥ 3.21 | 构建系统 |
| C++ 编译器 | MSVC 2022 (Windows) | C++20 |

## 构建与运行

依赖安装（Qt / OpenCV / AprilTag3）方法与 v1 相同。本机各依赖的具体路径保存在 **`CMakeUserPresets.json`（已 git 忽略）** 的 `-local` preset 中；换机器时只需编辑该文件，无需改共享的 `CMakePresets.json`。

```bash
# 配置（用本地路径 preset；如需指定二进制目录加 -B build_qt）
cmake --preset windows-x64-release-local
cmake --build --preset win-release-local

# 或按 README 旧式写法手工传参
cmake -B build_qt -DCMAKE_BUILD_TYPE=Release ^
    -DCMAKE_PREFIX_PATH=<qt-root>/msvc2022_64 ^
    -DOpenCV_DIR=<opencv-root>/build/x64/vc16/lib ^
    -DAPRILTAG3_ROOT=<apriltag3-install-prefix>
cmake --build build_qt --config Release
```

运行（post-build 已自动把 Qt DLL、config/ 与 calibration/ 部署/复制到 exe 旁）：

```bash
build_qt/Release/apriltag_vision_guidance.exe
```

### 测试

核心算法有一组零依赖的 CTest 用例（帧协议、配置解析、融合/滤波）：

```bash
cmake --build build_qt --config Release --target agv_core_tests
ctest --test-dir build_qt -C Release -R agv_core_tests --output-on-failure
```

`-DBUILD_TESTING=OFF` 可关闭测试目标。

## 项目结构

```
apriltag_vision_guidance/
├── CMakeLists.txt            # GUI 应用 + 测试入口（顶层）
├── core/CMakeLists.txt       # agv_core 静态库（零 Qt 依赖）
├── include/
│   ├── core/                 # 核心库头文件
│   └── gui/                  # Qt 界面头文件
├── src/
│   ├── core/                 # 核心算法源（由 agv_core 编译）
│   └── gui/                  # Qt 界面源（含 Qt 相关的 platform_utils）
├── cmake/                    # FindAprilTag3.cmake、WindowsDeploy.cmake
├── tests/                    # 核心算法 CTest 用例（链接 agv_core）
├── config/                   # 标签布局 + 滤波参数
├── calibration/              # 相机标定文件
├── assets/                   # QSS 主题样式 + qrc
├── docs/                     # 坐标系与图像处理管线说明 (coordinate_and_pipeline.md)
├── scripts/                  # 打包 / 可视化脚本
└── packaged/                 # Inno Setup 安装包脚本
```

核心/GUI 边界：`core/` 编译的 `agv_core` 只依赖 OpenCV + AprilTag3，可由顶层 `add_subdirectory(core)` 集成或单独构建；GUI 层 `src/gui` + `include/gui` 全部依赖 Qt。

## 核心流程

```
摄像头 → CaptureThread → AprilTag 检测 → EPnP 位姿估计
    → 多标签融合 → EWMA 滤波 → 制导 PID(目标姿态角) → MSG_GUIDANCE_TARGET 串口下行 / CSV 记录
```

## 配置

### 标签阵列 `config/tag_config.txt`

13 个标签分为 4 层嵌套：
- 外环 (13.7cm) — 远距离捕获
- 中环 (7.8cm) — 中距离过渡
- 内环 (1.8cm) — 近距离跟踪
- 中心 (1.3cm) — 精确定位

### 滤波参数 `config/filter_config.txt`

| 参数 | 默认值 | 说明 |
|------|--------|------|
| alpha_min | 0.30 | EWMA 最小平滑系数 |
| alpha_max | 0.70 | EWMA 最大平滑系数 |
| ref_area | 5000 | 置信度参考面积 |
| max_rpe | 3.0 | 重投影误差阈值 (px) |

## 通信协议

PC → 飞控：**MSG_GUIDANCE_TARGET** 目标姿态角帧，13 字节定长，
`0xAA55` 同步 + `msg_id=0x02` + CRC-16/CCITT（详见 `include/core/vision_protocol.h`）。
视觉制导 PID（`pid_guidance.*`）把平台相对位置（竖直标签板）映射为目标姿态角下行：
俯仰 ← `px−D`(保持距离 D)、横滚 ← `py`(横向对中)、偏航默认 Kp=0 停用。位置量不再下发。

| 字段 | 字节 | 说明 |
|------|------|------|
| sync / msg_id / length | 0-3 | 0xAA55 / 0x02 / 7 |
| roll/pitch/yaw | 4-9 | 目标姿态角 int16 ×100 (°) |
| flags | 10 | bit0=valid bit1=predicted |
| crc16 | 11-12 | CRC-16/CCITT (偏移 2..10) |

标签丢失时保持上次目标角、仅清 valid 位；总开关 `pid_enabled=0`（config/filter_config.txt）
时不发目标角帧。旧 41B `MSG_VISION` 位置帧结构与打包函数保留作 legacy（协议测试沿用）。

飞控 → PC（预留）：`I:ax,ay,az,gx,gy,gz\r\n` IMU 上行，当前解析到 `last_imu`，GUI 尚未消费。

## 打包

```bash
scripts/package.bat
```

生成 Inno Setup 安装包（需安装 Inno Setup 6）。

## 许可证

北航水面飞行器项目 — 内部使用
