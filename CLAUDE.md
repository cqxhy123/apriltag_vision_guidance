# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

AprilTag visual pose-estimation system for the BUAA water-surface VTOL (dual-nozzle) landing-guidance project. A C++20 Qt 6 GUI application (`apriltag_vision_guidance`) that detects an AprilTag array, estimates 6-DoF pose via IPPE, fuses multi-tag measurements through an EWMA temporal filter, and downlinks the result to an STM32 flight controller over serial. Windows/MSVC only.

Source comments, the README, and config files are written in Chinese.

## Build & Run

Requires Qt 6.8.2, OpenCV ≥ 4.5, and the AprilTag3 C library. Machine-specific dependency paths live **only** in `CMakeUserPresets.json` (git-ignored) under the `-local` presets; the shared `CMakePresets.json` holds no machine paths. Configure from a Visual Studio developer prompt (the packaging step reads `VCToolsRedistDir` env).

```bash
# Configure + build using the local (machine) presets; binary dir is build_qt
cmake --preset windows-x64-release-local
cmake --build --preset win-release-local

# ...or the manual form (also what CI/docs assume, output dir build_qt)
cmake -B build_qt -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=<...> -DAPRILTAG3_ROOT=<...>
cmake --build build_qt --config Release

# Run (post-build auto-copies config/ + calibration/ next to the exe)
build_qt/Release/apriltag_vision_guidance.exe          # Debug view (default)
build_qt/Release/apriltag_vision_guidance.exe --flight # Flight monitor directly
# ...or switch views in-app: Ctrl+1 / the system-bar "飞行模式" button.

# Build & run the core test suite
cmake --build build_qt --config Release --target agv_core_tests
ctest --test-dir build_qt -C Release -R agv_core_tests --output-on-failure

# Package installer / portable dir (needs Inno Setup 6)
scripts/package.bat
```

`build_qt/` and `core/build_core/` are git-ignored build outputs; do not edit files there. Tests are toggled off project-wide with `-DBUILD_TESTING=OFF`.

## Architecture

Code is split by dependency boundary into two directories that mirror each other in `include/` and `src/`:

- **`core/`** (`include/core`, `src/core`) — builds **`agv_core`**, a Qt-free static library (OpenCV + AprilTag3 only), added via `add_subdirectory(core)` in the top-level `CMakeLists.txt`. Its install rules only run when built standalone (`PROJECT_IS_TOP_LEVEL`). Core sources are *not* duplicated anywhere else.
- **GUI** (`include/gui`, `src/gui`) — the Qt-dependent app target `apriltag_vision_guidance` (built with `qt_add_executable`), linking `agv_core`; OpenCV/AprilTag3 reach it transitively.

`tests/` links `agv_core` and covers only core logic (no Qt, no external framework — tiny macros in `tests/test_framework.h`).

Key layers:
- **Core:** `config` (file parsing), `calibration` (读写标定 + 分辨率元数据 + K 缩放), `device_registry` (设备登记表 parse/save, Qt-free), `tag_detector` (AprilTag → IPPE → RPE), `fusion` + `fusion_pipeline` (joint-corner planar PnP with candidate selection + residual MAD, area-weighted fusion fallback, EWMA filter with adaptive α, velocity estimation, dropout prediction, cross-frame innovation gate + re-acquire admission), `pid_guidance` (per-axis 位置→目标姿态角 PID), `quaternion` (quat↔Euler↔matrix), `capture_thread` (threaded `cv::VideoCapture`; 可按目标分辨率打开；`read` 阻塞等新帧), `transmit_thread` (fixed-rate serial TX), `serial_link` (Win32 serial), `csv_logger`, `visualization` (OpenCV drawing), `vision_protocol`/`coordinate`/`guidance_session`/`command_freshness` (header-only).
- **GUI:** `main_window` (two pages in a `QStackedWidget`: Debug | Flight;
  the Debug page is a left rail `参数/串口` + tool pages + an
  always-visible bottom PIP strip (live camera + 3D); the Flight page is a
  rail `实时监控/数据显示` + stack — monitor = big 3D + camera PiP overlay,
  data = FlightView cards + serial panel), `detection_worker` (owns the
  per-frame detection loop), `flight_view` (status pill + channel cards,
  reused as the data-page left column), `monitor_page` (flight monitor host),
  `video_widget`, `pose_3d_widget` (OpenGL), `settings_widget`
  (调试 rail「参数」内嵌页 —— 唯一的参数入口，含**串口**配置：勾选「启用串口」（总开关的唯一入口）+ 端口（core 的 `list_serial_ports()`）+ 波特率；飞行 rail 不设参数入口，模态 `SettingsDialog` 已于 2026-09-20 删除),
  `calibration_wizard_widget`/`calibration_dialog` (仅模态：调试页**没有**常驻标定页，
  标定只在「开始/打开摄像头 → 设备选择器 → 新建设备…/重新标定…」链里发起；标定目标 = 登记设备 key;
  空格=捕获走向导级 `QShortcut`（仅对话框 active 时启用），参数框 `editingFinished` 回收内嵌 QLineEdit 焦点
  —— 否则可打印键被 QLineEdit 的 ShortcutOverride 拦下，快捷键永不触发),
  设备选择/管理 = `device_picker_dialog` + `device_store` (登记表 `calibration/devices.txt`;
  取代旧 `camera_selector_dialog`/`video_selector_dialog` 与 `config/calib_names.txt`),
  `serial_panel` (串口面板 — 调试「串口」页 & 飞行「数据显示」右侧; 仅跟随检测
  follow-detection live TX/RX; 连接成败三态着色 + 原因/自动重试提示；连接参数在「参数」页的串口组里选),
  `theme`. `charts_widget` was removed (no Qt6::Charts).

**Data flow:** camera → `CaptureThread`（独立线程）/ 视频文件 → `cv::VideoCapture`（直接读，不经 CaptureThread）→ `DetectionWorker` (QTimer-driven) → AprilTag detect → IPPE pose → `FusionPipeline` (fuse + EWMA) → CSV log + 制导 PID (`pid_guidance`) → `FixedRateTransmitter` (MSG_GUIDANCE_TARGET 指令帧) ；同一帧位姿另经 `PoseFeedback` → `sendPose` (MSG_POSE_FEEDBACK 量测帧)。两帧各由 `pid_enabled` / `pose_feedback_enabled` 独立开关，共用一次 `tryWriteFrame`。

**Threading model:** `DetectionWorker` is a `QObject` moved to a `QThread`; cross-thread signals carry `DetectionSnapshot`/`TagSnapshot`/`DetectionConfig`/`FilterConfig`/`DetectionStatus` (registered in `src/gui/main_qt.cpp`). `FixedRateTransmitter` runs its own `std::thread`; `CaptureThread` wraps `cv::VideoCapture` in its own thread. Serial-monitor
data flow: `FixedRateTransmitter::takeTraffic()` snapshots the last TX frame
(hex) and raw RX bytes; `DetectionWorker` polls it each frame and emits
`serialTraffic`, consumed by the debug `SerialPanel` (follow mode). `frameReady` 走**两道闸门**：a) 一次性在途标志（`frameInFlight_`）保证同一时刻最多一帧在 GUI 队列里，`MainWindow::onFrameReady` 回调 `frameAcknowledged()` 解除；b) 时间闸门 `kDisplayMinIntervalMs`（40ms ≈ 25fps）。发送前还把显示副本 `cv::resize` 到 ≤640 宽（`kDisplayMaxWidth`，INTER_AREA）—— 检测/融合/制导/CSV 仍吃全分辨率，只有预览是缩过的。两者都只影响显示帧，不积压队列、不拖慢检测。

**Coordinate frames** (`include/core/coordinate.h`): platform/wall, camera/OpenCV, and body FRD/STM32. `camera_to_body_frd()` permutes a camera vector `(X,Y,Z)=(right,down,forward)` to body `(forward,right,down)` via `(Z,X,Y)`. The camera is assumed forward-facing and upright.

**Communication** (`include/core/vision_protocol.h`): 两条 PC→STM32 下行帧；PC **没有模式概念** —— 每帧各有自己的开关、可同时下发，飞控按自己当前模式订阅。两帧共用一套约定：`sync(0xAA55)+msg_id+length`（`length` = 载荷字节数，帧长 = 4+length+2）、小端、CRC-16/CCITT-FALSE 覆盖 `msg_id..载荷末字节`；**flags 位序一致：bit0=可用 / bit1=含外推 / bit2=正在回中**。「可用」只有一层含义（本帧内容可信、消费方可以直接用），两帧的差别只在它对消费方意味着什么。
- `MSG_GUIDANCE_TARGET` (13 B, `msg_id=0x02`, key `pid_enabled`) — roll/pitch/yaw int16 ×100、flags、CRC-16/CCITT(off 2..10)。bit0「可用」＝**本帧指令权威，请跟随**（不是"视觉当前有效"）：视觉丢失回中期间指令仍权威（指令按速率归零），此时 可用=1 + 回中=1。**v5 没有失效保护打舵分支**：发 可用=0 会停止制导并把 R/P/Y 交回 SBUS。旧 v1 的 yaw 历史语义不明确，PC 固定写 0、飞控固定忽略；v2/v3 的 yaw 明确为**角速率**(°/s)。PC 出厂 roll/pitch 限幅 ±2°（UI 最大 ±10°）、yaw ±20°/s；飞控 ±30°/±45°/s 是硬钳位。
- 权限契约：PC 不发油门或模式。飞控 AUX1（SBUS 物理第5通道）低位 MANUAL；高位且指令新鲜 AUTO；高位但指令失效 FAILSAFE 回 SBUS。油门始终取 SBUS。视觉通常 20–30Hz，发送线程 50Hz 只发新帧，TTL 200ms，飞控控制环约 500–1000Hz（历史实测约700Hz）、PWM 50Hz、硬超时 500ms。
- `MSG_POSE_FEEDBACK` (30 B, `msg_id=0x03`, key `pose_feedback_enabled`) — 定点自稳定的位姿**量测**帧：板心在机体系位置 float32 ×3、`yaw_meas` 真航向(float32)、`timestamp_ms`、quality(confidence/tag_count/max_rpe_x10)、flags。bit0「可用」与上帧是**同一个概念**，这里指**量测新鲜、可喂估计器**；外推帧 可用=0 + 含外推=1，飞控必须丢弃。丢失后重发最后一帧、timestamp 不刷新（FC 据此区分「链路活着但视觉瞎了」与「链路断了」）。帧间隔不固定（跟随视觉帧率），FC 侧超时须宽松（200–500 ms）。
- `MSG_GUIDANCE_TARGET_V2` (21 B, `msg_id=0x04`, key `guidance_v2_enabled`, **v3 关闭时生效**) — 带 `seq/timestamp_ms/ttl_ms`，yaw 为角速率（PC PID 可输出，默认 Kp=0）。发送线程只发新提交、发送前扣除 200ms TTL 预算；飞控不以重复/倒序帧续命。V2 无跨 PC 重启会话保证，新部署使用 V3。
- `MSG_GUIDANCE_TARGET_V3` (29 B, `msg_id=0x05`, key `guidance_v3_enabled`, **默认发；优先级 v3>v2>v1**) — = `session_id`(u64) + v2 载荷(seq/timestamp/ttl/roll/pitch/yaw_rate/flags)。`session_id` 在**检测启动时**分配、**持久化严格递增**（`guidance_session.h::next_guidance_session` = `max(墙钟ms, 上值+1)`，写 exe 旁 `vision-session.ini`，`QLockFile` 防并发；溢出→0=失败关闭），**视频循环不变**。v5（`app_vision.c`）：**只接受更大 session**（`session<last` 或 `=0` 拒），**旧格式一旦建立会话即禁止降级**（`have_session_` 置位后 0x02/0x04 一律 `rejected_++`），**Stop/超时不清 session**；同 session 内按 v2 的 seq 规则。CSV 另列 `guidance_session`（v3 关闭时写 0）。`setUseV3/setUseV2` 选版，**开始检测时定版、运行中不变**（会话中禁止降级）。

`pid_guidance.h` 提供每通道 PID(积分抗饱和 + 输出限幅，无死区)；**D 项吃实测相对速度**(pitch 吃 vx=d(px)/dt、roll 吃 vy、yaw 无速度源故 Kd 无效)，因为 位置→姿态→横向加速度→位置 是双积分器、纯 P 必等幅振荡。配置在 `FilterConfig::pid`(`config/filter_config.txt`)，参数页可运行中热更。上行**不做解析**（原始字节只透传给串口面板显示）——协议里没有 PC 需要的上行消息。飞控侧接口契约见 `../飞控侧视觉融合接口说明.md`。

## Config & Theming

- `config/tag_config.txt` — 13 tags in 4 nested rings (outer 13.7 cm → center 1.3 cm). Format: `ID tag_size x y z roll pitch yaw`. Preview with `python scripts/visualize_layout.py`.
- `config/filter_config.txt` — EWMA/fusion params (`alpha_min/max`, `vel_alpha`, `ref_area`, `reset_n`, `warmup_n`, `max_rpe`, `roi_margin`, `roi_full_frame_interval`) + 两个独立的下行开关 (`pose_feedback_enabled` 定点量测帧 / `pid_enabled` 制导指令帧) + 制导 PID 键 (`pid_standoff_m/fade_deg_per_s/vel_limit_mps/min_tags`, 每通道 `pid_{roll,pitch,yaw}_{kp,ki,kd,limit_deg}`)。两者均可运行中热更。**`vel_alpha` 是速度估计的噪声/滞后旋钮**：速度是原始位置的差分，噪声 ≈ √2×位置噪声，调大则制导 D 项被噪声驱动，调小则滞后（同时让丢失外推更保守）。
- `calibration/devices.txt`（**运行期**生成，`calibration/*` 已 git-忽略）— 设备登记表，每行一台逻辑相机：`key + 备注 + 摄像头索引 + 工作分辨率`。标定文件按设备命名 `calibration/<key>.yml` 且记录采样分辨率（`image_width/image_height`）；摄像头↔标定↔分辨率的对应关系由本表统一承载。旧 `config/calib_names.txt`（友好名表）已删除。
- `config/flight_channels.txt` — which quantities the **flight view** shows (label/unit/decimals/hero/enabled). Keys are bound in `src/gui/flight_view.cpp`; editing the file needs no recompile.
- **只有 `config/` 被拷到 exe 旁**（`copy_runtime_data` in `cmake/WindowsDeploy.cmake`）。路径解析分两套相反规则（`platform_utils.h`）：**资源**（`config/…`）用 `resolvePath` = exe 目录优先、其次 CWD —— 权威在源目录（post-build 无条件覆盖 exe 旁那份，故别手编 exe 旁的 config）；**运行期数据**（`calibration/`、`output/csv`）用 `resolveRuntimePath` = **只认 exe 旁、不回退 CWD** —— 权威只在 exe 旁，目录不存在由调用方 `create_directories` 自建。运行期数据**绝不能**用 `resolvePath`：CWD 回退会让同一份数据分裂到 build_qt/ 与源目录（实测发生过：CSV 分裂且旧文件永不被 30 天清理扫到）。仓库里的 `calibration/` 只剩 `.gitkeep` 占位（安装规则也排除 `*.yml`/`devices.txt`/`images`）；**别把 calibration 加回 post-build 拷贝列表**：`cmake -E copy_directory` 无条件覆盖、且只增不删（源目录删掉的文件会永远留在运行目录，例如已废弃的 `config/calib_names.txt`）。

Theming is **dark-only** and flat (spec + rules live in `design-system/MASTER.md`):
`include/gui/theme.h` holds the color tokens (semantic colors are large-fill
only; buttons are neutral). QSS is `assets/style_dark.qss` (single resource in
`assets/apriltag_gui.qrc`), compiled into resources, so a QSS change requires a
**rebuild**. `MainWindow::themeChanged` is emitted so non-QSS coloring (3D
scene, GL clear colour) re-applies tokens. No light theme, no runtime theme toggle.
状态分级靠 `applyStatusTier(label, base, tier)` 把 objectName 改成 `base`+`tier`，
所以 QSS 必须**同时**定义 `#base`（tier 为空时用）与 `#baseOk/Warn/Error` ——
只定义带 tier 的那几个的话，正常运行时（tier 为空）该标签会静默退化成通用
`QLabel` 样式（`#sysMetric` 曾漏掉，LAT 数字与 FPS/CAM 样式不一致）。

## Windows deployment (cmake/WindowsDeploy.cmake)

Shared functions used by both the app and tests: `deploy_qt_runtime` (post-build windeployqt), `copy_runtime_data`, `install_windows_runtime` (install-time windeployqt + VC++ redist + OpenCV DLLs), `_agv_opencv_dll_dir` (resolves the `opencv_world*.dll` dir from the imported `opencv_world` target). Keep post-build and install deployment in sync by editing this module, not inline blocks.

## Gotchas

- `src/gui/main_qt.cpp` forces `Qt::AA_UseDesktopOpenGL` — Qt 6 defaults to ANGLE, which lacks the legacy `glBegin`/`glEnd` calls `Pose3DWidget` relies on.
- **检测循环的唤醒节奏是帧率瓶颈所在**（不是检测算法）：相机模式用 5 ms `QTimer`+`Qt::PreciseTimer` 轮询，`CaptureThread::read` 阻塞等新帧。每轮推进的帧数是**向上取整**：`实际周期 = ceil((interval + 单帧处理耗时 P) / 相机周期 T) × T` —— 所以判据不是「interval < T」，而是 **interval + P < T**，一旦超过 T 就变成每 2 帧才处理 1 帧（帧率直接减半），超 2T 减到三分之一（实测：30 fps 相机 + P≈17 ms + interval 20 ms = 37 ms > 33 ms → 掉到 15 fps，LAT 显示 70 ms）。故 interval 取 5 ms，把预算还给处理。读超时须**长于**相机周期（`read` 早到会空转跳过该轮）。`CoarseTimer` 走 WM_TIMER，被 Windows 15.6 ms 时钟粒度量化（33 ms → 约 47 ms），故必须 `PreciseTimer`。三个读数在系统栏：FPS/LAT（整周期）、LAT 里的「处理 n ms」（P，每秒结算，`DetectionStatus::procMs`）、CAM 的「采集 n fps」（相机实际出帧率）——三者对照即可定位是哪一段吃掉了预算。视频模式不受此约束，`interval` 直接决定回放速度。
- **界面卡顿（按钮/切页/菜单钝而画面正常）通常出在显示侧，不在采集侧**：GUI 线程每帧要做 QImage 拷贝 + 平滑缩放 + 与 QOpenGLWidget 合成，成本随**输入分辨率与帧率**线性涨；无线图传/USB 采集卡常见协商到 720p/1080p 或高帧率，原有的「检测多少帧就显示多少帧」会直接把 GUI 线程占满。故显示帧独立限流 + 预缩放（见 Data flow 的 `frameReady` 两道闸门）。诊断读数在系统栏：CAM = 源 · **实际分辨率** · **协商后端** · **实测采集帧率**（`CaptureThread::measured_fps`），LAT 吃紧时附 **UI n ms** = GUI 线程每帧刷新耗时（`guiCostEwmaMs_`）。FPS 明显低于「采集」= 瓶颈在检测/显示；两者接近而 UI 高 = 显示侧。
- `src/gui/platform_utils.cpp` (Qt, `QCoreApplication`) is the one "core-ish" file kept out of `agv_core`; it stays app-side.
- Serial I/O is Win32-only (`#ifdef _WIN32` in `include/core/serial_link.h`); non-Windows paths are stubs.
- **串口读必须配成「立即返回」**（`ReadIntervalTimeout=MAXDWORD` + 总超时 0，见 `serial_link.cpp::open`）：有限超时下端口空闲时 `ReadFile` 会一直等到总超时（旧配置 `1×128+10 ≈ 138ms`）才返回，而 `readIncoming()` 是**握着 `io_mtx_`** 调的 → ① 发送节拍被压到 ~7Hz（不是 20Hz）② 任何查串口状态的线程都随机停几十毫秒 —— 检测线程每帧的 `transmitter_->connectedPort()` 正是如此，实测「快照+emit」阶段 42–57ms → 检测帧率 30→15fps（`处理` 读数可证：检测本身只 2.2ms）。配套：`connectedPort()` 改读端口名缓存（`port_mtx_`），**实时路径与串口 I/O 的锁必须分开**（锁序固定 `io_mtx_ → port_mtx_`）；读端改为循环抽空驱动缓冲（每 tick 最多 16 次），避免非阻塞读后丢字节。
- **串口写必须给总超时**（`WriteTotalTimeoutConstant`，现 200ms）：0 = 无限等待，端口挂住时 `WriteFile` 永久阻塞 → `FixedRateTransmitter::stop()` 的 `join()` 不返回，而 stop 是从 GUI 用 BlockingQueued 调的 ⇒ **界面卡死/关不掉**。另两条硬化：`SerialLink::open()` 入口先 `close()`（旧句柄不关会泄漏且端口一直被占）、`receive()` 读失败时按 `GetLastError` 区分「设备没了」（`device_lost` → 立即判链路断开，否则没在发帧时拔线永远显示「已连接」）与「暂时没数据」。
- **串口开关只有一处**：参数页「串口 → 启用串口」（原先菜单里的「串口发送」快捷项已取消 —— 同一个开关两处呈现只会带来两套操作节奏）。它**不持久化**（每次启动回到关闭；串口下行安全相关，别让它开过一次就永久开），属参数页那套「点应用 → 下次开始检测生效」的规矩，运行中该组锁定 —— 因此**不存在「改了但还没生效」的中间态**，状态栏无需额外提示。运行中要**立刻停发帧**，用「启用 PID 下行」/「定点量测下行」（热更即时生效）。
- **串口「自动」= 按编号取第一个能打开的口**（`open_serial_auto`）：机器上有蓝牙虚拟口/板子调试口时会挑错，界面只显示"串口 COMx 已连接"。故端口可在「参数」页明确选择（+「刷新」重新枚举）；波特率同样在参数页选，两端必须一致（PC 默认 115200 8N1，对齐 v5 飞控三口；USB-RF 模块自身的串口速率也要设成同一个）。
- The OpenCV DLL dir is resolved automatically for install and for `ctest` PATH; for running the app exe directly from a shell you may need that dir on `PATH` (windeployqt does not copy OpenCV).
- windeployqt warns "Cannot find Visual Studio installation directory" when not run under vcvars; Qt DLLs are still deployed, but the VC++ redist copy step is skipped unless `VCToolsRedistDir` is set (run from a developer prompt).
- `scripts/package.bat` is **GBK(CP936)-encoded, not UTF-8** — the one exception in this repo. cmd.exe reads `.bat` byte-wise under the system ANSI codepage, so a UTF-8 Chinese file has its multi-byte sequences swallow the following ASCII char (`echo`→`cho`, URLs truncated, `:: ──` comment lines executed) and the script misbehaves; neither a UTF-8 BOM nor a leading `chcp 65001` fixes it. Editing this file with UTF-8 tooling reintroduces the bug — convert back with `iconv -f UTF-8 -t CP936` afterwards.
- `scripts/package.bat` must run from a VS developer prompt: the install-time VC++ redist copy is gated on `VCToolsRedistDir`, and the script re-runs `cmake -B` first because that variable is only read at configure time. The install rules also drop `opencv_world*d.dll` (the ~127MB debug build) and exclude `calibration/*.yml` + `devices.txt` + `images/` so a shipped package never carries the calibrating machine's intrinsics.
- 标定内参绑定采样分辨率：`DetectionWorker::start` 按登记分辨率设 `CaptureThread`；K 缩放的**基准是 yml 自己记录的 `image_width/image_height`**（旧格式无记录时用登记表兜底），实际采集/视频分辨率与基准不符才按比例缩放（`scale_camera_matrix`），并在系统栏 CAM 加「K已缩放」。`calibration/devices.txt` + `calibration/<key>.yml` 都是 exe 旁的运行期文件，重建不删、不入 git（post-build 已不拷 calibration，见 Config 节）。
- **融合速度是板系平动速度 m/s**（`FusedPose::vel_board_mps`）：由「相机在板系位置」p = −Rᵀt 的**负导数**按**累计真实时间**差分而来（`EwmaFilter::dt_accum`，只在有效帧清零）—— 固定在板系差分，故纯转动不产生虚假平动、跨丢失（重捕首帧）不尖峰。制导侧用当前姿态 R 转到相机系、再 `camera_to_body_frd()` 置换到机体 FRD（`detection_worker.cpp` 用 `dp.R`）。帧间隔由 `DetectionWorker::lastSrcMs_`（**源时间**：相机采集时刻 / 视频 `POS_MSEC`）逐帧测并**传入** `FusionPipeline::applyFilter`。视频回绕时 `resetTemporalState()` 复位滤波/PID/时序。
- **创新门 + 重捕准入（第一批 C；2026-10-04 修正）**：门改在 **板系**比较 `‖p_board − (p_board_prev − vel_board·Δt)‖` 对 `gate_slack_m + gate_k·‖vel_board‖·Δt`（`p_board = −Rᵀt`；板系固定，相机纯转动不动它，不再像相机系那样误触）。超限即判异常，不更新任何状态、按丢失走外推（`gated=1`）。**长丢失（`lost_count ≥ reset_n`）走独立 re-seed 分支**：直接以本帧重初始化滤波状态，**不再跨丢失比较** —— 否则 vel≈0 时阈值不随丢失时间扩张，会把重捕**永久锁死**（拒了就不更新，vel 仍 0）。准入计数 `reacquire_count` 存于滤波器、**所有输出（含外推帧）都继承** `reacquiring`；准入期内任何丢失/拒绝即重计（才是真"连续通过"）。`detection_worker` 见 `reacquiring` 即置 `guidanceTagOk=0` 走回中。配置键 `gate_enabled/gate_slack_m/gate_k/reacquire_n`。
- **联合角点 PnP（第二批；2026-10-04 修正）**：多标签时 `fuse_poses_joint`（`fusion.cpp`）把各标签角点经 **`inv_4x4(T_platform_in_tag)`**（tag→平台）汇总到平台系，`solvePnPGeneric(..., SOLVEPNP_IPPE)` 出 1~2 解 → 选解（重投影最小；两解差 ≤ `joint_solve_eps_px` 且有上帧则取与上帧 R 最近）→ **旋转门逐候选检查**（选定解夹角 > `r_jump_max_deg` 时，只在几何可比（误差≤eps）的候选里另选**夹角也合格**者；都不合格 → `FusedPose::quality_reject=true`）→ 按各标签 RMS 残差做 **`med + 3·1.4826·MAD`** 剔离群并重解（≤2 轮）。⚠ **质量拒绝(`quality_reject`)不得回退**：`detection_worker` 只在 `!valid && !quality_reject`（单标签 / 求解失败）时回退 `fuse_poses`；质量拒绝按丢失处理——否则异常量测会经旧路径重新进管线。⚠ **`T_platform_in_tag` 是平台→tag，取 tag 角点要用其逆**；⚠ 3~4 个标签时残差 MAD 分辨不出单个离群（拟合被带偏），≥5 才稳（见 `tests/test_joint_pnp.cpp`）。
- 制导帧 `flags` bit0「可用」的语义是「本帧指令权威，请跟随」，不是「视觉当前有效」：视觉丢失回中期间仍发 可用=1 + 回中=1(bit2)。**v5 没有失效保护分支**（`Control_ForceSafe` 属已不存在的 V5.2），发 可用=0 只是把控制交回 SBUS、走正常姿态外环回中，不会把舵机打回中位。
