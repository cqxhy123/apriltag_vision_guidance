<div align="center">

# 🛩️ AprilTag 视觉制导

**BUAA 水面飞行器 · 自主降落引导** — `apriltag_vision_guidance`

> AprilTag 阵列 → 6DoF 位姿估计 → 多标签融合 · 时序滤波 → 视觉制导 PID → 目标姿态角下行飞控

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=fff&style=flat-square)
![Qt 6.8](https://img.shields.io/badge/Qt-6.8-41CD52?logo=qt&logoColor=fff&style=flat-square)
![OpenCV](https://img.shields.io/badge/OpenCV-%E2%89%A54.5-5C3EE8?logo=opencv&logoColor=fff&style=flat-square)
![AprilTag3](https://img.shields.io/badge/AprilTag3-3.4-1B72E8?style=flat-square)
![MSVC](https://img.shields.io/badge/MSVC-2022-A371F7?logo=visualstudio&logoColor=fff&style=flat-square)
![Windows](https://img.shields.io/badge/Windows-11-0078D4?logo=windows&logoColor=fff&style=flat-square)
![License](https://img.shields.io/badge/License-BUAA%20Internal-8A2BE2?style=flat-square)

</div>

---

## ✨ 特性

- **多尺度标签阵列** — 4 层嵌套 13 个 tag36h11 标签（13.7cm 外环 → 1.3cm 中心），远捕获、近精确定位。
- **6DoF 位姿估计** — AprilTag3 检测 + `cv::solvePnP`（EPnP）+ 重投影误差（RPE）剔除异常标签。
- **鲁棒融合与滤波** — 面积加权多标签融合、MAD 离群剔除、EWMA 自适应平滑（置信度驱动 α）、连续丢帧外推与暖启动复位。
- **ROI 加速检测** — 上一帧目标邻域优先检测，周期性全图扫描防平台丢失。
- **视觉制导 PID** — 平台相对竖直标签板的偏移映射为目标姿态角（俯仰保持距离 / 横滚对中 / 偏航预留），
  D 项吃融合出的相对速度为双积分器提供阻尼，支持积分抗饱和与运行中参数热更。
- **精简下行协议** — 两帧各自独立开关：13B `MSG_GUIDANCE_TARGET`（目标姿态角 ×100 + 有效/预测标志 + CRC-16/CCITT）
  与 30B `MSG_POSE_FEEDBACK`（板心在机体系位置 + 真航向 + 时间戳 + 质量，定点自稳的**量测**帧）。
- **双模式 GUI** — 调试 / 飞行两视图，OpenGL 3D 姿态实时显示、实拍画中画、串口收发面板。
- **状态可视化** — 系统栏 + 面板三态串口反馈（连接 / 自动重试 / 失败原因），失败自动重连。
- **数据记录** — CSV 日志导出每帧融合位姿，便于离线回归分析。

## 📑 目录

- [快速开始](#快速开始)
- [界面](#界面)
- [系统流程](#系统流程)
- [项目结构](#项目结构)
- [配置](#配置)
- [通信协议](#通信协议)
- [文档与算法说明](#文档与算法说明)
- [测试与打包](#测试与打包)

---

## 🚀 快速开始

### 系统要求

| 依赖 | 版本 | 用途 |
|------|------|------|
| Windows | 11 (x64) | 开发/运行平台，MSVC 工具链 |
| Qt | 6.8.2（Widgets + OpenGLWidgets） | GUI |
| OpenCV | ≥ 4.5 | 图像处理、相机标定、EPnP 位姿估计 |
| AprilTag 3 | ≥ 3.4 | AprilTag 检测 |
| CMake | ≥ 3.21 | 构建系统 |
| 编译器 | MSVC 2022 | C++20 |

### 构建

机器相关的依赖路径只放在 **`CMakeUserPresets.json`（已 git 忽略）** 的 `-local` preset 中；换机器只需编辑该文件，无需改动共享的 `CMakePresets.json`。请在 **Visual Studio Developer Prompt** 中执行：

```bash
# 配置 + 构建（用本机路径 preset）
cmake --preset windows-x64-release-local
cmake --build --preset win-release-local

# 或显式传依赖路径
cmake -B build_qt -DCMAKE_BUILD_TYPE=Release ^
    -DCMAKE_PREFIX_PATH=<qt-root>/msvc2022_64 ^
    -DOpenCV_DIR=<opencv-root>/build/x64/vc16/lib ^
    -DAPRILTAG3_ROOT=<apriltag3-install-prefix>
cmake --build build_qt --config Release
```

### 运行

构建完成后 `config/` 与 `calibration/` 会自动复制到 exe 旁（见 `cmake/WindowsDeploy.cmake`）：

```bash
build_qt/Release/apriltag_vision_guidance.exe        # 默认进入调试视图
build_qt/Release/apriltag_vision_guidance.exe --flight  # 直接进入飞行监控
```

---

## 🖥️ 界面

顶部系统栏常驻：`LIVE/IDLE · FPS · CAM · 延迟 · TX · 串口状态 · 开始/停止 · 模式切换`。

| 视图 | 内容 |
|------|------|
| **调试视图** | 左侧栏 `参数 / 串口` 两页；底部常驻 实拍 + 3D 双小窗。适合调参与视频回放（标定在「开始 / 打开摄像头」的设备选择器里发起：新建设备…/重新标定…）。 |
| **飞行视图** | 左侧栏 `实时监控 / 数据显示`。监控 = 大 3D 姿态 + 实拍画中画；数据 = 通道卡片 + 串口收发。飞行视图无参数入口（只读监视）：改参数回调试模式 rail「参数」页。 |

> 💡 系统栏按钮 / `Ctrl+1` 切换视图；按钮文字显示当前模式。

串口反馈为三态着色（🟢 已连接 / 🟡 自动重连 / 🔴 失败原因），失败自动重试；串口面板为**跟随检测**实时 TX/RX。

---

## 🔄 系统流程

```
摄像头 / 视频文件 ─▶ 采集（相机走 CaptureThread 独立线程；视频直接 cv::VideoCapture）
        ─▶ AprilTag 检测 ─▶ EPnP 位姿估计 ─▶ 多标签融合 ─▶ EWMA 滤波
        ─▶ 制导 PID(目标姿态角) ─▶ 串口下行 / CSV 记录
                                └────▶ GUI（3D 姿态 + 实拍 + 数据页）
```

## 📁 项目结构

```
apriltag_vision_guidance/
├── CMakeLists.txt            # GUI 应用 + 测试入口（顶层）
├── core/                     # agv_core 静态库：核心算法（零 Qt，仅 OpenCV + AprilTag3）
│   ├── CMakeLists.txt
│   └── cmake/FindAprilTag3.cmake
├── include/core|gui          # 核心库 / Qt 界面头文件
├── src/core|gui              # 对应实现源
├── cmake/                    # FindAprilTag3.cmake、WindowsDeploy.cmake
├── tests/                    # 核心算法 CTest 用例（链接 agv_core）
├── config/                   # 标签布局 + 滤波/PID 参数 + 通道显示配置
├── calibration/              # 相机标定（机器相关，不入库）
├── assets/                   # 暗色主题 QSS + 资源
├── design-system/            # 主题规范 (MASTER.md)
├── docs/                     # 坐标系与图像算法说明
├── scripts/                  # 打包 / 布局可视化脚本
└── packaged/                 # Inno Setup 打包脚本
```

## ⚙️ 配置

| 文件 | 内容 |
|------|------|
| `config/tag_config.txt` | 13 标签 4 层嵌套布局（ID / 尺寸 / 位置 / 姿态），`python scripts/visualize_layout.py` 可预览 |
| `config/filter_config.txt` | 融合/EWMA 参数 + 制导 PID 参数 + 两个独立下行开关（`pid_enabled` 制导指令帧 / `pose_feedback_enabled` 定点量测帧），可运行中热更 |
| `calibration/devices.txt` | **设备登记表**（运行期生成，`calibration/*` 不入 git）：每台逻辑相机 key+备注+摄像头索引+工作分辨率 |
| `config/flight_channels.txt` | 飞行数据页显示的通道（label / 单位 / 精度），改配置无需重编译 |

> 参数页改动须点「**应用**」生效；未应用直接开始检测会回退到上次应用的值。运行中仅 PID 参数可热更。

**标定流程**：`文件 → 打开摄像头/视频` 弹出设备选择器。首次使用点「新建设备…」：给在线摄像头起名、选工作分辨率并立即棋盘标定（`calibration/<key>.yml`，记录采样分辨率）；旧标定文件可「导入已有标定文件…」绑定索引与分辨率后使用，或对某设备「重新标定…」。检测按登记分辨率采集；K 缩放以标定文件记录的采样分辨率为基准（旧格式无记录时用登记表兜底），实际分辨率不匹配时自动缩放内参。

## 📡 通信协议

下行有两帧，**两个 `msg_id` 各自独立，飞控按自己当前模式订阅**。上位机没有
「模式」概念 —— 两个开关（`pid_enabled` / `pose_feedback_enabled`）各管各的帧，
可同时开。

| 帧 | msg_id | 长度 | 用途 | `flags.valid=1` 的含义 |
|---|---|---|---|---|
| `MSG_GUIDANCE_TARGET` | 0x02 | 13B | **制导移动**：PC 闭位置环，下发姿态**指令** | 「本帧指令权威，请跟随」 |
| `MSG_POSE_FEEDBACK` | 0x03 | 30B | **定点自稳**：PC 只当传感器，下发位姿**量测** | 「本帧量测新鲜可信」 |

> ⚠ 同一个 `valid` 位在两帧里语义**相反**，处理逻辑不可复用。

**`MSG_GUIDANCE_TARGET`（13B 定长）**

```
0xAA55 sync · msg_id=0x02 · roll/pitch/yaw(int16 ×100 °) · flags · CRC-16/CCITT(偏移 2..10)
```

| 字段 | 字节 | 说明 |
|------|------|------|
| sync / msg_id / length | 0–3 | `0xAA55` / `0x02` / 7 |
| roll/pitch/yaw | 4–9 | 目标姿态角 int16 ×100 (°) |
| flags | 10 | bit0=valid · bit1=predicted · bit2=fading |
| crc16 | 11–12 | CRC-16/CCITT（偏移 2..10） |

- 视觉 PID 把平台相对**竖直标签板**位置映射为目标姿态角：俯仰 ← `px−D`（保持距离 D）、横滚 ← `py`（对中）、偏航 ← 机体相对板真航向（默认 Kp=0 停用）。
- 视觉丢失：目标角按 `pid_fade_deg_per_s` **回中**并继续下发，此时 `valid=1` +
  `fading=1`。`valid` 的语义是「本帧指令权威」而非「视觉当前有效」—— 发 `valid=0`
  会让飞控走失效保护把舵机直接打回中位，反而产生阶跃。
- `pid_enabled=0` 或串口发送未开时不发帧。

**`MSG_POSE_FEEDBACK`（30B 定长）**

```
0xAA55 sync · msg_id=0x03 · timestamp_ms · px/py/pz(float32 m) · yaw_deg(float32 °)
  · confidence/tag_count/max_rpe_x10 · flags · CRC-16/CCITT(偏移 2..27)
```

| 字段 | 字节 | 说明 |
|------|------|------|
| sync / msg_id / length | 0–3 | `0xAA55` / `0x03` / 24 |
| timestamp_ms | 4–7 | uint32，PC `steady_clock` 相对进程起点（非挂钟） |
| px/py/pz | 8–19 | 板心在**机体 FRD** 的位置 float32 (m) |
| yaw_deg | 20–23 | 机体相对板的**真航向** float32 (°)，机头正对板心 = 0 |
| confidence / tag_count / max_rpe_x10 | 24–26 | 质量位，供飞控门控 |
| flags | 27 | bit0=valid · bit1=predicted |
| crc16 | 28–29 | CRC-16/CCITT（偏移 2..27） |

- 定点自稳定用：视觉作为补 IMU/GPS 漂移的**低频绝对量测**，位置环由飞控自己的估计器闭。
- **外推帧照样下发但 `valid=0`** —— 外推位置是猜的，飞控必须丢弃。
- 视觉丢失后重发最后一帧可信量测，`timestamp` **不刷新**，飞控据此区分「链路活着但视觉瞎了」与「链路断了」。
- 帧间隔**不固定**（跟随视觉帧率约 20 fps，丢标时断流），飞控侧超时须用宽松阈值。
- 飞控侧换算、互补滤波参数、常见坑：见 [`../飞控侧视觉融合接口说明.md`](../飞控侧视觉融合接口说明.md)。

**其他**

- 飞控 → PC（预留）：`I:ax,ay,az,gx,gy,gz\r\n` IMU 上行，解析至 `last_imu` 待消费。
- 旧 41B `MSG_VISION` 位置帧结构与打包函数保留作 legacy（协议测试沿用），其 `length` 字段口径与上面两帧不同。

## 📖 文档与算法说明

| 文档 | 内容 |
|------|------|
| [`docs/coordinate_and_pipeline.md`](docs/coordinate_and_pipeline.md) | 坐标系定义（平台/相机/机体 FRD）与轴置换链、图像处理管线逐阶段说明、标定流程、制导 PID 原理 |

## 🧪 测试与打包

```bash
# 核心算法 CTest（帧协议 / 配置解析 / 融合滤波 / PID 制导）
cmake --build build_qt --config Release --target agv_core_tests
ctest --test-dir build_qt -C Release -R agv_core_tests --output-on-failure

# 打包（生成便携版目录 + zip；装了 Inno Setup 6 则额外产出安装包）
scripts\package.bat
```

> **请在 "x64 Native Tools Command Prompt" 中运行 `package.bat`**。VC++ 运行库
> （`msvcp140` / `vcruntime140` 等）依赖 `VCToolsRedistDir`，普通 cmd 下该变量为空，
> 产出的包在别人机器上可能报 DLL 缺失。

产物（均在 `packaged/`，已 git-忽略）：

| 产物 | 用途 |
| --- | --- |
| `staging/` | 便携版目录，整个拷给别人直接双击 exe 运行 |
| `apriltag_vision_guidance_v2.0_portable.zip` | 便携版压缩包，直接发这一份即可 |
| `apriltag_vision_guidance_Setup_v2.0.exe` | 安装包（需本机装 Inno Setup 6，未装则跳过） |

包内含 exe + Qt/OpenCV/VC++ 运行库 + `config/`，**开箱即用**。`calibration/` 有意留空：
内参和相机索引是逐台机器的，打包时已排除本机标定文件，对方首次运行需在「标定」页
用自己的相机重新标定并登记设备。

---

<div align="center">

**北航水面飞行器项目 · 内部使用**

</div>
