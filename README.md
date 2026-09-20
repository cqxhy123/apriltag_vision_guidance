<div align="center">

# 🛩️ AprilTag 视觉制导

**BUAA 水面飞行器 · 自主降落引导** — `apriltag_vision_guidance`

AprilTag 阵列 → 6DoF 位姿 → 多标签融合 · 时序滤波 → 制导 PID → 目标姿态角下行飞控

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=fff&style=flat-square)
![Qt 6.8](https://img.shields.io/badge/Qt-6.8-41CD52?logo=qt&logoColor=fff&style=flat-square)
![OpenCV](https://img.shields.io/badge/OpenCV-%E2%89%A54.5-5C3EE8?logo=opencv&logoColor=fff&style=flat-square)
![AprilTag3](https://img.shields.io/badge/AprilTag3-3.4-1B72E8?style=flat-square)
![MSVC](https://img.shields.io/badge/MSVC-2022-A371F7?logo=visualstudio&logoColor=fff&style=flat-square)
![Windows](https://img.shields.io/badge/Windows-11-0078D4?logo=windows&logoColor=fff&style=flat-square)
![License](https://img.shields.io/badge/License-BUAA%20Internal-8A2BE2?style=flat-square)

</div>

## ✨ 特性

- **多尺度标签阵列** — 4 层嵌套 13 个 tag36h11（13.7 cm 外环 → 1.3 cm 中心），远捕获、近精确定位
- **6DoF 位姿** — AprilTag3 检测 + EPnP，用重投影误差剔除异常标签
- **鲁棒融合** — 面积加权多标签融合、MAD 离群剔除、EWMA 自适应平滑、丢帧外推与重捕复位
- **ROI 加速** — 上帧目标邻域优先检测，周期性全图扫描防丢失
- **制导 PID** — 平台相对竖直板偏移 → 目标姿态角；D 项吃实测相对速度（双积分器阻尼），参数运行中热更
- **双帧下行** — 13B 姿态**指令**帧 + 30B 位姿**量测**帧，各自独立开关（协议见下）
- **调试 / 飞行双视图** — OpenGL 3D 姿态、实拍画中画、串口收发面板（三态反馈 + 自动重连）、CSV 日志

## 🚀 构建与运行

**环境**：Windows 11 x64 · MSVC 2022 · CMake ≥ 3.21 · Qt 6.8.2 · OpenCV ≥ 4.5 · AprilTag3 ≥ 3.4

依赖路径只写在 `CMakeUserPresets.json`（已 git 忽略）的 `-local` preset 里，换机器只改这一个文件。在 **VS Developer Prompt** 中：

```bash
cmake --preset windows-x64-release-local
cmake --build --preset win-release-local
```

```bash
# 或手动指定依赖
cmake -B build_qt -DCMAKE_BUILD_TYPE=Release ^
    -DCMAKE_PREFIX_PATH=<qt>/msvc2022_64 ^
    -DOpenCV_DIR=<opencv>/build/x64/vc16/lib ^
    -DAPRILTAG3_ROOT=<apriltag3-install>
cmake --build build_qt --config Release
```

```bash
build_qt/Release/apriltag_vision_guidance.exe            # 调试视图
build_qt/Release/apriltag_vision_guidance.exe --flight    # 飞行监控
```

`config/` 随构建复制到 exe 旁；`calibration/`（内参 + 设备登记）是**逐台机器**的运行期数据，不入库。

## 🧭 使用

1. **开始**（`Ctrl+R`）→ 设备选择器：选已登记设备，或「新建设备…」给摄像头起名并**立即棋盘标定**
2. 标定弹窗：棋盘格对准摄像头，网格变绿时点「捕获」或按 `空格`；够张数后「开始标定计算」
3. **停止**（`Ctrl+.`）结束；`Ctrl+1` 切换调试 / 飞行视图
4. 改参数（含**串口**：启用 / 端口 / 波特率）：调试视图左栏「参数」页 → 点「**应用**」生效（运行中仅 PID 与 `vel_alpha` 可热更；串口/检测参数下次开始生效）
5. **下行到飞控**：参数页「串口」组勾「**启用串口**」+ 选端口/波特率 → 应用 → 按「开始」；再按需勾「启用 PID 下行」(0x02) / 「定点量测下行」(0x03)。系统栏可见串口三态与实测下行帧率（TX）；运行中要立刻停发帧，用那两个帧开关（即时热更）

| 视图 | 内容 |
|---|---|
| 调试 | 左栏 `参数 / 串口`；底部常驻 实拍 + 3D 小窗 |
| 飞行 | 左栏 `实时监控 / 数据显示`；只读监视，无参数入口 |

## 🔄 数据流

```
摄像头 / 视频 ─▶ 采集 ─▶ AprilTag 检测 ─▶ EPnP 位姿 ─▶ 多标签融合 ─▶ EWMA 滤波
                                              ├─▶ 制导 PID ──▶ 串口下行 0x02 / CSV
                                              ├─▶ 位姿量测 ──▶ 串口下行 0x03
                                              └─▶ GUI：3D 姿态 + 实拍 + 数据卡片
```

## 📡 下行协议

两帧**各自独立**、可同时下发；PC 无「模式」概念，飞控按自己当前模式订阅。

| 帧 | msg_id | 长度 | 用途 | `可用=1` 含义 |
|---|---|---|---|---|
| `MSG_GUIDANCE_TARGET` | 0x02 | 13B | 制导：PC 闭位置环，下发姿态**指令** | 本帧指令权威，请跟随（丢失回中期间仍为 1，另有 `fading`） |
| `MSG_POSE_FEEDBACK` | 0x03 | 30B | 定点：PC 当传感器，下发位姿**量测** | 本帧量测新鲜，可喂估计器 |

```
0x02: AA55 · msg_id · length=7  · roll/pitch/yaw_cmd (int16 ×100 °) · flags · CRC16(2..10)
0x03: AA55 · msg_id · length=24 · timestamp_ms · px/py/pz (float32 m, 机体 FRD) · yaw_meas (float32 °)
      · confidence / tag_count / max_rpe_x10 · flags · CRC16(2..27)
```

- 小端；`帧长 = 4 + length + 2`；CRC-16/CCITT-FALSE（poly 0x1021 / init 0xFFFF），对表向量 `crc16("123456789") = 0x29B1`
- `flags` 位序两帧一致：bit0 = 可用 / bit1 = 含外推 / bit2 = 正在回中。「可用」是**同一个概念**（本帧内容可信），差别只在它对消费方意味着什么：0x02 指"跟随该指令"，0x03 指"可喂估计器"
- 0x02 **无 timestamp**（指令年龄由到达时刻估计）；0x03 的 timestamp 是 PC 进程内相对毫秒，非挂钟
- 帧间隔**不固定**（有新数据才发，约 20 fps 抖动）→ 飞控侧超时用宽松阈值（200–500 ms）
- 外推帧照样下发但 可用=0；彻底丢失时重发最后一帧且 `timestamp` **不刷新**（据此区分「链路活着但视觉瞎了」与「链路断了」）
- 飞控侧如何用 0x03（坐标系换算、互补滤波、对接确认清单）：见交接文档《飞控侧视觉融合接口说明》（不在本仓库）

## ⚙️ 配置

| 文件 | 内容 |
|---|---|
| `config/tag_config.txt` | 13 标签 4 层嵌套布局（`python scripts/visualize_layout.py` 可预览） |
| `config/filter_config.txt` | 融合 / EWMA 参数 + 制导 PID + 两个下行开关（`pid_enabled` / `pose_feedback_enabled`） |
| `config/flight_channels.txt` | 飞行数据页显示的通道（label / 单位 / 精度），改配置免重编译 |
| `calibration/devices.txt` | 设备登记表（运行期生成）：key + 备注 + 摄像头索引 + 工作分辨率；标定文件为 `calibration/<key>.yml` |

## 🧪 测试与打包

```bash
# 核心算法 CTest（帧协议 / 配置解析 / 融合滤波 / PID）
cmake --build build_qt --config Release --target agv_core_tests
ctest --test-dir build_qt -C Release -R agv_core_tests --output-on-failure

# 打包：便携目录 + zip（装了 Inno Setup 6 则额外产出安装包）
scripts\package.bat
```

> `package.bat` 需在 **VS Developer Prompt** 中运行：VC++ 运行库依赖 `VCToolsRedistDir`。

产物在 `packaged/`（已 git 忽略）：`staging/`（便携目录）、`..._portable.zip`、`..._Setup_v2.0.exe`。
包内 `calibration/` 有意留空 —— 内参逐台机器不同，对方首次运行自行标定。

## 📁 项目结构

```
core/          agv_core 静态库：核心算法（零 Qt，仅 OpenCV + AprilTag3）
include/ src/  按 core | gui 分层的头文件与实现
cmake/         FindAprilTag3.cmake · WindowsDeploy.cmake
tests/         agv_core 的 CTest 用例
config/        标签布局 · 滤波/PID 参数 · 通道显示配置
assets/        暗色主题 QSS（编译进 Qt 资源）
docs/          坐标系与图像管线说明
design-system/ 主题规范 MASTER.md
scripts/       打包 · 标签布局可视化
```

## 📖 文档

- [`docs/coordinate_and_pipeline.md`](docs/coordinate_and_pipeline.md) — 坐标系与轴置换、图像管线各阶段、标定流程、制导 PID 原理
- [`design-system/MASTER.md`](design-system/MASTER.md) — 暗色主题规范与组件规格
- [`CLAUDE.md`](CLAUDE.md) — 开发约定与踩坑清单（构建、部署、坐标/协议细节）

---

<div align="center">

**北航水面飞行器项目 · 内部使用**

</div>
