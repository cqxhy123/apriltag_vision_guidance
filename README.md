<div align="center">

# 🛩️ AprilTag 视觉制导

**BUAA 水面飞行器 · 自主降落引导** — `apriltag_vision_guidance`

AprilTag 阵列 → 6DoF 位姿 → 联合角点 PnP · 时序滤波 → 制导 PID → 横滚/俯仰角与偏航角速度下行飞控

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
- **6DoF 位姿** — AprilTag3 检测 + IPPE，用重投影误差剔除异常标签
- **鲁棒融合** — 联合角点 PnP（平面双解选择 + 残差剔离群）、面积加权回退、EWMA 自适应平滑、丢帧外推、创新门与重捕准入
- **ROI 加速** — 上帧目标邻域优先检测，周期性全图扫描防丢失
- **制导 PID** — 平台相对竖直板偏移 → 横滚/俯仰目标角 + 偏航目标角速度；D 项吃实测相对速度（双积分器阻尼），参数运行中热更
- **安全制导下行** — 当前固定 **V3 `0x05`**（持久会话 + 序号/时间戳/TTL）；AUX1 最终授权、油门始终人工，旧协议只保留回归测试
- **调试 / 飞行双视图** — OpenGL 3D 姿态、实拍画中画、串口收发面板（三态反馈 + 自动重连）、CSV 日志

## 🚀 构建与运行

**环境**：Windows 11 x64 · MSVC 2022 · CMake ≥ 3.21 · Qt 6.8.2 · OpenCV ≥ 4.5 · AprilTag3 ≥ 3.4

依赖路径只写在 `CMakeUserPresets.json`（已 git 忽略）的 `-local` preset 里，换机器只改这一个文件。在 **VS Developer Prompt** 中：

```bash
cmake --preset windows-x64-release-local
cmake --build --preset win-release-local
```

```text
# 或手动指定依赖（以下是一条命令；替换为本机路径）
cmake -S . -B build_qt -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=<qt>/msvc2022_64 -DOpenCV_DIR=<opencv>/build/x64/vc16/lib -DAPRILTAG3_ROOT=<apriltag3-install>
cmake --build build_qt --config Release
```

```bash
build_qt/Release/apriltag_vision_guidance.exe            # 调试视图
build_qt/Release/apriltag_vision_guidance.exe --flight    # 飞行监控
```

`config/` 随构建复制到 exe 旁；`calibration/`（内参 + 设备登记）是**逐台机器**的运行期数据，不入库。

## 🧭 使用

1. 点 **开始**（`Ctrl+R`）或「文件 → 打开摄像头」进入设备选择器；选已登记且已标定的设备。首次使用可「新建设备…」并标定，或导入与该摄像头匹配的 `.yml` 标定文件。视频回放用「文件 → 打开视频」。
2. 标定弹窗中将棋盘格对准摄像头，网格变绿时点「捕获」或按 `空格`；够张数后点「开始标定计算」。重新标定前先停止检测，释放摄像头。
3. 调试视图左栏「参数」页设置**飞控端口、制导开关、目标距离、最低标签数**；台架整定和视觉算法维护默认折叠。修改后点「**应用**」。运行中 PID 和速度滤波可热更；采集、检测及串口连接参数在下次开始检测时生效。
4. **停止**（`Ctrl+.`）结束检测；`Ctrl+1` 切换调试 / 飞行视图。飞行视图只保留实时监控，参数及串口收发面板在调试视图。
5. **下行到飞控**：先把遥控 AUX1（物理第 5 通道）置于 MANUAL；勾「**启用飞控下行**」并明确选择端口 → 应用 → 按「开始」；再按需启用视觉制导。链路固定为 **V3 / 115200 8N1**，油门始终人工。确认 `GETVIS armed=0`、方向和幅值正确后，才切 AUX1 到 AUTO。

| 视图 | 内容 |
|---|---|
| 调试 | 左栏 `参数 / 串口`；底部常驻 实拍 + 3D 小窗 |
| 飞行 | 全屏实时监控：3D 姿态、实拍画中画、任务概览；只读监视，无参数入口 |

## 🔄 数据流

```
摄像头 / 视频 ─▶ 采集 ─▶ AprilTag 检测 ─▶ IPPE 位姿(逐标签) ─▶ 联合角点 PnP ─▶ EWMA 滤波
                                              ├─▶ 制导 PID ──▶ 串口下行 0x05 / CSV
                                              └─▶ GUI：3D 姿态 + 实拍 + 数据卡片
```

## 📡 下行协议

PC 不下发油门和模式。飞控用遥控 AUX1 做最终授权，油门始终只取 SBUS。
当前 PC/飞控工程固定发送 V3 `0x05`；旧 V1/V2 仅保留底层解析兼容，不再作为操作界面选项。0x03 在飞控 v5 无消费方，因此 PC 固定关闭。

| 帧 | msg_id | 长度 | 用途 | `可用=1` 含义 |
|---|---|---|---|---|
| `MSG_GUIDANCE_TARGET` | 0x02 | 13B | 制导：PC 闭位置环，下发姿态**指令**（旧 v1） | 本帧指令权威，请跟随（丢失回中期间仍为 1，另有 `fading`） |
| `MSG_GUIDANCE_TARGET_V2` | 0x04 | 21B | 同上，另带 **序号+时间戳+有效时长**，yaw 为角速率 | 同上 |
| `MSG_GUIDANCE_TARGET_V3` | 0x05 | 29B | 同上 + **持久会话 `session_id`**（彻底区分 PC 重启与旧包）（**默认发**） | 同上 |
| `MSG_POSE_FEEDBACK` | 0x03 | 30B | 定点：PC 当传感器，下发位姿**量测** | 本帧量测新鲜，可喂估计器。**v5 无消费方**（无位置估计器、无绝对航向参考），对接 v5 请保持关闭 |

```
0x02: AA55 · msg_id · length=7  · roll/pitch (int16 ×100, 目标姿态角 °) · yaw(兼容保留，PC 固定写 0) · flags · CRC16(2..10)
0x04: AA55 · msg_id · length=15 · seq(u16) · timestamp_ms(u32) · ttl_ms(u16)
      · roll/pitch/yaw_rate (int16 ×100；yaw_rate 为 °/s) · flags · CRC16(2..18)
0x05: AA55 · msg_id · length=23 · session_id(u64) · 其后载荷同 0x04 · flags · CRC16(2..26)
0x03: AA55 · msg_id · length=24 · timestamp_ms · px/py/pz (float32 m, 机体 FRD) · yaw_meas (float32 °)
      · confidence / tag_count / max_rpe_x10 · flags · CRC16(2..27)
```

- 小端；`帧长 = 4 + length + 2`；CRC-16/CCITT-FALSE（poly 0x1021 / init 0xFFFF），对表向量 `crc16("123456789") = 0x29B1`
- `flags` 位序两帧一致：bit0 = 可用 / bit1 = 含外推 / bit2 = 正在回中。「可用」是**同一个概念**（本帧内容可信），差别只在它对消费方意味着什么：0x02 指"跟随该指令"，0x03 指"可喂估计器"。**v5 只消费 bit0**
- 0x02 **无 timestamp**（指令年龄由到达时刻估计）；v2(0x04) 与 0x03 的 timestamp 是 PC 进程内相对毫秒（**跨设备不可直接相减**）
- **当前发送契约固定 V3**：发送线程不重发（只在新提交时发），`seq` 每条新指令 +1；发送前另有**剩余 TTL 门**（按生成时刻算，超龄则丢指令帧）。飞控用持久 `session_id` 只接受更大会话，Stop/超时不清会话屏障。底层保留 V1/V2 只用于协议回归测试，不允许现场从 UI 降级。
- 帧间隔**不固定**（有新视觉数据才发，通常 20–30 Hz）；发送线程 50 Hz 轮询但不重发旧指令。v3 每帧 TTL 默认 200 ms，飞控另有 500 ms 硬上限；任一到期即交回 SBUS
- **仅对 0x03 位姿量测帧**：外推帧可下发但 `可用=0`；彻底丢失时重发最后一次可信量测且 `timestamp` **不刷新**。制导 0x05 的丢失回中帧则仍为 `可用=1、回中=1`，表示飞控应跟随回中指令。
- **偏航语义**：v2/v3 的 yaw 是目标角速率（°/s），PC 已按该语义计算；旧 v1 的历史语义不明确，PC 固定写 0、飞控固定忽略。偏航默认 Kp=0，须台架核对方向后再启用
- `可用=0` 在 v5 里的后果：解析端停用制导通道、控制交回 SBUS，再走正常姿态外环平滑回中。
  **v5 没有"失效保护把舵机打回中位"的分支**（早期文档引用的 `Control_ForceSafe` 属已不存在的 V5.2）
- **飞控权限状态**：AUX1 低位为 MANUAL（R/P/Y 取 SBUS）；AUX1 高位且指令新鲜为 AUTO（R/P/Y 取 PC）；AUX1 高位但链路/TTL 失效为 FAILSAFE（R/P/Y 回 SBUS）。三种状态下油门都只取 SBUS
- **安全幅值**：PC 出厂横滚/俯仰限制为 ±2°，界面最大只允许 ±10°；飞控 ±30° 只是最后一道硬钳位，不是建议飞行值。yaw 出厂限制 ±20°/s，飞控硬钳位 ±45°/s
- 飞控侧契约（帧格式、v5 实况、联调顺序）：见交接文档《飞控侧视觉融合接口说明》（不在本仓库）

## ⚙️ 配置

| 文件 | 内容 |
|---|---|
| `config/tag_config.txt` | 13 标签 4 层嵌套布局（`python scripts/visualize_layout.py` 可预览） |
| `config/filter_config.txt` | 融合 / 创新门 / 联合角点 PnP / EWMA 出厂基线 + 制导 PID；协议版本和 v5 不支持的 0x03 不由现场配置 |
| `config/flight_channels.txt` | 旧版飞行数据页的通道配置；当前实时监控页不读取 |
| `calibration/devices.txt` | 设备登记表（运行期生成）：key + 备注 + 摄像头索引 + 工作分辨率；标定文件为 `calibration/<key>.yml` |

## 🎥 无线图传卡顿排查

顶部 **FPS 是检测处理帧率，不是预览刷新率**。CAM 显示实际采集分辨率、OpenCV 后端（如 MSMF / DSHOW）和实测采集帧率；LAT 显示检测整周期及单帧处理耗时，悬停可看灰度、检测、位姿、融合等分项。LAT 的处理耗时**不含**无线传输、采集等待与视频解码，因此 30 FPS 也不能证明图传链路没有抖动。

此前预览的 40 ms 时间闸门会把稳定的 30 FPS 输入隔帧显示为约 15 FPS；现已改为 25 ms，同时保留“上一显示帧未被界面消费时丢弃新显示帧”的背压。检测、CSV 和飞控下行不按预览帧率限流。

| 现象 | 优先检查 |
|---|---|
| CAM 采集帧率明显低于图传设备标称值 | 无线链路、采集卡供电与 USB 接口、设备协商的分辨率和格式、采集后端 |
| CAM 采集约 30 FPS，检测 FPS 明显更低 | LAT 分项耗时、实际采集分辨率、AprilTag 降采样倍数与 ROI |
| CAM 和检测都约 30 FPS，预览仍不匀 | 图传原始画面是否重复/抖动、GUI 是否忙；对比同设备在其他播放器的表现 |

工作分辨率在设备登记中设置；程序会读回实际生效的分辨率，并在尺寸改变时按标定分辨率缩放内参。**不同摄像头不能只靠缩放内参共用标定文件**。图传设备的格式、帧率和采集后端由设备/驱动与 OpenCV 协商，不能仅凭电脑配置判断瓶颈。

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

**给别人源码**：提供本仓库的源码、`CMakePresets.json`、配置、资源、脚本和文档；对方需自行安装上面的编译依赖，并建立自己的 `CMakeUserPresets.json`。不要把本机依赖绝对路径或本机标定文件当成通用配置。

**给别人程序**：提供 `scripts/package.bat` 生成的便携 ZIP 或安装包，而不是单独发送 `.exe`；包内需要 Qt/OpenCV/AprilTag 运行库、Qt 插件及 `config/`。对方首次运行仍需按其摄像头建立 `calibration/` 下的设备登记和标定；串口收发需另接正确的 COM 设备。

## ⏱️ 频率契约

| 环节 | 频率/时限 | 说明 |
|---|---:|---|
| 相机与视觉外环 | 通常 20–30 Hz | 由相机和检测完成时刻驱动，不假定固定周期 |
| 串口发送线程 | 50 Hz 轮询 | 只发送新提交数据，不重复旧帧 |
| v3 指令 TTL | 200 ms | 发送前扣除排队时间，飞控按剩余 TTL 计时 |
| 飞控控制环 | 500–1000 Hz（1 ms 延时 + 本轮处理，历史实测约 700 Hz） | 在两帧视觉指令之间保持最近目标并运行高速姿态内环 |
| 舵机 PWM | 50 Hz | 不等于控制算法更新频率 |
| 飞控硬超时 | 500 ms | TTL 已更严格；硬超时是协议异常兜底 |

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
- [`docs/ui_parameters.md`](docs/ui_parameters.md) — 参数页分层、联锁关系、修改方式与现场整定顺序
- [`docs/guidance_v3.md`](docs/guidance_v3.md) — V3 下行帧、会话与失效契约
- [`design-system/MASTER.md`](design-system/MASTER.md) — 暗色主题规范与组件规格
- [`CLAUDE.md`](CLAUDE.md) — 开发约定与踩坑清单（构建、部署、坐标/协议细节）

---

<div align="center">

**北航水面飞行器项目 · 内部使用**

</div>
