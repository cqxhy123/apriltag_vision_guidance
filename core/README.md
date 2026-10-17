# AprilTag 视觉 + 制导核心库 (agv_core)

零 Qt 依赖的静态库，提供 AprilTag 检测、位姿融合、ROI 加速、串口通信、CSV 记录等功能。由顶层应用工程 `add_subdirectory(core)` 集成，也可独立构建。

当前构建面向 Windows x64 / MSVC，串口实现使用 Win32 API。

## 依赖

| 库 | 用途 |
|---|---|
| OpenCV ≥ 4.5 | 图像处理、相机标定、矩阵运算 |
| AprilTag3 ≥ 3.4 | AprilTag 检测（C 库） |

## 模块速览

| 文件 | 功能 |
|---|---|
| `tag_detector.cpp` | AprilTag 检测（自适应阈值 + 四边形提取 + PnP） |
| `fusion.cpp` / `fusion_pipeline.cpp` | 多标签联合 PnP / 加权融合、质量检查、EWMA 与速度估计 |
| `capture_thread.cpp` | 线程化 `cv::VideoCapture` 封装 |
| `transmit_thread.cpp` | 完整视觉数据报文的异步发送、时效检查与重置标记维护 |
| `vision_protocol.h` / `vision_output.h` | 唯一串口格式、测量坐标转换与有效性 |
| `source_time.h` | 源时间验证与有效差分间隔判断 |
| `pid_guidance.cpp` | 位置与速度生成目标姿态角、偏航目标角速度 |
| `serial_link.cpp` | Win32 串口封装 |
| `quaternion.cpp` | 四元数 ↔ 欧拉角 ↔ 旋转矩阵 |
| `calibration.cpp` | 标定读写（含采样分辨率元数据）+ 内参 K 分辨率缩放 |
| `device_registry.cpp` | 设备登记表 `devices.txt` 解析/写回（Qt-free，运行期状态） |
| `visualization.cpp` | OpenCV 绘图工具（坐标轴、检测框、3D 姿态、质量分析） |
| `config.cpp` | 标签阵列 + 滤波参数文件解析 |
| `csv_logger.cpp` | 线程安全 CSV 数据记录 |

## 目录布局

源码/头文件与 GUI 应用共享，按目录分隔：

```
<repo root>/
├── core/
│   ├── CMakeLists.txt          # 本库构建脚本
│   └── cmake/FindAprilTag3.cmake
├── include/core/               # 核心库头文件（本库编译 + GUI 使用）
├── src/core/                   # 核心库源文件（零 Qt 依赖）
├── config/ calibration/        # 运行时数据（独立构建时安装到 share/agv_core）
└── tests/                      # 链接 agv_core 的 CTest 用例
```

> 说明：`platform_utils.cpp` 依赖 Qt（`QCoreApplication`），**不属于**核心库，位于 `src/gui/`，由 GUI 应用单独编译。

## 构建

### 集成模式（推荐）

在顶层应用工程里已自动 `add_subdirectory(core)`，无需单独配置。

### 独立模式

仅需 OpenCV + AprilTag3：

```bash
cmake -S core -B core/build \
    -DAPRILTAG3_ROOT=<apriltag3-install-prefix> \
    -DOpenCV_DIR=<opencv-config-dir>
cmake --build core/build --config Release
cmake --install core/build --config Release --prefix <install>   # 仅独立构建时安装
```

## 使用示例

```cpp
#include "tag_detector.h"
#include "fusion_pipeline.h"
#include "config.h"
#include "calibration.h"

// 1. 加载标定（文件按登记设备命名 calibration/<device_key>.yml；分辨率元数据可读回）
cv::Mat K, D;
int cw = 0, ch = 0;
load_calibration("calibration/computer_front.yml", K, D, &cw, &ch);

// 2. 加载标签配置
std::map<int, TagConfig> cfgs;
read_tag_config("config/tag_config.txt", cfgs);

// 3. 创建融合流水线
FilterConfig fc;
FusionPipeline pipeline(fc);

// 4. 创建 AprilTag 检测器 (tag36h11)
apriltag_family_t* tf = tag36h11_create();
apriltag_detector_t* td = apriltag_detector_create();
apriltag_detector_add_family(td, tf);

// 5. 逐帧检测 → 位姿估计
// 此处 frame 是已采集的非空 BGR 图像，dt_s 为真实帧间隔（秒）。
cv::Mat gray;
cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
image_u8_t im = { gray.cols, gray.rows, (int)gray.step, gray.data };
zarray_t* dets = apriltag_detector_detect(td, &im);
std::vector<TagPose> poses =
    estimate_and_annotate_tags(dets, gray, frame, cfgs, K, D, /*maxRpe=*/3.0);

// 6. 多标签融合 + EWMA 时序滤波
FusedPose pose = pipeline.process(poses, dt_s);
apriltag_detections_destroy(dets);

// 退出处理循环时释放检测器与标签族。
apriltag_detector_destroy(td);
tag36h11_destroy(tf);
```

## 数据输出

核心库只定义一种完整视觉数据报文。`make_vision_measurement()` 从 `FusedPose` 生成位置、实际姿态及速度字段；调用者补充会话、序号、样本时间、质量与可选制导目标，再通过 `FixedRateTransmitter::sendPacket()` 提交。

`FusionPipeline::process()` 是面积加权融合与时序滤波示例；需要与 GUI 相同的多标签联合求解时，先调用 `fuse_poses_joint()`，按质量拒绝规则处理回退，再调用 `applyFilter()`。

实际姿态不是相机系欧拉角，位置原点也不是质心。数据定义见[视觉测量说明](../docs/visual_measurements.md)，字节布局和解析示例见[串口协议](../docs/serial_protocol.md)。源时间不可靠时，不得将默认循环步长用于生成有效速度。

## 测试

核心 CTest 用例位于 `../tests/`，覆盖协议、配置解析、融合/滤波、制导及串口发送。由顶层工程配置，命令见[源码构建与打包](../docs/build_and_distribution.md)。
