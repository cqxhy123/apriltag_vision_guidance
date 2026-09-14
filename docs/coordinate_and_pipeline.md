# 坐标系与图像处理管线

> AprilTag 视觉位姿检测 / 制导（BUAA 水面飞行器）。本文从代码注释与实际实现整理，
> 事实以 `include/core/*.h`、`src/gui/detection_worker.cpp` 为准。改动坐标约定或
> 算法流程时请同步本文。

## 1. 坐标系

三套右手系 + 安装假设，全部描述"同一物理量在不同坐标系里的表达"。

| 坐标系 | 轴 | 说明 | 出处 |
|---|---|---|---|
| **Platform**（标签板 / 墙） | X→右，Y→上，Z→朝相机 | 标签阵列的物理布局基准 | `config/tag_config.txt`（每标签 x/y/z/roll/pitch/yaw） |
| **Camera**（OpenCV） | X→右，Y→下，Z→前 | EPnP / `solvePnP` 的直接输出系 | `solvePnP` 产 `T_tag_in_cam`、融合产 `T_pltf_in_cam` |
| **Body FRD**（STM32） | X→前，Y→右，Z→下 | 串口下行协议使用的机体系 | `include/core/coordinate.h`、`vision_protocol.h` |

变换链：

```
T_platform_in_tag (由 tag_config 每个标签算得)
        │  逆
        ▼
每标签 T_tag_in_cam ──(tag_config)──► T_pltf_in_cam (Platform→Camera)
        │  多标签融合 / EWMA
        ▼
T_pltf_in_cam（融合后）
        │  camera_to_body_frd 轴置换 (Z, X, Y)
        ▼
Platform→Body FRD 的平移 px/py/pz  （姿态另有约定，见下）
```

### 轴置换 `camera_to_body_frd`

安装假设：相机前向、正立安装（机身下视/前视），故

```
body.forward = camera.forward   body.X ← cam.Z
body.right   = camera.right     body.Y ← cam.X
body.down    = camera.down      body.Z ← cam.Y
```

实现是下标置换（非旋转）：`body = (cam.z, cam.x, cam.y)`。若相机改为倒装/斜装，
此置换要换成完整旋转矩阵，且须重做 EPnP 输出到 body 的姿态换算。

> Platform 系 Y 朝上、Camera(OpenCV) 系 Y 朝下，二者相差一次绕轴翻转，体现在
> 每个标签的 roll/pitch/yaw 配置里，不必在代码里额外翻转。

### 姿态（roll/pitch/yaw）

融合输出先解出 Platform→Camera 的旋转矩阵（`decompose_4x4` + Euler），姿态角直接
以 Camera 系欧拉表示进入显示/CSV。飞行器真实朝向需机体 IMU/磁航向参考；纯视觉只给
相对量（详见 PID 章偏航通道的说明）。

## 2. 图像处理 / 视觉管线

按 `DetectionWorker` 每帧顺序（`processNextFrame`）：

| 阶段 | 算法 / 操作 | 关键参数 | 作用 |
|---|---|---|---|
| 采集 | `CaptureThread` 独立线程，帧 swap + 条件变量；检测端**阻塞读**等新帧 | 读超时 40ms | 采集与检测解耦；节奏由相机决定，非检测快慢 |
| ROI 检测 | 有历史标签时只裁剪历史包围盒局部检测；每 N 帧全图校准 | `roi_margin`、`roi_full_frame_interval` | 提速 + 防 ROI 漂移丢平台 |
| 检测 | AprilTag3 `tag36h11`：二值化→quad→解码；可选降采样/并行/边缘细化 | `quad_decimate`、`nthreads`、`refine_edges` | 输出标签 id + 4 角点 |
| 角点细化 | 灰度图上四角亚像素优化 | — | 去掉 AprilTag 输出的半像素误差 |
| 单标签位姿 | 角点(2D) × 标签尺寸(3D) → **EPnP**（`cv::solvePnP`） | 相机内参 K/D | `T_tag_in_cam` → 平台中心 `T_pltf_in_cam` |
| RPE 校验 | 位姿反投影求重投影误差，超标拒绝 | `max_rpe`(px) | 抗误检 |
| 多标签融合 | **面积加权** + **MAD 离群剔除** | `ref_area` | 综合多个标签、抑制个别抖动 |
| 时间滤波 | EWMA 自适应 α；含速度估计与丢帧外推 | `alpha_min/max`、`warmup_n`、`reset_n` | 平滑 + 短丢失预测(predicted) |
| 标注 / 输出 | 中心点、边框、ID、距离、坐标轴、`matToQImage`、CSV | — | 显示、调试、记录 |

> **唤醒节奏（帧率瓶颈常在此，而非算法本身）**：`DetectionWorker` 每 20 ms
> （`Qt::PreciseTimer`）轮询采集线程，读超时 40 ms 阻塞等新帧。定时器只是唤醒源，
> 真正节奏由相机决定 —— 故 `interval` 必须**短于**相机周期、读超时须**长于**相机周期，
> 任一不成立就掉帧（实测 33 ms + 1 ms 超时配置下只有 21 fps，而单帧 proc 仅 1 ms）。
> `CoarseTimer` 走 WM_TIMER，会被 Windows 15.6 ms 时钟粒度量化（33 ms → 约 47 ms），
> 必须用 `PreciseTimer`。

## 3. 相机标定（棋盘格）

`calibration.*` + `device_registry.*` + `calibration_wizard_widget.*`：

1. **设备登记表**（运行期 `calibration/devices.txt`，`device_registry.cpp`）把「逻辑设备」记为
   `key + 备注 + 摄像头索引 + 工作分辨率`；标定文件按设备命名 `calibration/<key>.yml`
   （不再用 `camera_<索引>.yml`，索引名既不稳定又会被多路相机互相覆盖）。设备选择/管理在
   `DevicePickerDialog`：新建设备→立即标定；导入旧 `.yml`（绑定索引/分辨率）；重新标定＝同名覆盖。
2. `cv::findChessboardCorners` 找角点 → `cv::cornerSubPix` 亚像素 → `cv::calibrateCamera`
   （RATIONAL 畸变模型）求 K/D + RMS；
3. 结果存 `calibration/<key>.yml`，**记录采样分辨率**（`image_width/image_height`，旧文件没有）。
4. 检测端按登记分辨率打开采集（`CaptureThread`）；若实际分辨率 ≠ 标定分辨率（相机不认/视频原生不同），
   `DetectionWorker` 把 K 按比例缩放到实际分辨率（`scale_camera_matrix`，帧整幅缩放下内参等价缩放），
   保证 EPnP 用的内参总是有效。EPnP 读取使用 K/D（见 2 管线表格）。
5. `calib_names.txt` 已废弃删除；对应关系由 `devices.txt` 统一承载。

## 4. 制导 PID（接在管线末端，非图像算法）

`pid_guidance.*` + `config/filter_config.txt` 的 `pid_*` 键：

- 输入：融合后的平台相对位置（竖直标签板，FRD）：`px`(前/距离)、`py`(右)、`pz`(下，仅监视)；
- 输出：目标姿态角 roll/pitch/yaw，经 `MSG_GUIDANCE_TARGET`（13B，`vision_protocol.h`）
  下行给飞控；
- 通道映射：pitch ← `px−standoff_m`（保持距离 D）、roll ← `py`（横向对中）、
  yaw 默认 Kp=0（按现场正对基准标定后启用）；
- 每通道 PID（P/I/D + 积分抗饱和 + 位置死区 `deadband_m` + 输出限幅），可运行中热更；
- 符号方向若与飞控约定相反，翻该通道 **Kp 的符号**即可（Kp 允许为负）。

> 旧 41B `MSG_VISION`（位置+姿态帧）已由目标姿态帧取代，结构与打包函数保留作 legacy
> 供协议测试。位置量不再下行。

## 5. 维护提示

- 相机安装方式、正立方向、Platform 系轴定义变化 → 同步改 `coordinate.h` 注释与本文。
- 新图像/滤波算法加入管线 → 在 2 表格加一行，并在 `docs` 同目录更新对应章节。
