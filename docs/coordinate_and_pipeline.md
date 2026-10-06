# 坐标系与图像处理管线

> AprilTag 视觉位姿检测 / 制导（BUAA 水面飞行器）。本文从代码注释与实际实现整理，
> 事实以 `include/core/*.h`、`src/gui/detection_worker.cpp` 为准。改动坐标约定或
> 算法流程时请同步本文。

## 1. 坐标系

三套右手系 + 安装假设，全部描述"同一物理量在不同坐标系里的表达"。

| 坐标系 | 轴 | 说明 | 出处 |
|---|---|---|---|
| **Platform**（标签板 / 墙） | X→右，Y→上，Z→朝相机 | 标签阵列的物理布局基准 | `config/tag_config.txt`（每标签 x/y/z/roll/pitch/yaw） |
| **Camera**（OpenCV） | X→右，Y→下，Z→前 | IPPE / `solvePnP` 的直接输出系 | `solvePnP` 产 `T_tag_in_cam`、融合产 `T_pltf_in_cam` |
| **Body FRD**（STM32） | X→前，Y→右，Z→下 | 串口下行协议使用的机体系 | `include/core/coordinate.h`、`vision_protocol.h` |

变换链：

```
T_platform_in_tag (由 tag_config 每个标签算得)
        │  逆
        ▼
每标签 T_tag_in_cam ──(tag_config)──► T_pltf_in_cam (Platform→Camera)
        │  联合角点 PnP（多标签）/ 面积加权（回退） / EWMA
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
此置换要换成完整旋转矩阵，且须重做 IPPE 输出到 body 的姿态换算。

> Platform 系 Y 朝上、Camera(OpenCV) 系 Y 朝下，二者相差一次绕轴翻转，体现在
> 每个标签的 roll/pitch/yaw 配置里，不必在代码里额外翻转。

### 姿态（roll/pitch/yaw）

融合输出先解出 Platform→Camera 的旋转矩阵（`decompose_4x4` + Euler），姿态角直接
以 Camera 系欧拉表示进入显示/CSV。飞行器真实朝向**不能**指望飞控给：v5 的偏航是纯陀螺
积分（Mahony 只用加速度计修正、`GyroIntegError_z` 恒 0、磁力计修正已移除），**没有绝对
航向参考**，只会缓慢漂移。故视觉给出的相对量是唯一的绝对航向来源（详见 PID 章偏航通道）。

## 2. 图像处理 / 视觉管线

按 `DetectionWorker` 每帧顺序（`processNextFrame`）：

| 阶段 | 算法 / 操作 | 关键参数 | 作用 |
|---|---|---|---|
| 采集 | `CaptureThread` 独立线程，帧 swap + 条件变量；检测端**阻塞读**等新帧 | 读超时 40ms | 采集与检测解耦；节奏由相机决定，非检测快慢 |
| ROI 检测 | 有历史标签时只裁剪历史包围盒局部检测；每 N 帧全图校准 | `roi_margin`、`roi_full_frame_interval` | 提速 + 防 ROI 漂移丢平台 |
| 检测 | AprilTag3 `tag36h11`：二值化→quad→解码；可选降采样/并行/边缘细化 | `quad_decimate`、`nthreads`、`refine_edges` | 输出标签 id + 4 角点 |
| 角点细化 | 灰度图上四角亚像素优化 | — | 去掉 AprilTag 输出的半像素误差 |
| 单标签位姿 | 角点(2D) × 标签尺寸(3D) → **IPPE**（`cv::solvePnP`） | 相机内参 K/D | `T_tag_in_cam` → 平台中心 `T_pltf_in_cam` |
| RPE 校验 | 位姿反投影求重投影误差，超标拒绝 | `max_rpe`(px) | 抗误检 |
| 联合角点 PnP | 各标签角点汇总到平台系 → `solvePnPGeneric(平面 IPPE)` → 双解按几何+时序选择（**逐候选过旋转门**）→ 残差 MAD 剔离群重解 | `joint_pnp_enabled`、`joint_solve_eps_px`、`r_jump_max_deg` | 多标签联合更稳、消平面歧义；**两候选都超门→质量拒绝(不回退)** |
| 多标签融合（回退） | **面积加权** + **平移范数 MAD** | `ref_area` | 仅单标签 / 联合解关闭 / **求解失败**时用（质量拒绝不回退） |
| 创新门 | **板系**比较 `‖p − (p_prev − vel·Δt)‖`（`p = −Rᵀt`）对 `gate_slack_m + gate_k·|vel|·Δt`，超限则拒（在滤波/速度更新**之前**） | `gate_enabled`、`gate_slack_m`、`gate_k`、`reacquire_n` | 挡异常跳变（误检/串标签）、相机纯转动不误触；长丢失走 **re-seed** 防锁死 |
| 时间滤波 | EWMA 自适应 α；板系差分速度 + `vel_alpha` 平滑；丢帧外推；长丢失后重捕准入（连续 `reacquire_n` 帧） | `alpha_min/max`、`vel_alpha`、`warmup_n`、`reset_n` | 平滑 + 速度（制导 D 项用）+ 短丢失预测(predicted) |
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
4. 检测端按登记分辨率打开采集（`CaptureThread`）；K 缩放的**基准是标定文件自己记录的分辨率**
   （`image_width/image_height`，也就是内参被标出来的那个分辨率；旧格式 yml 没记录时才用登记表的
   工作分辨率兜底）。实际采集/视频分辨率 ≠ 基准时，`DetectionWorker` 把 K 按比例缩放
   （`scale_camera_matrix`，帧整幅缩放下内参等价缩放），保证 IPPE 用的内参总是有效。
   IPPE 读取使用 K/D（见 2 管线表格）。
5. `calib_names.txt` 已废弃删除；对应关系由 `devices.txt` 统一承载。

## 4. 制导 PID（接在管线末端，非图像算法）

`pid_guidance.*` + `config/filter_config.txt` 的 `pid_*` 键：

- 输入：融合后的平台相对位置（竖直标签板，机体 FRD）`px`(前/距离)、`py`(右)，
  以及平台相对平动速度 `vx`、`vy`。速度由融合以**板系** m/s 给出（「相机在板系
  位置」p = −Rᵀt 的负导数，按相邻有效量测的**累计真实时间**差分），检测端用当前
  姿态 R 转到相机系、再做相机系→机体 FRD 置换，最后按 `pid_vel_limit_mps` 钳位。
  高度不由本模块控制（油门在人手上），故不输入 `pz`；
- 输出：roll/pitch 目标姿态角（°）与 yaw 目标角速度（°/s），默认经 v3
  `MSG_GUIDANCE_TARGET_V3`（29B，`vision_protocol.h`）下行给飞控；旧 v1 的 yaw 固定为 0；
- 通道映射：pitch ← `px−standoff_m`（保持距离 D）、roll ← `py`（横向对中），
  D 项分别吃 `vx`、`vy`；yaw 的角度误差经 PID 映射为角速度指令，默认 Kp=0（按现场正对基准标定后启用），
  且没有姿态角速率估计来源，故其 Kd 无效；
- 每通道 PID（P + D + 积分抗饱和 + 输出限幅），可运行中热更。
  **位置→姿态→横向加速度→位置 是双积分器，纯 P 闭它无阻尼、必然等幅振荡** ——
  D 项是让环路收敛的关键，不是可选装饰。无人为位置死区（死区会在中心附近
  制造极限环，并把定位精度卡死在死区宽度上）；
- 符号方向若与飞控约定相反，须 **Kp 与 Kd 同时翻符号** —— D 是相加项而非乘 Kp，
  单独翻 Kp 会把 D 变成正反馈。Kp/Kd 允许为负；
- 视觉丢失（位姿不可用）：目标角按 `pid_fade_deg_per_s` 斜坡拉回 0，而不是冻结
  （冻结会让飞机一直朝旧方向修正、越修越偏）。注意这是**滑行不是刹停**：
  姿态归零 = 横向力归零，飞机保持最后的相对速度漂移，需靠遥控接手。
  首次锁定前不发任何目标帧（避免在什么都不知道的情况下告诉飞控「回水平」）；
- **质量门控 `pid_min_tags`（默认 3，取 1 等于关闭）**：参与融合的内点标签数低于
  此值时，即便 `fused.valid` 也为真，仍按视觉丢失处理（走上一条回中斜坡）。
  动机：融合只在 ≥3 个标签时启动 MAD 空间离群拒（`fusion.cpp`），1–2 个标签之间
  没有交叉校验，反光/强光/部分遮挡造成的单标签误检会直接变成指令。
  这是接口说明 §4.6「这道闸门不能省」在 PC 侧的落地。
  **显示与 CSV 不受此闸门影响** —— 否则单标签时 3D 视图会黑掉，而调试恰恰要看它。
  **外推帧（predicted）豁免**：其 `tag_count` 恒为 0，按标签数掐掉等于废掉外推；
  外推帧本来就只跑 P/D 不积积分；
- **非有限输入**：`px/py/vx/vy/platform_yaw_deg` 任一为 NaN/Inf 时整体按丢失处理
  （回中斜坡），而不是送进 PID。理由：NaN 会让 `channel()` 的限幅比较（`NaN > lim`
  恒假）全部失效，写进积分器后**永远是 NaN**（只有 `configure()` 才清），再经
  `packAngle` 的 `lround` 变成垃圾定值 —— 下发出去是满偏指令，比丢帧更坏。
  `pack_target_frame` 里另有一道 `sane()` 兜底（防将来绕过 `PidGuidance` 直接填
  `AttitudeTarget`）；
- 帧 `flags` bit0「可用」的语义是「本帧指令权威，请跟随」，**不是**「视觉当前有效」。
  回中期间仍发 可用=1 + 回中=1（bit2）。**v5 没有"按失效保护把舵机打回中位"的分支**
  （早期文档引用的 `V5.2 Control_ForceSafe` 属已不存在的版本）：发 可用=0 只是让解析端
  `APP_Guidance_Stop()`、控制交回 SBUS，再走正常姿态外环回中。
  0x03 量测帧的同一个 bit 是同一个概念，只是消费方不同：指「量测新鲜、可喂估计器」。
- 权限不由 PC 决定：飞控 AUX1 是硬授权。AUX1 低位始终 MANUAL；高位且指令新鲜才进入 AUTO；
  高位但指令失效时回到 SBUS。油门在全部状态下都只取 SBUS，不存在于视觉协议。
- 初始台架默认 roll/pitch 限幅 ±2°（界面上限 ±10°），yaw 角速度限幅 ±20°/s；
  飞控的 ±30°/±45°/s 仅是最终硬钳位。

### 频率契约

视觉外环由相机帧驱动，通常 20–30 Hz；串口线程以 50 Hz 轮询但只发送新数据。
v3 指令预算 200 ms，飞控控制环采用 1 ms 延时加本轮处理，实际约 500–1000 Hz（历史实测约 700 Hz），
在视觉帧之间保持最近目标；舵机 PWM 为 50 Hz。
飞控另设 500 ms 硬超时。PID 的 `dt` 必须使用真实帧间隔，不能把上述任一频率写死。

## 5. 维护提示

- 相机安装方式、正立方向、Platform 系轴定义变化 → 同步改 `coordinate.h` 注释与本文。
- 新图像/滤波算法加入管线 → 在 2 表格加一行，并在 `docs` 同目录更新对应章节。


## 2026-10-04：V3 会话契约更新（优先于前文 V2 静默重置说明）

默认指令改为 **0x05 V3 / 29B / payload 23B**，在 V2 载荷前增加持久化递增 `session_id:u64`。Stop/超时/静默不清除会话或序号屏障；更大会话可立即恢复 PC 重启，旧会话拒绝。V3建立后拒绝旧指令格式降级；V2不再凭静默重置序号。双方需同步升级。

发送线程同时快照载荷与提交时刻，取得I/O锁后检查200ms预算，发送剩余TTL并重算CRC；外推按实际累计时间，最多5帧且250ms。完整线格式、部署限制与验收见 [guidance_v3.md](guidance_v3.md)。
