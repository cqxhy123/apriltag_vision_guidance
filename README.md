# AprilTag 视觉制导

Windows 地面站程序。通过摄像头或视频识别 AprilTag，显示相对位置、姿态和视觉制导输出。提供**调试模式**和**飞行模式**；飞行模式只显示实时监控。

![Windows x64](https://img.shields.io/badge/Windows-x64-0078D4?logo=windows&logoColor=white)
![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![Qt 6.8.2](https://img.shields.io/badge/Qt-6.8.2-41CD52?logo=qt&logoColor=white)
![OpenCV ≥4.5](https://img.shields.io/badge/OpenCV-%E2%89%A54.5-5C3EE8?logo=opencv&logoColor=white)
![AprilTag3 ≥3.4](https://img.shields.io/badge/AprilTag3-%E2%89%A53.4-1B72E8)
![CMake ≥3.21](https://img.shields.io/badge/CMake-%E2%89%A53.21-064F8C?logo=cmake&logoColor=white)

## 获取与安装

- **直接使用程序**：从 [Releases](https://github.com/cqxhy123/apriltag_vision_guidance/releases/latest) 下载便携版 ZIP 并完整解压。不要只复制 `.exe`。
- **使用源码**：按[源码构建与打包说明](docs/build_and_distribution.md)安装依赖并编译。
- 首次使用摄像头时，需要登记设备并选用与该摄像头匹配的标定文件；可以现场标定，也可以导入已有标定文件。设备记录和标定文件保存在程序旁的 `calibration/` 目录。

源码构建需要 **MSVC 2022、Qt 6.8.2（Widgets / OpenGLWidgets）、OpenCV ≥ 4.5、AprilTag3 ≥ 3.4 和 CMake ≥ 3.21**。Release 的便携版已包含所需运行库，无需另装这些开发依赖。

## 首次使用

1. 连接摄像头或无线图传接收器，启动程序。
2. 点击顶部**开始**。已有匹配标定时，选择设备并点**使用此设备**；首次使用可点**新建设备…**，选择摄像头和工作分辨率，或点**导入已有标定文件…**（导入成功后会开始检测）。
3. 新建设备后按提示标定：让棋盘格从不同位置和角度进入画面，出现绿色“棋盘格已检测”提示时点**捕获**；也可点预览画面后按空格。采集足够图像后点**开始标定计算**，完成后点**使用此标定**，程序随即开始检测。采集过程中如需修改参数，先点**重新采集**。
4. 点击顶部**停止**结束检测。

也可以从**文件 → 打开视频**选择录像及对应的设备标定。重新标定前先停止检测。更换摄像头后应重新标定，不要直接沿用另一台摄像头的标定文件。

## 界面与参数

| 区域 | 用途 |
|---|---|
| 调试模式 | 左侧**参数 / 串口**，底部实时视频和三维视图 |
| 飞行模式 | 三维视图、视频画中画和任务概览；只用于实时监控 |

点击顶部模式按钮切换。飞行模式顶部显示检测状态、处理 FPS、相机来源及采集帧率、串口状态和 TX；相机详细参数及 LAT 留在调试模式。程序启动时加 `--flight` 可直接进入飞行模式。

参数在**调试模式 → 参数**中修改，修改后点击**应用**。运行中可调整制导参数；摄像头、检测和串口连接设置从下次开始检测时生效。CSV 日志默认开启，每次检测在程序旁的 `output/csv/` 生成逐帧和逐标签记录；可通过**设置 → CSV 日志**关闭。下次开始检测时会清理超过 30 天的旧 CSV。

## 连接飞控

1. 保持遥控器 **AUX1 为 MANUAL**，在调试模式的参数页勾选**启用飞控下行**，选择正确的 COM 口，点击**应用**。
2. 开始检测，确认顶部串口状态显示已连接；按需启用**视觉制导**并点击**应用**。
3. 在台架上核对方向、输出幅度和飞控状态后，再将 AUX1 切到 AUTO。异常时切回 MANUAL。

**启用飞控下行**只负责建立串口链路；**启用视觉制导**才允许在可靠锁定后发送目标角指令，两者都开启才会下发制导。串口链路固定为 **115200 8N1**，需要支持 V3 视觉指令的飞控程序。飞控下行开关每次启动默认关闭；程序不发送油门或模式指令，油门始终由遥控器控制。

## 更多资料

- [源码构建与打包](docs/build_and_distribution.md)
- [参数说明](docs/ui_parameters.md)
- [坐标系与处理流程](docs/coordinate_and_pipeline.md)
- [飞控 V3 接口](docs/guidance_v3.md)

北航水面飞行器项目内部使用。
