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
- 每台电脑、每个摄像头首次使用时，都需要建立设备登记并完成标定。标定数据保存在程序旁的 `calibration/` 目录。

源码构建需要 **MSVC 2022、Qt 6.8.2（Widgets / OpenGLWidgets）、OpenCV ≥ 4.5、AprilTag3 ≥ 3.4 和 CMake ≥ 3.21**。便携版或安装包已包含所需运行库，无需另装这些开发依赖。

## 首次使用

1. 连接摄像头或无线图传接收器，启动程序。
2. 点击顶部**开始**。在设备选择器中选已有设备；首次使用点**新建设备…**，选择摄像头和工作分辨率。
3. 按提示标定：让棋盘格从不同位置和角度进入画面，网格变绿时点**捕获**；也可点预览画面后按空格。采集开始后如需修改设备或棋盘格参数，点**重新采集**。
4. 选择已标定设备后开始检测。点击**停止**结束。

也可以从**文件 → 打开视频**选择录像及对应的设备标定。重新标定前先停止检测。更换摄像头后应重新标定，不要直接沿用另一台摄像头的标定文件。

## 界面与参数

| 区域 | 用途 |
|---|---|
| 调试模式 | 左侧**参数 / 串口**，底部实时视频和三维视图 |
| 飞行模式 | 三维视图、视频画中画和任务概览；只用于实时监控 |

点击顶部模式按钮切换。飞行模式顶部显示检测状态、处理 FPS、相机来源及采集帧率、串口状态和 TX；相机详细参数及 LAT 留在调试模式。程序启动时加 `--flight` 可直接进入飞行模式。

参数在**调试模式 → 参数**中修改，修改后点击**应用**。运行中可调整制导参数；摄像头、检测和串口连接设置从下次开始检测时生效。**设置 → CSV 日志**控制是否记录数据，日志保存在程序旁的 `output/csv/`。

## 连接飞控

1. 保持遥控器 **AUX1 为 MANUAL**，在调试模式的参数页勾选**启用飞控下行**，选择正确的 COM 口，点击**应用**。
2. 开始检测，确认顶部串口状态显示已连接；按需启用**视觉制导**并点击**应用**。
3. 在台架上核对方向、输出幅度和飞控状态后，再将 AUX1 切到 AUTO。异常时切回 MANUAL。

串口链路固定为 **115200 8N1**，需要支持 V3 视觉指令的飞控程序。飞控下行开关每次启动默认关闭；程序不发送油门或模式指令，油门始终由遥控器控制。

## 画面卡顿时

切到调试模式，顶部 **CAM** 显示实际分辨率、采集后端和采集帧率；**FPS** 是识别处理帧率；**LAT** 的主数值是由 FPS 换算的处理帧间隔，旁边的“处理”是单帧计算耗时，鼠标悬停可查看分项。LAT 不是图像到飞控的端到端延迟，FPS 也不等于画面的实际刷新率。

- **采集帧率低**：检查图传信号、采集卡供电、USB 接口和设备工作分辨率。
- **采集正常，识别 FPS 低**：查看 LAT 分项，并检查分辨率和检测参数。
- **两者都正常，画面仍不流畅**：用其他播放器查看同一图传，判断卡顿是否来自图传画面本身。

## 更多资料

- [源码构建与打包](docs/build_and_distribution.md)
- [参数说明](docs/ui_parameters.md)
- [坐标系与处理流程](docs/coordinate_and_pipeline.md)
- [飞控 V3 接口](docs/guidance_v3.md)

北航水面飞行器项目内部使用。
