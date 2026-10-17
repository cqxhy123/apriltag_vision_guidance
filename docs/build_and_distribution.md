# 源码构建与打包

## 构建环境

Windows x64、Visual Studio 2022（MSVC）、CMake ≥ 3.21、Qt 6.8.2、OpenCV ≥ 4.5、AprilTag3 ≥ 3.4。依赖需使用兼容的 MSVC 构建版本。

| 依赖 | 用途 |
|---|---|
| Qt Widgets / OpenGLWidgets | 界面和三维显示 |
| OpenCV | 摄像头采集、标定和图像处理 |
| AprilTag3 | 标签识别 |
| MSVC / CMake | 编译和构建 |
| Inno Setup 6（可选） | 生成安装包 |

在项目根目录打开 **Visual Studio 2022 开发者命令提示符**，将下列占位符替换为本机路径：

```text
cmake -S . -B build_qt -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=<Qt>/msvc2022_64 -DOpenCV_DIR=<OpenCV>/build/x64/vc16/lib -DAPRILTAG3_ROOT=<AprilTag3-install>
cmake --build build_qt --config Release
```

程序位于 `build_qt/Release/apriltag_vision_guidance.exe`。构建会复制 `config/`；运行时还需要 Qt/OpenCV 动态库及 Qt 插件。AprilTag3 若采用动态链接，也需提供对应 DLL。需要反复构建时，可在本机创建不入库的 `CMakeUserPresets.json`，继承仓库中的 Windows preset，并填写依赖路径。

## 测试

```text
cmake --build build_qt --config Release --target agv_core_tests agv_serial_tests
ctest --test-dir build_qt -C Release --output-on-failure
```

## 分发

在 **Visual Studio Developer Prompt** 中运行 `scripts\package.bat`。产物位于 `packaged/`：便携版 ZIP；安装了 Inno Setup 6 时还会生成安装包。将完整便携版或安装包交给使用者，不要只发送 `.exe`。

若交付源码，提供仓库中的源码、配置、资源、CMake 文件与脚本；接收方自行安装构建依赖并设置本机路径。`CMakeUserPresets.json`、`calibration/devices.txt` 和摄像头标定 `.yml` 都与具体电脑或设备绑定，不作为通用文件分发。接收方首次运行时在设备选择器中建立并标定自己的摄像头。

`backup/` 是本机历史备份，不参与构建、不提交到仓库，也不放入 Release。`build_qt/`、测试日志和 `packaged/` 中的生成产物同样不属于源码交付内容。

便携版升级和数据保留方法见[数据记录与备份](data_and_logs.md)。
