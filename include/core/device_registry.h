#pragma once

#include <string>
#include <vector>

// ─── 设备登记表（运行期，Qt-free，可进 core 单测）────────────────────
// 一台逻辑相机 = key + 备注 + 绑定的摄像头索引 + 工作分辨率。
// 标定内参绑定分辨率：detection / 标定两端都按登记的 width×height 工作，
// 因此「摄像头↔标定文件」的对应关系落在这张表里，而非 OpenCV 索引文件名。
//
// 文件格式（calibration/devices.txt，行序无关）：
//   # 注释
//   key=computer_front camera=0 width=640 height=480 note="笔记本前置"
// note 含空格时可加双引号；缺少 key 的行忽略；重复 key 后者覆盖前者。

struct CalibDevice
{
    std::string key;     // ASCII 稳定标识（[A-Za-z0-9_-]），也是 <key>.yml 文件名基名
    std::string note;    // 中文备注，界面显示（可空）
    int  camera = -1;    // 绑定的 OpenCV 摄像头索引；-1 = 尚未绑定
    int  width  = 0;     // 工作分辨率；0 = 相机原生
    int  height = 0;
};

// 读取登记表（文件缺失/为空 → 空表；坏行跳过）。
std::vector<CalibDevice> load_devices_file(const std::string& path);

// 整表写回（覆盖）。I/O 失败返回 false。
bool save_devices_file(const std::string& path, const std::vector<CalibDevice>& devices);

// key 合法性：[A-Za-z0-9_-]，长度 1..32，可安全用作 <key>.yml 文件名。
bool is_valid_device_key(const std::string& key) noexcept;

// 线性查找；找不到返回 nullptr。
const CalibDevice* find_device(const std::vector<CalibDevice>& devices,
                               const std::string& key);

// <cal_dir>/<key>.yml
std::string device_calibration_path(const std::string& cal_dir, const std::string& key);
