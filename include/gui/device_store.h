#pragma once

#include "device_registry.h"

#include <string>
#include <vector>

// 运行期设备登记表的 GUI 侧封装：把 core 的纯文件读写接到 exe 旁的
// calibration/ 目录，并在 QSettings 记住上次使用的设备 key。
// 所有函数在主线程调用（对话框/向导/主窗口），Qt-free 逻辑留在 core。

namespace device_store {

// exe 侧 calibration 目录（resolvePath），必要时创建。末尾不带分隔符。
std::string calDir();

// <calDir()>/devices.txt
std::string devicesFilePath();

// 读取登记表（缺文件 → 空表）。
std::vector<CalibDevice> load();

// 整表写回；失败返回 false。
bool save(const std::vector<CalibDevice>& devices);

// 记住 / 读取上次使用的设备 key（空串 = 无）。
void rememberLastUsed(const std::string& key);
std::string lastUsed();

} // namespace device_store
