#include "device_store.h"

#include "platform_utils.h"

#include <QSettings>

#include <filesystem>
#include <string>

namespace fs = std::filesystem;

namespace device_store {

std::string calDir()
{
    // 运行期数据：只认 exe 旁（不回退 CWD），否则标定文件会分裂到源目录/ build 根。
    std::string dir = resolveRuntimePath("calibration");
    std::error_code ec;
    fs::create_directories(dir, ec);
    return dir;
}

std::string devicesFilePath()
{
    return calDir() + "/devices.txt";
}

std::vector<CalibDevice> load()
{
    return load_devices_file(devicesFilePath());
}

bool save(const std::vector<CalibDevice>& devices)
{
    return save_devices_file(devicesFilePath(), devices);
}

void rememberLastUsed(const std::string& key)
{
    QSettings s;
    s.setValue("device/lastKey", QString::fromStdString(key));
    s.sync();
}

std::string lastUsed()
{
    QSettings s;
    return s.value("device/lastKey").toString().toStdString();
}

} // namespace device_store
