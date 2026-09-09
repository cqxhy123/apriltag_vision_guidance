#include "device_store.h"

#include "platform_utils.h"

#include <QSettings>

#include <filesystem>
#include <string>

namespace fs = std::filesystem;

namespace device_store {

std::string calDir()
{
    std::string dir = resolvePath("calibration");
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
