#include "device_registry.h"
#include "test_framework.h"

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace {

std::string tmpPath(const char* name)
{
    return std::string("_agv_test_") + name;
}

void writeTmp(const std::string& path, const std::string& content)
{
    std::ofstream f(path);
    f << content;
    f.close();
}

} // namespace

TEST(device_key_validation)
{
    CHECK(is_valid_device_key("computer_front"));
    CHECK(is_valid_device_key("a"));
    CHECK(is_valid_device_key("cam_0-2"));
    CHECK(!is_valid_device_key(""));
    CHECK(!is_valid_device_key("has space"));
    CHECK(!is_valid_device_key("a/b"));
    CHECK(!is_valid_device_key("中文键"));
    CHECK(!is_valid_device_key(std::string(40, 'x')));
}

TEST(device_registry_parse_basic)
{
    const std::string p = tmpPath("dev_a.txt");
    writeTmp(p,
        "# 注释行\n"
        "key=computer_front camera=0 width=640 height=480 note=\"笔记本 前置\"\n"
        "key=project_wireless camera=1 width=1280 height=720\n"
        "garbage line without key\n");

    auto devs = load_devices_file(p);
    CHECK(devs.size() == 2);
    CHECK(devs[0].key == "computer_front");
    CHECK(devs[0].camera == 0);
    CHECK(devs[0].width == 640);
    CHECK(devs[0].height == 480);
    CHECK(devs[0].note == "笔记本 前置");          // 引号内空格保留
    CHECK(devs[1].key == "project_wireless");
    CHECK(devs[1].camera == 1);
    CHECK(devs[1].width == 1280 && devs[1].height == 720);
    CHECK(devs[1].note.empty());
    std::remove(p.c_str());
}

TEST(device_registry_duplicate_key_last_wins)
{
    const std::string p = tmpPath("dev_dup.txt");
    writeTmp(p,
        "key=cam camera=0\n"
        "key=cam camera=3 width=800 height=600\n");
    auto devs = load_devices_file(p);
    CHECK(devs.size() == 1);
    CHECK(devs[0].camera == 3);
    CHECK(devs[0].width == 800 && devs[0].height == 600);
    std::remove(p.c_str());
}

TEST(device_registry_defaults_and_bad_field)
{
    const std::string p = tmpPath("dev_def.txt");
    writeTmp(p, "key=bare\n");                     // 其它字段用默认
    auto devs = load_devices_file(p);
    CHECK(devs.size() == 1);
    CHECK(devs[0].camera == -1);                   // 未绑定
    CHECK(devs[0].width == 0 && devs[0].height == 0);
    std::remove(p.c_str());
}

TEST(device_registry_save_roundtrip)
{
    const std::string p = tmpPath("dev_rt.txt");
    std::vector<CalibDevice> in;
    in.push_back({"computer_front", "笔记本 \"前置\"", 0, 640, 480});
    in.push_back({"project_wireless", "", 1, 1280, 720});
    CHECK(save_devices_file(p, in));

    auto out = load_devices_file(p);
    CHECK(out.size() == 2);
    CHECK(out[0].key == in[0].key);
    CHECK(out[0].camera == in[0].camera);
    CHECK(out[0].width == in[0].width && out[0].height == in[0].height);
    CHECK(out[0].note == in[0].note);
    CHECK(out[1].note.empty());
    std::remove(p.c_str());
}

TEST(device_registry_missing_file_returns_empty)
{
    CHECK(load_devices_file(tmpPath("does_not_exist.txt")).empty());
}

TEST(device_calibration_path_helper)
{
    CHECK(device_calibration_path("calibration", "computer_front") ==
          "calibration/computer_front.yml");
    const CalibDevice* found = find_device(
        std::vector<CalibDevice>{{"a", "", 0, 0, 0}, {"b", "", 1, 0, 0}}, "b");
    CHECK(found && found->camera == 1);
    CHECK(!find_device(std::vector<CalibDevice>{{"a", "", 0, 0, 0}}, "zzz"));
}
