#include "flight_channels.h"
#include "test_framework.h"

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace {

std::string writeTempFile(const char* name, const std::string& content)
{
    std::string path = std::string("_agv_test_") + name;
    std::ofstream f(path);
    f << content;
    f.close();
    return path;
}

void removeTempFile(const std::string& path) { std::remove(path.c_str()); }

} // namespace

TEST(read_flight_channels_basic)
{
    std::string path = writeTempFile("ch.txt",
        "# comment\n"
        "dist 距离 m 2 1 1\n"
        "conf 置信度 % 0 1 1\n"
        "this line is bad\n"
        "x X m 2 0 0\n"
        "z Z m 9 0 1   # decimals clamps to 4\n");

    std::vector<FlightChannel> ch;
    CHECK(read_flight_channels(path, ch));
    CHECK(ch.size() == 4);               // bad line skipped

    CHECK(ch[0].key == "dist" && ch[0].label == "距离" && ch[0].unit == "m");
    CHECK(ch[0].decimals == 2);
    CHECK(ch[0].hero == true && ch[0].enabled == true);

    CHECK(ch[1].key == "conf" && ch[1].unit == "%");
    CHECK(ch[1].hero == true && ch[1].decimals == 0);

    CHECK(ch[2].key == "x" && ch[2].enabled == false);   // disabled kept

    CHECK(ch[3].key == "z" && ch[3].enabled == true);
    CHECK(ch[3].decimals == 4);          // clamped from 9

    removeTempFile(path);
}

TEST(read_flight_channels_missing_file)
{
    std::vector<FlightChannel> ch;
    CHECK(!read_flight_channels("_agv_test_no_channels.txt", ch));
}

TEST(read_flight_channels_only_invalid_returns_false)
{
    std::string path = writeTempFile("chbad.txt", "not enough fields\n");
    std::vector<FlightChannel> ch;
    CHECK(!read_flight_channels(path, ch));
    removeTempFile(path);
}
