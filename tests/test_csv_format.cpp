#include "test_framework.h"

#include "csv_logger.h"
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>
#include <filesystem>

namespace {

std::vector<std::string> split(const std::string& s)
{
    std::vector<std::string> out;
    std::string cur;
    for (char c : s) {
        if (c == ',') { out.push_back(cur); cur.clear(); }
        else cur += c;
    }
    out.push_back(cur);
    return out;
}

} // namespace

TEST(csv_reopen_flushes_previous_session_and_recovers_after_open_failure)
{
    namespace fs = std::filesystem;
    const auto root = fs::temp_directory_path() / ("agv-csv-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(root);
    CsvLogger logger;
    CHECK(!logger.open((root / "missing" / "bad.csv").string(), "h"));
    CHECK(logger.failed());
    CHECK(logger.open((root / "first.csv").string(), "header1"));
    for (int i=0;i<50;++i) logger.write("first");
    CHECK(logger.open((root / "second.csv").string(), "header2"));
    logger.write("second");
    logger.close(); logger.close();
    std::ifstream first(root / "first.csv"), second(root / "second.csv");
    std::string line; int count = 0;
    while (std::getline(first,line)) ++count;
    CHECK(count == 51);
    CHECK(bool(std::getline(second,line)) && line == "header2");
    CHECK(bool(std::getline(second,line)) && line == "second");
    CHECK(!std::getline(second,line));
    first.close(); second.close();
    fs::remove_all(root);
}

// 表头列数必须与对应行格式化列数一致 —— 否则解析端会错位。
TEST(csv_header_matches_row_width)
{
    CHECK(split(frame_csv_header()).size() == split(format_frame_row(FrameLog{})).size());
    CHECK(split(tag_csv_header()).size()   == split(format_tag_row(TagLog{})).size());
    CHECK(split(frame_csv_header()).size() == 60u);
    CHECK(split(tag_csv_header()).size()   == 21u);
}

// 满帧：无空字段，字段值落在正确列位。
TEST(csv_frame_row_values)
{
    FrameLog f;
    f.timestamp_ms = 12345; f.frame_id = 7; f.dt_ms = 50.0;
    f.pose_ok = true; f.predicted = false; f.fading = false;
    f.guidance_tag_ok = true; f.reacquiring = false;
    f.reject_code = 0; f.tags_detected = 4; f.tags_inliers = 3; f.total_area = 1234.5;
    f.warmup = 2; f.lost_count = 0;
    f.has_raw = true;   f.raw_t = {1, 2, 3};   f.raw_q = {1, 0, 0, 0};
    f.has_fused = true; f.fused_t = {1.1, 2.1, 3.1}; f.fused_q = {1, 0, 0, 0};
    f.fused_euler_deg = {1, 2, 3}; f.fused_yaw_board_deg = 4.5; f.fused_distance_m = 1.5;
    f.vel_cam = {0.1, 0.2, 0.3}; f.vel_body = {1.0, 2.0, 3.0}; f.vel_clamped = true;
    f.pid_enabled = true; f.pid_target = {5, 6, 7};
    f.send_guidance = true; f.send_guidance_cmd = {5, 6, 7}; f.send_flags = 5;
    f.send_seq = 42; f.guidance_session = 1234567890123ULL;
    f.tx_seq = 41; f.tx_ok = 1;
    f.max_rpe_px=0.75;f.area_score=55;f.time_source=1;
    f.packet_submitted=true;f.packet_status=0xC187;
    f.sample_time_ms=1234567890123ULL;f.receive_time_ms=1234567890124ULL;

    auto c = split(format_frame_row(f));
    CHECK(c.size() == 60u);
    CHECK(c[0] == "12345");
    CHECK(c[1] == "7");
    CHECK(c[3] == "1");    // pose_ok
    CHECK(c[6] == "1");    // guidance_tag_ok
    CHECK(c[7] == "0");    // reacquiring
    CHECK(c[8] == "0");    // reject_code
    CHECK(c[9] == "4");    // tags_detected
    CHECK(c[10] == "3");   // tags_inliers
    CHECK(c[14] == "1.000000");   // raw_t_x
    CHECK(c[21] == "1.100000");   // fused_t_x
    CHECK(c[39] == "1");   // vel_clamped
    CHECK(c[40] == "1");   // pid_enabled
    CHECK(c[44] == "1");   // send_guidance
    CHECK(c[48] == "5");   // send_flags (bit0 usable + bit2 fading)
    CHECK(c[49] == "42");  // send_seq
    CHECK(c[50] == "41");  // tx_seq
    CHECK(c[51] == "1");
    CHECK(c[52] == "1234567890123");   // guidance_session
    CHECK(c[53]=="1" && c[54]=="49543");
    CHECK(c[55]=="1234567890123" && c[56]=="1234567890124");
    CHECK(c[57]=="0.750000" && c[58]=="55.000000" && c[59]=="1");
    for (const auto& v : c) CHECK(!v.empty());
}

// 无位姿帧：raw/fused 段（列 14..32）必须为空字段，但列数不变。
TEST(csv_frame_row_blanks_when_no_pose)
{
    FrameLog f;
    f.timestamp_ms = 1; f.frame_id = 1; f.reject_code = 1;   // REJ_NO_DETECTIONS
    auto c = split(format_frame_row(f));
    CHECK(c.size() == 60u);
    for (int i = 14; i <= 32; i++) CHECK(c[i].empty());
    CHECK(!c[33].empty());   // vel_cam_x 仍有值（0.000000）
    CHECK(c[8] == "1");      // reject_code
}

// 被拒标签：未知 ID 无位姿 ⇒ tvec/q 段留空；RPE 拒有位姿 ⇒ 填满。
TEST(csv_tag_row_status_and_pose)
{
    TagLog t;
    t.timestamp_ms = 9; t.frame_id = 3; t.tag_id = 11; t.area_px = 500.0; t.rpe = 4.2;
    t.status = TAG_UNKNOWN;
    for (int i = 0; i < 8; i++) t.corners[i] = (float)i;
    t.has_pose = false;
    auto c = split(format_tag_row(t));
    CHECK(c.size() == 21u);
    CHECK(c[5] == "1");          // status = unknown
    CHECK(c[6] == "0.000000");   // corner
    CHECK(c[14].empty());        // tvec_x empty (no pose)
    CHECK(c[20].empty());        // q_z empty

    t.has_pose = true; t.tvec = {1, 2, 3}; t.q = {1, 0, 0, 0};
    auto c2 = split(format_tag_row(t));
    CHECK(c2[14] == "1.000000");
    CHECK(c2[20] == "0.000000");
    for (const auto& v : c2) CHECK(!v.empty());
}

TEST(csv_close_drains_pending_rows)
{
    const std::string path = "_agv_test_csv_async.csv";
    CsvLogger logger;
    CHECK(logger.open(path, "header"));
    for (int i = 0; i < 200; ++i)
        logger.write("row_" + std::to_string(i));
    logger.close();
    std::ifstream in(path);
    std::string line;
    int count = 0;
    while (std::getline(in, line)) {
        if (count == 0) CHECK(line == "header");
        else CHECK(line == "row_" + std::to_string(count - 1));
        ++count;
    }
    CHECK(count == 201);
    std::remove(path.c_str());
}
