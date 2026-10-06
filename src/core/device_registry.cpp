#include "device_registry.h"

#include <cctype>
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#ifdef _WIN32
#include <windows.h>
#endif

using namespace std;

bool is_valid_device_key(const string& key) noexcept
{
    if (key.empty() || key.size() > 32) return false;
    for (char c : key) {
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                        (c >= '0' && c <= '9') || c == '_' || c == '-';
        if (!ok) return false;
    }
    return true;
}

const CalibDevice* find_device(const vector<CalibDevice>& devices, const string& key)
{
    for (const auto& d : devices)
        if (d.key == key) return &d;
    return nullptr;
}

string device_calibration_path(const string& cal_dir, const string& key)
{
    return cal_dir + "/" + key + ".yml";
}

// ─── 逐行词法：把一行拆成 "k=v"，值内双引号可包空格（主要给 note）。
// 双引号可出现在 token 任意位置（note=... / note="..." 都支持），
// 引号内的空格与 '=' 属于值，不分割。

static void tokenizeLine(const string& line, vector<pair<string,string>>& out)
{
    const size_t n = line.size();
    size_t i = 0;
    while (i < n) {
        // 跳过 token 间空白
        while (i < n && isspace((unsigned char)line[i])) i++;
        if (i >= n) break;
        if (line[i] == '#') break;               // 行首 token 为 # → 注释

        string token;
        bool inQuote = false;
        while (i < n) {
            const char c = line[i];
            if (c == '"') {
                if (inQuote && i + 1 < n && line[i + 1] == '"') {
                    token += '"';                 // 双引号转义为一个字面引号
                    i += 2;
                } else {
                    inQuote = !inQuote;          // 包围引号不写入 token
                    i++;
                }
            } else if (isspace((unsigned char)c) && !inQuote) {
                break;                           // 引号外空白结束 token
            } else {
                token += c;
                i++;
            }
        }
        // 越过分隔空白
        while (i < n && isspace((unsigned char)line[i])) i++;

        const size_t eq = token.find('=');
        if (eq == string::npos) continue;
        string key = token.substr(0, eq);
        string val = token.substr(eq + 1);
        if (key.empty()) continue;
        out.emplace_back(move(key), move(val));
    }
}

// 数值容错：失败返回 fallback。
static int parseIntField(const string& s, int fallback)
{
    if (s.empty()) return fallback;
    for (char c : s)
        if (!isdigit((unsigned char)c) && c != '-') return fallback;
    try {
        return stoi(s);
    } catch (...) {
        return fallback;
    }
}

static void applyField(CalibDevice& d, const string& key, const string& val)
{
    if (key == "key") {
        if (is_valid_device_key(val)) d.key = val;
    } else if (key == "note") {
        d.note = val;
    } else if (key == "camera") {
        d.camera = parseIntField(val, d.camera);
    } else if (key == "width") {
        d.width = parseIntField(val, d.width);
    } else if (key == "height") {
        d.height = parseIntField(val, d.height);
    }
    // 未知字段忽略
}

vector<CalibDevice> load_devices_file(const string& path)
{
    vector<CalibDevice> devices;
    ifstream f(path);
    if (!f.is_open()) return devices;

    // key → 表内下标，重复 key 覆盖既有行（保持首次出现的顺序）。
    map<string, size_t> indexOf;

    string line;
    while (getline(f, line)) {
        vector<pair<string,string>> fields;
        tokenizeLine(line, fields);
        if (fields.empty()) continue;

        // 先找 key 决定归属行（无 key 的行跳过）
        string rowKey;
        for (const auto& kv : fields)
            if (kv.first == "key" && is_valid_device_key(kv.second)) rowKey = kv.second;
        if (rowKey.empty()) continue;

        size_t idx;
        auto it = indexOf.find(rowKey);
        if (it == indexOf.end()) {
            CalibDevice d;
            d.key = rowKey;
            idx = devices.size();
            devices.push_back(d);
            indexOf[rowKey] = idx;
        } else {
            idx = it->second;
        }
        for (const auto& kv : fields)
            applyField(devices[idx], kv.first, kv.second);
    }
    return devices;
}

// 值是否需要加引号（空格 / 井号 / 等号 / 引号）→ 始终对 note 加引号更可读。
static string quoteValue(const string& v)
{
    if (v.find_first_of(" \t#=\"") == string::npos) return v;
    string escaped = "\"";
    for (const char c : v) {
        escaped += c;
        if (c == '"') escaped += '"';
    }
    return escaped + '"';
}

bool save_devices_file(const string& path, const vector<CalibDevice>& devices)
{
    // 先写同目录临时文件，再替换正式表。写入中断时保留旧登记表。
    static std::atomic<unsigned long> serial{0};
#ifdef _WIN32
    const string temp = path + ".tmp." + to_string(GetCurrentProcessId())
        + "." + to_string(serial.fetch_add(1));
#else
    const string temp = path + ".tmp." + to_string(serial.fetch_add(1));
#endif
    ofstream f(temp);
    if (!f.is_open()) return false;

    f << "# AprilTag 设备登记表（运行期生成，可手编）。每行一台设备：\n"
         "#   key=<ASCII标识> camera=<索引> width=<宽> height=<高> note=<备注>\n";
    for (const auto& d : devices) {
        if (!is_valid_device_key(d.key)) continue;
        f << "key=" << d.key
          << " camera=" << d.camera
          << " width=" << d.width
          << " height=" << d.height;
        if (!d.note.empty())
            f << " note=" << quoteValue(d.note);
        f << "\n";
    }
    const bool written = f.good();
    f.close();
    if (!written || !f.good()) {
        std::error_code ec;
        std::filesystem::remove(temp, ec);
        return false;
    }
#ifdef _WIN32
    const bool replaced = MoveFileExA(temp.c_str(), path.c_str(),
        MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
#else
    std::error_code ec;
    std::filesystem::rename(temp, path, ec);
    const bool replaced = !ec;
#endif
    if (!replaced) {
        std::error_code ec;
        std::filesystem::remove(temp, ec);
    }
    return replaced;
}
