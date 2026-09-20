#include "serial_link.h"

#ifdef _WIN32

bool SerialLink::open(const char* port, int baud) {
    h = CreateFileA(port, GENERIC_READ | GENERIC_WRITE, 0, NULL,
                    OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        const DWORD err = GetLastError();
        switch (err) {
            case ERROR_FILE_NOT_FOUND:
            case ERROR_PATH_NOT_FOUND:   last_error = "not_found";   break;
            case ERROR_ACCESS_DENIED:    last_error = "access_denied"; break;
            case ERROR_SHARING_VIOLATION:last_error = "in_use";      break;
            default:                     last_error = "open_failed"; break;
        }
        std::cerr << "[SERIAL] Cannot open " << port
                  << " (err=" << err << ")" << std::endl;
        return false;
    }

    // 读超时必须配成**立即返回**：ReadIntervalTimeout=MAXDWORD 且总超时为 0 时，
    // ReadFile 有多少取多少、没有就立刻返回 0。否则（有限 interval + 有限总超时）
    // 端口空闲时 ReadFile 会一直等到总超时（1×128+10 ≈ 138 ms）才返回 —— 这段时间
    // 调用方若还握着串口锁，就会把发送节拍和其他线程的查询一起卡住（实测：检测线程
    // 每帧的 connectedPort() 因此随机停 40 ms+，帧率直接减半；下行也从 20 Hz 掉到 7 Hz）。
    COMMTIMEOUTS to = {};
    to.ReadIntervalTimeout = MAXDWORD;
    to.ReadTotalTimeoutMultiplier = 0;
    to.ReadTotalTimeoutConstant = 0;
    SetCommTimeouts(h, &to);
    DCB dcb = {};
    dcb.DCBlength = sizeof(DCB);
    if (!GetCommState(h, &dcb)) { last_error = "config_failed"; close(); return false; }

    static const DWORD rates[] = {CBR_9600, CBR_14400, CBR_19200, CBR_38400,
                                   CBR_57600, CBR_115200, CBR_128000, CBR_256000};
    DWORD target = CBR_9600;
    for (DWORD r : rates) {
        int rate_val = 0;
        switch (r) {
            case CBR_9600:   rate_val = 9600;   break;
            case CBR_14400:  rate_val = 14400;  break;
            case CBR_19200:  rate_val = 19200;  break;
            case CBR_38400:  rate_val = 38400;  break;
            case CBR_57600:  rate_val = 57600;  break;
            case CBR_115200: rate_val = 115200; break;
            case CBR_128000: rate_val = 128000; break;
            case CBR_256000: rate_val = 256000; break;
        }
        if (rate_val == baud) { target = r; break; }
    }
    dcb.BaudRate = target;
    dcb.ByteSize = 8;
    dcb.Parity   = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    if (!SetCommState(h, &dcb)) { last_error = "config_failed"; close(); return false; }
    last_port = port;
    last_baud = baud;
    last_error.clear();
    std::cout << "[SERIAL] " << port << " " << baud << " 8N1 OK" << std::endl;
    return true;
}

int SerialLink::receive(char* buf, int max_len) {
    if (h == INVALID_HANDLE_VALUE || max_len <= 0) return 0;
    DWORD read = 0;
    if (ReadFile(h, buf, (DWORD)max_len, &read, NULL))
        return (int)read;
    return 0;
}

bool SerialLink::write(const uint8_t* data, int len) {
    if (h == INVALID_HANDLE_VALUE || len <= 0) return false;
    DWORD written = 0;
    if (!WriteFile(h, data, (DWORD)len, &written, NULL) || written != (DWORD)len)
        return false;
    return true;
}

void SerialLink::close() {
    if (h != INVALID_HANDLE_VALUE) {
        CloseHandle(h);
        h = INVALID_HANDLE_VALUE;
    }
}

#include <vector>
#include <algorithm>
#include <cctype>
#include <string>
#include <algorithm>

std::vector<std::string> list_serial_ports() {
    // Enumerate existing COM ports via QueryDosDevice instead of blindly
    // probing COM3–COM8 with blocking CreateFileA (which hangs ~200ms per
    // non-existent port).  Only genuine system COM ports are returned.
    std::vector<std::string> candidates;

    // Fallback list for systems where QueryDosDevice is unreliable
    const char* fallback[] = {"COM1","COM2","COM3","COM4","COM5","COM6","COM7","COM8"};

    char devs[16384];
    DWORD len = QueryDosDeviceA(nullptr, devs, (DWORD)sizeof(devs));
    if (len > 0 && len < sizeof(devs)) {
        // devs is a double-null-terminated list of device names
        const char* p = devs;
        while (*p) {
            std::string name(p);
            p += name.size() + 1;
            // Match "COM<digits>" (case-insensitive prefix)
            if (name.size() >= 4 && _strnicmp(name.c_str(), "COM", 3) == 0) {
                bool all_digits = true;
                for (size_t i = 3; i < name.size(); i++) {
                    if (!isdigit((unsigned char)name[i])) { all_digits = false; break; }
                }
                if (all_digits) {
                    candidates.push_back(name);
                }
            }
        }
        // Sort numerically: COM3 < COM4 < COM10 < COM11
        std::sort(candidates.begin(), candidates.end(),
            [](const std::string& a, const std::string& b) {
                int na = std::stoi(a.substr(3));
                int nb = std::stoi(b.substr(3));
                return na < nb;
            });
    } else {
        // QueryDosDevice failed — fall back to static list
        for (const char* p : fallback) candidates.push_back(p);
    }
    return candidates;
}

bool open_serial_auto(SerialLink& sl, int baud) {
    for (const auto& port : list_serial_ports()) {
        if (sl.open(port.c_str(), baud)) return true;
    }
    sl.last_error = "no_com";
    std::cerr << "[SERIAL] No COM port found. Running without wireless." << std::endl;
    return false;
}

#endif
