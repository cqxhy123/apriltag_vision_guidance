#include "serial_link.h"
#include <chrono>
#include <algorithm>

#ifdef _WIN32

bool SerialLink::open(const char* port, int baud) {
    close();   // 幂等：必须先关旧句柄。否则覆盖 h 会泄漏句柄，且该端口一直被本进程占着
               // （掉线/重连路径下 h 可能仍是有效值，直接 CreateFile 既失败又泄漏）
    // Win32 的 COM10 及以上不能用裸 "COM10" 打开；统一使用设备路径，
    // UI 和重连缓存仍保留用户熟悉的 "COM10" 名称。
    const std::string device_path = std::string("\\\\.\\") + port;
    h = CreateFileA(device_path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, NULL,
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
    // 写侧相反：必须给总超时。WriteTotalTimeout* 为 0 = **无限等待**，端口挂住
    // （对端不取数据、缓冲区写满）时 WriteFile 会永久阻塞，进而让
    // FixedRateTransmitter::stop() 的 join() 不返回 —— 而 stop 是从 GUI 用
    // BlockingQueued 调的，界面会直接卡死。
    COMMTIMEOUTS to = {};
    to.ReadIntervalTimeout = MAXDWORD;
    to.ReadTotalTimeoutMultiplier = 0;
    to.ReadTotalTimeoutConstant = 0;
    to.WriteTotalTimeoutMultiplier = 0;
    to.WriteTotalTimeoutConstant = 200;   // 写最多等 200ms，超时按写失败走重连
    if (!SetCommTimeouts(h, &to)) { last_error = "config_failed"; close(); return false; }
    DCB dcb = {};
    dcb.DCBlength = sizeof(DCB);
    if (!GetCommState(h, &dcb)) { last_error = "config_failed"; close(); return false; }

    // BaudRate 直接用请求值：CBR_* 常量本身就等于数值（CBR_57600 == 57600），
    // 原来那张映射表唯一的效果是「不在表里就静默退回 9600」，而界面与日志按请求值
    // 显示 → 用户以为 57600、实际跑 9600（手改 QSettings 就能触发）。
    dcb.BaudRate = (DWORD)baud;
    dcb.ByteSize = 8;
    dcb.Parity   = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    // 二进制透传必须显式关闭流控/字节过滤；驱动可能沿用串口助手的旧设置。
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_DISABLE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fTXContinueOnXoff = TRUE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fErrorChar = FALSE;
    dcb.fNull = FALSE;
    dcb.fRtsControl = RTS_CONTROL_DISABLE;
    dcb.fAbortOnError = FALSE;
    if (!SetCommState(h, &dcb)) { last_error = "config_failed"; close(); return false; }
    last_port = port;
    last_baud = baud;
    last_error.clear();
    read_fail_count_ = 0;
    std::cout << "[SERIAL] " << port << " " << baud << " 8N1 OK" << std::endl;
    return true;
}

int SerialLink::receive(char* buf, int max_len) {
    if (h == INVALID_HANDLE_VALUE || max_len <= 0) return 0;
    DWORD read = 0;
    if (ReadFile(h, buf, (DWORD)max_len, &read, NULL)) {
        read_fail_count_ = 0;
        return (int)read;
    }
    // 读失败 = 链路出事。**不猜具体错误码**：非阻塞读配置下，健康端口只会成功返回
    // 0 字节、不会报错；而拔线时驱动返回的码因芯片/驱动而异（实测常见的就有
    // ERROR_SEM_TIMEOUT / ERROR_GEN_FAILURE / ERROR_NOT_READY /
    // ERROR_DEVICE_NOT_CONNECTED / ERROR_OPERATION_ABORTED —— 白名单一定会漏）。
    // 连续 3 次才判死，滤掉线路噪声引起的偶发错误；判死后关句柄，让上层走自动重连
    // （否则拔线后在"没在发帧"时界面会一直显示「已连接」）。
    if (++read_fail_count_ >= 3) {
        last_error = "device_lost";
        close();
    }
    return 0;
}

bool SerialLink::write(const uint8_t* data, int len, int timeout_ms) {
    if (h == INVALID_HANDLE_VALUE || len <= 0) return false;
    // 驱动缓冲接近满时 WriteFile 可能只写一部分：把剩余字节补完，别让对端收到
    // 截断帧（截断帧只能靠 0xAA55 重扫恢复，等于白丢一帧）。
    int sent = 0;
    const auto deadline = std::chrono::steady_clock::now()
        + std::chrono::milliseconds(std::clamp(timeout_ms, 0, 200));
    while (sent < len) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remaining <= 0) {
            last_error = "write_failed";
            PurgeComm(h, PURGE_TXABORT | PURGE_TXCLEAR);
            return false;
        }
        COMMTIMEOUTS to = {};
        to.ReadIntervalTimeout = MAXDWORD;
        to.WriteTotalTimeoutConstant = static_cast<DWORD>(remaining);
        if (!SetCommTimeouts(h, &to)) {
            last_error = "write_failed";
            PurgeComm(h, PURGE_TXABORT | PURGE_TXCLEAR);
            return false;
        }
        DWORD written = 0;
        if (!WriteFile(h, data + sent, (DWORD)(len - sent), &written, NULL))
        {
            last_error = "write_failed";
            PurgeComm(h, PURGE_TXABORT | PURGE_TXCLEAR); // 清掉失败帧的待发尾部
            return false;
        }
        if (written == 0) {
            last_error = "write_failed";
            PurgeComm(h, PURGE_TXABORT | PURGE_TXCLEAR);
            return false;
        }
        sent += (int)written;
    }
    last_error.clear();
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
std::vector<std::string> list_serial_ports() {
    // Enumerate existing COM ports via QueryDosDevice instead of blindly
    // probing COM3–COM8 with blocking CreateFileA (which hangs ~200ms per
    // non-existent port).  Only genuine system COM ports are returned.
    std::vector<std::string> candidates;

    // 设备多时扩容；枚举失败返回空，不能把猜测的 COM1..8 显示为已检测设备。
    std::vector<char> devs(16384);
    DWORD len = 0;
    for (;;) {
        len = QueryDosDeviceA(nullptr, devs.data(), static_cast<DWORD>(devs.size()));
        if (len > 0) break;
        if (GetLastError() != ERROR_INSUFFICIENT_BUFFER || devs.size() >= 1024 * 1024)
            return candidates;
        devs.resize(devs.size() * 2);
    }
    if (len <= devs.size()) {
        // devs is a double-null-terminated list of device names
        const char* p = devs.data();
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
                // 按十进制数字比较，无整数转换溢出；兼容带前导零的名称。
                auto digits = [](const std::string& s) {
                    const auto first = s.find_first_not_of('0', 3);
                    return first == std::string::npos ? std::string("0") : s.substr(first);
                };
                const auto na = digits(a), nb = digits(b);
                if (na.size() != nb.size()) return na.size() < nb.size();
                return na != nb ? na < nb : a < b;
            });
    }
    return candidates;
}

bool open_serial_auto(SerialLink& sl, int baud) {
    const auto ports = list_serial_ports();
    for (const auto& port : ports) {
        if (sl.open(port.c_str(), baud)) return true;
    }
    sl.last_error = ports.empty() ? "no_com" : "all_ports_unavailable";
    std::cerr << "[SERIAL] No usable COM port. Running without wireless." << std::endl;
    return false;
}

#endif
