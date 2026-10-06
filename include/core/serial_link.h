#pragma once

#include <iostream>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

struct SerialLink {
#ifdef _WIN32
    HANDLE h = INVALID_HANDLE_VALUE;

    bool open(const char* port, int baud = 9600);
    bool isOpen() const { return h != INVALID_HANDLE_VALUE; }
    int  receive(char* buf, int max_len);
    bool write(const uint8_t* data, int len);  // true = all bytes written
    void close();
    ~SerialLink() { close(); }

    // Saved for reconnect
    std::string last_port;
    int         last_baud = 9600;
    // 连续读失败计数（判"设备拔了"用，见 receive()）
    int         read_fail_count_ = 0;
    // Machine-readable reason of the last failed open(); empty on success.
    // Codes: no_com / all_ports_unavailable / not_found / access_denied /
    //        in_use / open_failed / config_failed / device_lost
    std::string last_error;
#else
    bool open(const char*) { return false; }
    bool isOpen() const { return false; }
    int  receive(char*, int) { return 0; }
    bool write(const uint8_t*, int) { return false; }
    void close() {}
    std::string last_port;
    int         last_baud = 9600;
    std::string last_error;
#endif
};

// 枚举系统现有串口，按编号升序（如 {"COM3","COM5","COM10"}）。Win32 走
// QueryDosDevice（不盲目试 CreateFileA，后者对不存在的端口每次阻塞 ~200ms）。
// GUI 的端口下拉用它，别再各写一份枚举。
std::vector<std::string> list_serial_ports();

// 依次尝试 list_serial_ports() 里的端口，第一个打开成功即返回。
bool open_serial_auto(SerialLink& sl, int baud = 9600);
