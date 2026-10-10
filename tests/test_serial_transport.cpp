// 真实串口/发送器源码 + Win32 I/O 桩；不依赖串口硬件。
#include <windows.h>
#include "transmit_thread.h"
#include <algorithm>
#include <deque>
#include <vector>

namespace {
std::mutex fakeMutex;
DCB configured{};
COMMTIMEOUTS timeouts{};
std::vector<uint8_t> writtenBytes;
std::deque<uint8_t> incoming;
bool readFails = false;
int writeLimit = 1000, writeDelayMs = 0, failWriteAfter = -1, writeCalls = 0, purges = 0;
int failures = 0, checks = 0;
void check(bool ok, const char* message) {
    ++checks;
    if (!ok) { ++failures; std::cerr << "FAIL: " << message << '\n'; }
}
HANDLE fakeCreateFileA(LPCSTR, DWORD, DWORD, LPSECURITY_ATTRIBUTES, DWORD, DWORD, HANDLE) {
    return reinterpret_cast<HANDLE>(uintptr_t(1));
}
BOOL fakeCloseHandle(HANDLE) { return TRUE; }
BOOL fakeSetCommTimeouts(HANDLE, LPCOMMTIMEOUTS t) {
    std::lock_guard<std::mutex> lock(fakeMutex); timeouts = *t; return TRUE;
}
BOOL fakeGetCommState(HANDLE, LPDCB d) {
    d->fBinary = FALSE; d->fParity = TRUE;
    d->fOutxCtsFlow = TRUE; d->fOutxDsrFlow = TRUE;
    d->fDtrControl = DTR_CONTROL_HANDSHAKE; d->fRtsControl = RTS_CONTROL_HANDSHAKE;
    d->fDsrSensitivity = TRUE; d->fOutX = TRUE; d->fInX = TRUE;
    d->fNull = TRUE; d->fErrorChar = TRUE; d->fAbortOnError = TRUE;
    return TRUE;
}
BOOL fakeSetCommState(HANDLE, LPDCB d) { configured = *d; return TRUE; }
BOOL fakeReadFile(HANDLE, LPVOID out, DWORD size, LPDWORD n, LPOVERLAPPED) {
    std::lock_guard<std::mutex> lock(fakeMutex);
    *n = 0;
    if (readFails) return FALSE;
    while (*n < size && !incoming.empty()) {
        static_cast<uint8_t*>(out)[(*n)++] = incoming.front(); incoming.pop_front();
    }
    return TRUE;
}
BOOL fakeWriteFile(HANDLE, LPCVOID bytes, DWORD size, LPDWORD n, LPOVERLAPPED) {
    int delay;
    {
        std::lock_guard<std::mutex> lock(fakeMutex);
        ++writeCalls; *n = 0;
        if (failWriteAfter >= 0 && writeCalls > failWriteAfter) return FALSE;
        delay = std::min(writeDelayMs, static_cast<int>(timeouts.WriteTotalTimeoutConstant));
        if (delay < writeDelayMs) { *n = 0; }
        else {
            *n = std::min(size, static_cast<DWORD>(writeLimit));
            const auto* p = static_cast<const uint8_t*>(bytes);
            writtenBytes.insert(writtenBytes.end(), p, p + *n);
        }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(delay));
    return TRUE;
}
BOOL fakePurgeComm(HANDLE, DWORD flags) {
    std::lock_guard<std::mutex> lock(fakeMutex);
    if ((flags & (PURGE_TXABORT | PURGE_TXCLEAR)) == (PURGE_TXABORT | PURGE_TXCLEAR)) ++purges;
    return TRUE;
}
DWORD fakeQueryDosDeviceA(LPCSTR, LPSTR buf, DWORD size) {
    static const char ports[] = "COM7\0";
    if (size < sizeof(ports)) return 0;
    memcpy(buf, ports, sizeof(ports)); return sizeof(ports);
}
void resetFake() {
    std::lock_guard<std::mutex> lock(fakeMutex);
    writtenBytes.clear(); incoming.clear(); readFails = false;
    writeLimit = 1000; writeDelayMs = 0; failWriteAfter = -1; writeCalls = 0; purges = 0;
}
size_t byteCount() {
    std::lock_guard<std::mutex> lock(fakeMutex); return writtenBytes.size();
}
template<class F> bool waitFor(F pred, int ms = 600) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (!pred()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return true;
}
}

// Windows 头已经读取；只替换真实实现所调用的 I/O，测试生产代码的控制流程。
#define CreateFileA fakeCreateFileA
#define CloseHandle fakeCloseHandle
#define SetCommTimeouts fakeSetCommTimeouts
#define GetCommState fakeGetCommState
#define SetCommState fakeSetCommState
#define ReadFile fakeReadFile
#define WriteFile fakeWriteFile
#define PurgeComm fakePurgeComm
#define QueryDosDeviceA fakeQueryDosDeviceA
#include "../src/core/serial_link.cpp"
#undef CreateFileA
#undef CloseHandle
#undef SetCommTimeouts
#undef GetCommState
#undef SetCommState
#undef ReadFile
#undef WriteFile
#undef PurgeComm
#undef QueryDosDeviceA
#include "../src/core/transmit_thread.cpp"

int main() {
    uint8_t data[256]; for (int i = 0; i < 256; ++i) data[i] = static_cast<uint8_t>(i);
    SerialLink sl;
    check(sl.open("COM7", 115200), "open serial");
    check(configured.BaudRate == 115200 && configured.ByteSize == 8 &&
          configured.Parity == NOPARITY && configured.StopBits == ONESTOPBIT, "115200 8N1");
    check(configured.fBinary && !configured.fParity && !configured.fOutxCtsFlow &&
          !configured.fOutxDsrFlow && !configured.fDsrSensitivity &&
          !configured.fOutX && !configured.fInX && !configured.fNull &&
          !configured.fErrorChar && !configured.fAbortOnError &&
          configured.fDtrControl == DTR_CONTROL_DISABLE &&
          configured.fRtsControl == RTS_CONTROL_DISABLE, "old flow control and byte filters cleared");
    check(timeouts.ReadIntervalTimeout == MAXDWORD &&
          timeouts.ReadTotalTimeoutMultiplier == 0 && timeouts.ReadTotalTimeoutConstant == 0,
          "reads return immediately");
    resetFake(); writeLimit = 3;
    check(sl.write(data, 29) && byteCount() == 29 &&
          std::equal(writtenBytes.begin(), writtenBytes.end(), data), "partial writes preserve all bytes");
    resetFake(); writeLimit = 3; failWriteAfter = 2;
    check(!sl.write(data, 29) && purges == 1 && sl.last_error == "write_failed",
          "failed partial frame purges pending TX");
    resetFake(); writeLimit = 1; writeDelayMs = 20;
    auto begin = std::chrono::steady_clock::now();
    check(!sl.write(data, 29) && purges == 1, "slow partial writes expire");
    check(std::chrono::steady_clock::now() - begin < std::chrono::milliseconds(350),
          "whole write is bounded, not 200ms per fragment");
    resetFake(); writeLimit = 1; writeDelayMs = 20;
    begin = std::chrono::steady_clock::now();
    check(!sl.write(data, 29, 50) && purges == 1 &&
          std::chrono::steady_clock::now() - begin < std::chrono::milliseconds(150),
          "short remaining TTL also bounds write wait");
    resetFake();
    incoming.insert(incoming.end(), data, data + 256);
    char rx[256];
    check(sl.receive(rx, 256) == 256 && memcmp(rx, data, 256) == 0, "all 256 RX byte values preserved");
    readFails = true;
    sl.receive(rx, 256); sl.receive(rx, 256);
    check(sl.isOpen(), "transient read failures tolerated");
    sl.receive(rx, 256);
    check(!sl.isOpen() && sl.last_error == "device_lost", "three read failures detect disconnect");

    resetFake();
    {
        FixedRateTransmitter tx(100);
        check(tx.open("COM7", 115200), "transmitter open");
        AttitudeTarget target; target.session_id = 1000; target.seq = 1; target.usable = true;
        tx.start(); tx.sendTarget(target); tx.stop();
        check(byteCount() == 0, "stop while sleeping does not send pending target");
        tx.start(); tx.start(); // repeated start is safe; object can restart
        tx.sendTarget(target); tx.discardTarget();
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
        check(byteCount() == 0, "discarded target not sent");
        target.seq = 2; tx.sendTarget(target);
        check(waitFor([] { return byteCount() >= GUIDANCE_V3_FRAME_LEN; }), "fresh target after restart sent");
        tx.stop();
        check(byteCount() == GUIDANCE_V3_FRAME_LEN &&
              writtenBytes[12] == 2 && writtenBytes[13] == 0 &&
              crc16_ccitt(writtenBytes.data() + 2, 25) ==
                  (uint16_t)(writtenBytes[27] | writtenBytes[28] << 8), "V3 seq and rewritten TTL CRC valid");
    }
    resetFake();
    {
        FixedRateTransmitter tx(2);
        tx.open("COM7", 115200); tx.start();
        { std::lock_guard<std::mutex> lock(fakeMutex); incoming.insert(incoming.end(), data, data + 256); }
        std::string hex, raw;
        check(waitFor([&] { return tx.takeTraffic(hex, raw); }), "RX delivered without guidance traffic");
        // 一个轮询抽空两次128B读取，在锁内累积；允许分两次取走。
        std::string all = raw;
        waitFor([&] { if (tx.takeTraffic(hex, raw)) all += raw; return all.size() == 256; });
        check(all.size() == 256 && memcmp(all.data(), data, 256) == 0, "RX retains NUL and high bytes");
        { std::lock_guard<std::mutex> lock(fakeMutex); readFails = true; }
        check(waitFor([&] { return !tx.isConnected(); }) && tx.connectedPort().empty(),
              "disconnect detected with no outbound commands");
        tx.stop();
    }
    std::cout << checks << " checks, " << failures << " failed\n";
    return failures ? 1 : 0;
}
