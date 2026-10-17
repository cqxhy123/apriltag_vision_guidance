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
bool openFails = false;
bool enumerationFails = false;
std::string enumeratedPorts = std::string("COM7\0", 5);
std::string openedDevice;
int writeLimit = 1000, writeDelayMs = 0, failWriteAfter = -1, writeCalls = 0, purges = 0;
int failures = 0, checks = 0;
void check(bool ok, const char* message) {
    ++checks;
    if (!ok) { ++failures; std::cerr << "FAIL: " << message << '\n'; }
}
HANDLE fakeCreateFileA(LPCSTR path, DWORD, DWORD, LPSECURITY_ATTRIBUTES, DWORD, DWORD, HANDLE) {
    std::lock_guard<std::mutex> lock(fakeMutex);
    openedDevice = path;
    if (openFails) { SetLastError(ERROR_ACCESS_DENIED); return INVALID_HANDLE_VALUE; }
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
    if (enumerationFails) { SetLastError(ERROR_ACCESS_DENIED); return 0; }
    if (size <= enumeratedPorts.size()) { SetLastError(ERROR_INSUFFICIENT_BUFFER); return 0; }
    memcpy(buf, enumeratedPorts.data(), enumeratedPorts.size());
    buf[enumeratedPorts.size()] = '\0';
    return static_cast<DWORD>(enumeratedPorts.size() + 1);
}
void resetFake() {
    std::lock_guard<std::mutex> lock(fakeMutex);
    writtenBytes.clear(); incoming.clear(); readFails = false; openFails = false;
    openedDevice.clear();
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
    enumerationFails = true;
    check(list_serial_ports().empty(), "enumeration failure does not invent ports");
    enumerationFails = false;
    enumeratedPorts.clear();
    for (const char* name : {"COM999999999999999999999", "COM10", "COM2", "COM0003", "COMX"}) {
        enumeratedPorts += name; enumeratedPorts.push_back('\0');
    }
    check(list_serial_ports() == std::vector<std::string>{"COM2", "COM0003", "COM10", "COM999999999999999999999"},
          "port sorting handles large numeric names without exceptions");
    enumeratedPorts = std::string(20000, 'X') + '\0' + std::string("COM7\0", 5);
    check(list_serial_ports() == std::vector<std::string>{"COM7"}, "enumeration grows buffer when needed");
    enumeratedPorts = std::string("COM7\0", 5);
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
        VisionPacket target; target.session_id = 1000; target.seq = 1; target.status |= VS_GUIDANCE_ENABLED | VS_COMMAND;
        tx.start(); tx.sendPacket(target); tx.stop();
        check(byteCount() == 0, "stop while sleeping does not send pending target");
        tx.start(); tx.start(); // repeated start is safe; object can restart
        tx.sendPacket(target); tx.discardPacket();
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
        check(byteCount() == 0, "discarded target not sent");
        target.seq = 2; tx.sendPacket(target);
        check(waitFor([] { return byteCount() >= VISION_FRAME_LEN; }), "fresh target after restart sent");
        tx.stop();
        check(byteCount() == VISION_FRAME_LEN &&
              writtenBytes[12] == 2 && writtenBytes[13] == 0 &&
              crc16_ccitt(writtenBytes.data() + 2, VISION_FRAME_LEN-4) ==
                  (uint16_t)(writtenBytes[VISION_FRAME_LEN-2] | writtenBytes[VISION_FRAME_LEN-1] << 8), "visual packet seq and rewritten TTL CRC valid");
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
    resetFake();
    {
        FixedRateTransmitter tx(2);
        openFails = true;
        check(!tx.open("COM12", 115200) && !tx.isConnected() && tx.connectedPort().empty(),
              "failed initial open does not report connected");
        check(tx.lastError() == "access_denied" && openedDevice == "\\\\.\\COM12",
              "open failure reason and COM10+ device path preserved");
        tx.start(); // 初次连接失败后，发送线程仍可供 worker 重试恢复。
        {
            std::lock_guard<std::mutex> lock(fakeMutex);
            openFails = false;
        }
        check(tx.open("COM12", 115200) && tx.isConnected() && tx.connectedPort() == "COM12",
              "retry restores connection after initial failure");
        VisionPacket target;
        target.session_id = 0x0102030405060708ULL;
        target.seq = 0x1234; target.sample_time_ms = 321;
        target.roll_deg = 1.25f; target.pitch_deg = -2.5f;
        target.yaw_rate_dps = 3.75f; target.status |= VS_GUIDANCE_ENABLED | VS_COMMAND;
        {
            std::lock_guard<std::mutex> lock(fakeMutex);
            incoming.insert(incoming.end(), data, data + 256);
        }
        tx.sendPacket(target);
        std::string hex, raw, all, shownHex;
        check(waitFor([&] {
            if (tx.takeTraffic(hex, raw)) { all += raw; if (!hex.empty()) shownHex = hex; }
            return byteCount() == VISION_FRAME_LEN && all.size() == 256 && !shownHex.empty();
        }), "TX and RX both progress after reconnect");
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        tx.stop();
        uint8_t expected[VISION_FRAME_LEN];
        pack_vision_frame(expected, target);
        bool payloadOk = byteCount() == VISION_FRAME_LEN;
        for (int i = 0; payloadOk && i < VISION_FRAME_LEN - 2; ++i) {
            if ((i < 22 || i > 25)) payloadOk = writtenBytes[i] == expected[i]; // TTL 为实时剩余预算。
        }
        check(payloadOk, "reconnected visual packet payload preserves session, sequence, axes and flags without duplicates");
        if (byteCount() == VISION_FRAME_LEN) {
            const uint16_t ttl = static_cast<uint16_t>(writtenBytes[24] | writtenBytes[25] << 8);
            check(ttl > 0 && ttl <= GUIDANCE_TTL_MS &&
                  crc16_ccitt(writtenBytes.data() + 2, VISION_FRAME_LEN-4) ==
                      static_cast<uint16_t>(writtenBytes[VISION_FRAME_LEN-2] | writtenBytes[VISION_FRAME_LEN-1] << 8),
                  "reconnected frame has valid remaining TTL and CRC");
        } else check(false, "reconnected frame is complete");
        check(all.size() == 256 && memcmp(all.data(), data, 256) == 0,
              "simultaneous RX preserves every byte");
    }
    resetFake();
    {
        FixedRateTransmitter tx(250); // 首次轮询晚于 200ms TTL，指令必须过期。
        tx.open("COM7", 115200);
        VisionPacket target; target.session_id = 1; target.seq = 9; target.status |= VS_GUIDANCE_ENABLED | VS_COMMAND;
        tx.sendPacket(target); tx.start();
        uint16_t seq = 0; int ok = -1;
        check(waitFor([&] { return tx.takeLastWriteResult(seq, ok); }),
              "expired queued command produces a write result");
        tx.stop();
        check(byteCount() == 0 && seq == 9 && ok == 0,
              "expired queued command never reaches serial driver");
    }
    resetFake();
    {
        FixedRateTransmitter tx(2);
        tx.open("COM7",115200);tx.start();
        VisionPacket p;p.session_id=10;p.seq=1;p.status|=VS_POSITION|VS_ATTITUDE;
        p.position[0]=3;
        p.receive_time_ms=static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
        tx.sendPacket(p);
        check(waitFor([]{return byteCount()==VISION_FRAME_LEN;}),"measurement sent with guidance disabled");
        std::this_thread::sleep_for(std::chrono::milliseconds(40));tx.stop();
        if (byteCount()==VISION_FRAME_LEN) {
            const auto flags=uint16_t(writtenBytes[26]|writtenBytes[27]<<8);
            uint16_t age=0;std::memcpy(&age,writtenBytes.data()+22,2);
            check((flags&VS_POSITION) && (flags&VS_ATTITUDE) && !(flags&VS_COMMAND),
                  "complete packet keeps measurement valid without command authority");
            check(age<200,"one sample is not repeated and age is refreshed");
        } else check(false,"complete measurement packet received without repetition");
    }
    resetFake();
    {
        FixedRateTransmitter tx(2);tx.open("COM7",115200);
        VisionPacket p;p.session_id=20;p.seq=1;p.status|=VS_REFERENCE_RESET;
        tx.sendPacket(p);
        p.seq=2;p.status=VS_DEFAULT_MOUNT;tx.sendPacket(p); // 覆盖首个待发快照
        tx.start();
        uint16_t seq=0;int ok=0;
        check(waitFor([&]{return tx.takeLastWriteResult(seq,ok)&&seq==2&&ok==1;}),
              "coalesced reset snapshot writes latest frame");
        p.seq=3;tx.sendPacket(p);
        check(waitFor([&]{return tx.takeLastWriteResult(seq,ok)&&seq==3&&ok==1;}),"following frame writes");
        tx.stop();
        uint16_t first=0,second=0;
        if(byteCount()==2*VISION_FRAME_LEN) {
            std::memcpy(&first,writtenBytes.data()+26,2);
            std::memcpy(&second,writtenBytes.data()+VISION_FRAME_LEN+26,2);
        }
        check((first&VS_REFERENCE_RESET)&&!(second&VS_REFERENCE_RESET),
              "reset survives coalescing and clears only after successful write");
    }
    resetFake();
    {
        FixedRateTransmitter tx(2);tx.open("COM7",115200);
        failWriteAfter=0;
        VisionPacket p;p.session_id=21;p.seq=1;p.status|=VS_REFERENCE_RESET;
        tx.sendPacket(p);tx.start();
        uint16_t seq=0;int ok=-1;
        check(waitFor([&]{return tx.takeLastWriteResult(seq,ok)&&seq==1&&ok==0;}),"initial reset write failure recorded");
        { std::lock_guard<std::mutex> lock(fakeMutex);failWriteAfter=-1; }
        p.seq=2;p.status=VS_DEFAULT_MOUNT|VS_STATUS_ONLY;tx.sendPacket(p);
        check(waitFor([&]{return tx.takeLastWriteResult(seq,ok)&&seq==2&&ok==1;}),"status notification writes after failure");
        p.seq=3;p.status=VS_DEFAULT_MOUNT;tx.sendPacket(p);
        check(waitFor([&]{return tx.takeLastWriteResult(seq,ok)&&seq==3&&ok==1;}),"image writes after status notification");
        tx.stop();
        uint16_t flags=0;
        if(byteCount()==2*VISION_FRAME_LEN)std::memcpy(&flags,writtenBytes.data()+VISION_FRAME_LEN+26,2);
        check(flags&VS_REFERENCE_RESET,"failed write and status-only notification do not consume reset");
    }
    resetFake();
    {
        FixedRateTransmitter tx(2);tx.open("COM7",115200);
        writeDelayMs=40;
        VisionPacket p;p.session_id=22;p.seq=1;p.status|=VS_REFERENCE_RESET;
        tx.sendPacket(p);tx.start();
        check(waitFor([]{std::lock_guard<std::mutex> lock(fakeMutex);return writeCalls>=1;}),"first reset write is in progress");
        p.seq=2;tx.sendPacket(p); // 新重置到来时旧重置尚未完成写入
        uint16_t seq=0;int ok=-1;
        check(waitFor([&]{return tx.takeLastWriteResult(seq,ok)&&seq==2&&ok==1;}),"new reset writes after in-flight reset");
        p.seq=3;p.status=VS_DEFAULT_MOUNT;tx.sendPacket(p);
        check(waitFor([&]{return tx.takeLastWriteResult(seq,ok)&&seq==3&&ok==1;}),"post-reset ordinary frame writes");
        tx.stop();
        uint16_t second=0,third=0;
        if(byteCount()==3*VISION_FRAME_LEN) {
            std::memcpy(&second,writtenBytes.data()+VISION_FRAME_LEN+26,2);
            std::memcpy(&third,writtenBytes.data()+2*VISION_FRAME_LEN+26,2);
        }
        check((second&VS_REFERENCE_RESET)&&!(third&VS_REFERENCE_RESET),
              "old successful write cannot clear a newer reset event");
    }
    std::cout << checks << " checks, " << failures << " failed\n";
    return failures ? 1 : 0;
}
