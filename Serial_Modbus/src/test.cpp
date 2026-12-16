#include "ModbusComm.h"
#include "PowerLink.h"

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <iostream>
#include <limits>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace {
int passed = 0;
int failed = 0;

bool check(bool condition, const char* description)
{
    std::cout << (condition ? "PASS: " : "FAIL: ") << description << std::endl;
    if (condition)
        ++passed;
    else
        ++failed;
    return condition;
}

class VirtualSerial {
public:
    VirtualSerial()
    {
        master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (master < 0)
            return;
        if (grantpt(master) != 0 || unlockpt(master) != 0)
            return;
        const char* path = ptsname(master);
        if (path && std::string(path).compare(0, 9, "/dev/pts/") == 0)
            slave = path;
    }
    ~VirtualSerial()
    {
        if (master >= 0)
            ::close(master);
    }
    VirtualSerial(const VirtualSerial&) = delete;
    VirtualSerial& operator=(const VirtualSerial&) = delete;
    int master = -1;
    std::string slave;
};

bool readExact(int fd, uint8_t* data, size_t size)
{
    size_t offset = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (offset < size) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (left <= 0)
            return false;
        pollfd pfd{fd, POLLIN, 0};
        const int ready = poll(&pfd, 1, static_cast<int>(left));
        if (ready < 0 && errno == EINTR)
            continue;
        if (ready <= 0 || !(pfd.revents & POLLIN))
            return false;
        const ssize_t count = read(fd, data + offset, size - offset);
        if (count < 0 && (errno == EINTR || errno == EAGAIN))
            continue;
        if (count <= 0)
            return false;
        offset += static_cast<size_t>(count);
    }
    return true;
}

bool noData(int fd)
{
    pollfd pfd{fd, POLLIN, 0};
    int result;
    do {
        result = poll(&pfd, 1, 100);
    } while (result < 0 && errno == EINTR);
    return result == 0;
}

bool configured(const std::string& path)
{
    const int fd = ::open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return false;
    termios tty{};
    const bool ok = tcgetattr(fd, &tty) == 0 &&
                    cfgetispeed(&tty) == B9600 && cfgetospeed(&tty) == B9600 &&
                    (tty.c_cflag & CSIZE) == CS8 &&
                    !(tty.c_cflag & (PARENB | CSTOPB | CRTSCTS)) &&
                    !(tty.c_lflag & (ICANON | ECHO | ISIG | IEXTEN)) &&
                    !(tty.c_iflag & (IXON | IXOFF | IXANY | ICRNL | ISTRIP)) &&
                    !(tty.c_oflag & OPOST) &&
                    tty.c_cc[VMIN] == 0 && tty.c_cc[VTIME] == 5;
    ::close(fd);
    return ok;
}

bool frameMatches(const uint8_t* frame, int channel, uint16_t expected)
{
    return frame[0] == modbus::SLAVE_ADDR && frame[1] == modbus::FUNC_WRITE &&
           (uint16_t(frame[2]) << 8 | frame[3]) == modbus::REG_ADDR[channel] &&
           (uint16_t(frame[4]) << 8 | frame[5]) == expected &&
           modbus::ModbusComm::crc16(frame, 8) == 0;
}

void testCrc()
{
    const uint8_t sample[] = {'1','2','3','4','5','6','7','8','9'};
    check(modbus::ModbusComm::crc16(sample, sizeof(sample)) == 0x4B37,
          "CRC-16 standard check value");
    bool unique = true;
    for (int i = 0; i < 4; ++i)
        for (int j = i + 1; j < 4; ++j)
            unique = unique && modbus::REG_ADDR[i] != modbus::REG_ADDR[j];
    check(unique, "distinct channel identifiers");
}

void testVirtualSerial()
{
    VirtualSerial virtualPort;
    if (!check(!virtualPort.slave.empty(), "create private pseudo-terminal"))
        return;
    modbus::ModbusComm comm(virtualPort.slave);
    if (!check(!comm.isOpen() && comm.open() && comm.isOpen(), "open virtual serial"))
        return;
    check(comm.open() && configured(virtualPort.slave), "repeat open and raw serial settings");

    // Synthetic test data stays entirely inside the pseudo-terminal.
    std::array<uint8_t, 8> frame{};
    check(comm.writeVoltage(0, 0.125f) &&
          readExact(virtualPort.master, frame.data(), frame.size()) &&
          frameMatches(frame.data(), 0, 13),
          "actual writer: single synthetic frame including CRC");
    std::array<uint8_t, 32> frames{};
    bool batch = comm.writeAllVoltages(0, 0, 0, 0) &&
                 readExact(virtualPort.master, frames.data(), frames.size());
    for (int channel = 0; channel < 4 && batch; ++channel)
        batch = frameMatches(frames.data() + channel * 8, channel, 0);
    check(batch && noData(virtualPort.master), "actual writer: four virtual frames in order");

    const float invalid = std::numeric_limits<float>::quiet_NaN();
    check(!comm.writeVoltage(-1, 0) && !comm.writeVoltage(4, 0) &&
          !comm.writeVoltage(0, invalid) &&
          !comm.writeAllVoltages(0, invalid, 0, 0) && noData(virtualPort.master),
          "invalid inputs produce no virtual output");

    comm.close();
    comm.close();
    check(!comm.isOpen() && !comm.writeVoltage(0, 0), "idempotent close and closed-port rejection");
    check(comm.open() && configured(virtualPort.slave), "reopen virtual serial");
    comm.close();
    modbus::ModbusComm badBaud(virtualPort.slave, 12345);
    check(!badBaud.open() && !badBaud.isOpen(), "unsupported baud rejected");
}

void testPower()
{
    using Link=modbus::PowerLink;
    using Ms=std::chrono::milliseconds;
    VirtualSerial p;
    if (!check(!p.slave.empty(),"power PTY")) return;
    Link link(p.slave);
    if (!check(link.start(),"arm only private power PTY")) return;
    const float a[]={0.2f,2.34f,3.456f,14.0f}, b[]={4,5,6,7}, c[]={8,9,10,11};
    const int expected[]={20,234,346,1400};
    const int reg[]={710,810,910,1010};
    auto t=Link::Clock::now();
    uint8_t f[8];
    bool ok=true;
    for (int i=0;i<4 && ok;++i) {
        link.submit(i==0?a:b,t);
        link.tick(t);
        ok=readExact(p.master,f,8) && f[0]==1 && f[1]==6 &&
           ((f[2]<<8)|f[3])==reg[i] && ((f[4]<<8)|f[5])==expected[i] &&
           modbus::ModbusComm::crc16(f,8)==0;
        if (!ok) break;
        ok=write(p.master,f,3)==3;
        link.tick(t+Ms(20));
        ok=ok && link.acknowledged()==i && write(p.master,f+3,5)==5;
        link.tick(t+Ms(40));
        link.submit(b,t+Ms(250));
        link.tick(t+Ms(499));
        ok=ok && link.acknowledged()==i+1 && noData(p.master);
        t+=Ms(500);
    }
    check(ok && link.groups()==1,"CH7-10, scaling, CRC, split replies, interval and frozen batch");
    link.submit(c,t);
    link.tick(t);
    check(readExact(p.master,f,8) && ((f[4]<<8)|f[5])==800,"only newest pending group sent");
    link.stop();
    check(!link.active() && link.state()==Link::State::Closed,"manual stop closes the power link");
    auto begin=[&]() {
        if (!link.start()) return false;
        t=Link::Clock::now();
        link.submit(a,t);
        link.tick(t);
        return readExact(p.master,f,8);
    };
    if (!check(begin(),"start new group after manual rearm")) return;
    f[6]^=1;
    if (!check(write(p.master,f,8)==8,"inject corrupt CRC")) return;
    link.tick(t+Ms(10));
    check(!link.active() && link.error().find("CRC")!=std::string::npos,"reject corrupt reply");
    if (!begin()) { check(false,"prepare mismatched reply"); return; }
    f[5]++;
    auto crc=modbus::ModbusComm::crc16(f,6);
    f[6]=uint8_t(crc); f[7]=uint8_t(crc>>8);
    if (!check(write(p.master,f,8)==8,"inject mismatched value")) return;
    link.tick(t+Ms(10));
    check(!link.active() && link.acknowledged()==0,"reject mismatched value with valid CRC");
    if (!begin()) { check(false,"prepare exception"); return; }
    uint8_t e[]={1,0x86,2,0,0};
    crc=modbus::ModbusComm::crc16(e,3);
    e[3]=uint8_t(crc); e[4]=uint8_t(crc>>8);
    if (!check(write(p.master,e,5)==5,"inject exception")) return;
    link.tick(t+Ms(10));
    check(!link.active() && link.error().find("2")!=std::string::npos,"RTU exception");
    if (!begin()) { check(false,"prepare timeout"); return; }
    link.submit(a,t+Ms(300));
    link.tick(t+Ms(501));
    check(!link.active() && link.acknowledged()==0,"timeout stops group without retry");
    if (!begin()) { check(false,"prepare partial group timeout"); return; }
    if (!check(write(p.master, f, 8) == 8, "echo first channel before partial group timeout"))
        return;
    link.tick(t + Ms(20));
    link.submit(a, t + Ms(250));
    link.tick(t + Ms(500));
    if (!check(link.acknowledged() == 1 && readExact(p.master, f, 8) &&
               ((f[2] << 8) | f[3]) == reg[1], "second channel sent after first echo"))
        return;
    link.submit(a, t + Ms(550));
    link.submit(a, t + Ms(850));
    link.tick(t + Ms(1001));
    check(!link.active() && link.state() == Link::State::Fault &&
          link.error().find("超时") != std::string::npos &&
          link.acknowledged() == 1 && link.groups() == 0,
          "second channel timeout preserves partial progress");
    link.submit(a, t + Ms(1050));
    link.tick(t + Ms(1050));
    pollfd pending{p.master, POLLIN, 0};
    check(poll(&pending, 1, 0) >= 0 && !(pending.revents & POLLIN),
          "partial group timeout sends no retry or later channel");
    if (!begin()) { check(false,"prepare watchdog"); return; }
    link.tick(t+Ms(351));
    check(!link.active(),"stale camera stops output");
    for (float bad:{0.19f,14.01f,std::numeric_limits<float>::quiet_NaN()}) {
        float invalid[]={1,2,3,bad};
        bool started=link.start();
        link.submit(invalid,Link::Clock::now());
        check(started && !link.active() && link.acknowledged()==0,"reject invalid fourth channel before first write");
    }
    if (!begin()) { check(false,"prepare disconnect"); return; }
    ::close(p.master);
    p.master=-1;
    link.tick(t+Ms(10));
    check(!link.active(),"USB disconnect stops output");
}

void testFastPower()
{
    using Link = modbus::PowerLink;
    using Ms = std::chrono::milliseconds;
    VirtualSerial port;
    if (!check(!port.slave.empty(), "create fast power PTY"))
        return;
    Link link(port.slave, Ms(0));
    if (!check(link.start(), "arm acknowledgment-paced power link"))
        return;

    const float volts[] = {1, 2, 3, 4};
    const auto sent = Link::Clock::now();
    link.submit(volts, sent);
    link.tick(sent);
    uint8_t frame[8];
    if (!check(readExact(port.master, frame, sizeof(frame)), "read first fast request"))
        return;
    link.tick(sent + Ms(20));
    check(noData(port.master), "fast mode waits for reply before advancing");
    if (!check(write(port.master, frame, sizeof(frame)) == sizeof(frame), "echo first fast request"))
        return;
    const auto acknowledged = sent + Ms(21);
    link.tick(acknowledged);
    link.tick(acknowledged + Ms(4));
    check(link.acknowledged() == 1 && noData(port.master), "fast mode preserves RTU reply silence");
    auto channelSent = acknowledged + Ms(5);
    link.tick(channelSent);
    if (!check(readExact(port.master, frame, sizeof(frame)) && ((frame[2] << 8) | frame[3]) == 810,
               "fast mode sends CH8 immediately after the silent interval"))
        return;

    const float queued[] = {5, 6, 7, 8};
    link.submit(queued, channelSent + Ms(1));
    link.submit(nullptr, channelSent + Ms(2));
    const int registers[] = {710, 810, 910, 1010};
    bool completed = true;
    for (int channel = 1; channel < 4 && completed; ++channel) {
        completed = ((frame[2] << 8) | frame[3]) == registers[channel] &&
                    ((frame[4] << 8) | frame[5]) == (channel + 1) * 100 &&
                    write(port.master, frame, sizeof(frame)) == sizeof(frame);
        if (!completed) break;
        link.tick(channelSent + Ms(21));
        channelSent += Ms(26);
        link.tick(channelSent);
        if (channel < 3) completed = readExact(port.master, frame, sizeof(frame));
    }
    if (!check(completed && link.groups() == 1 && noData(port.master),
               "target loss finishes the frozen group and cancels the queued group"))
        return;

    for (int elapsed : {150, 300, 450}) {
        const auto now = channelSent + Ms(elapsed);
        link.submit(nullptr, now);
        link.tick(now);
    }
    check(link.active() && link.groups() == 1 && noData(port.master),
          "fresh invalid detections hold the last confirmed voltages without writing");
    const auto recovered = channelSent + Ms(460);
    link.submit(queued, recovered);
    link.tick(recovered);
    check(readExact(port.master, frame, sizeof(frame)) && ((frame[2] << 8) | frame[3]) == 710 &&
          ((frame[4] << 8) | frame[5]) == 500, "fresh valid target automatically resumes CH7-10");
    link.submit(nullptr, recovered + Ms(1));
    link.tick(recovered + Ms(352));
    check(!link.active() && link.state() == Link::State::Fault,
          "camera frame watchdog remains active during target loss");
}

void testRegularFile()
{
    char path[] = "/tmp/modbus-test.XXXXXX";
    const int fd = mkstemp(path);
    if (!check(fd >= 0, "create temporary non-device fixture"))
        return;
    ::close(fd);
    modbus::ModbusComm comm(path);
    check(!comm.open() && !comm.isOpen(), "regular file rejected as serial");
    check(std::remove(path) == 0, "clean up temporary fixture");
}
}

int main(int argc, char**)
{
    if (argc != 1) {
        std::cerr << "This test accepts no device path and uses only an internal pseudo-terminal." << std::endl;
        return EXIT_FAILURE;
    }
    testCrc();
    testVirtualSerial();
    testPower();
    testFastPower();
    testRegularFile();
    std::cout << "SUMMARY: " << passed << " passed, " << failed << " failed" << std::endl;
    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
