#include "ModbusComm.h"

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
    testRegularFile();
    std::cout << "SUMMARY: " << passed << " passed, " << failed << " failed" << std::endl;
    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
