#include "PowerLink.h"
#include <cerrno>
#include <cmath>
#include <algorithm>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace modbus {
namespace {
// STM32 bsp_power_supply.h, PS_REG_ADDR for CH7, CH8, CH9, CH10.
constexpr uint16_t registers[] = {0x02C6,0x032A,0x038E,0x03F2};
constexpr std::chrono::milliseconds maxAge{350}, timeout{500};
// More than 3.5 character times at the fixed 9600 baud.
constexpr std::chrono::milliseconds rtuSilence{5};
}

bool PowerLink::start()
{
    if (active()) return false;
    error_.clear();
    index_ = groups_ = 0;
    targetValid_ = awaiting_ = false;
    if (!port_.open()) {
        fault("串口打开失败");
        return false;
    }
    const int fd = port_.fd_;
    const int flags = fcntl(fd,F_GETFL);
    if (flags < 0 || fcntl(fd,F_SETFL,flags | O_NONBLOCK) < 0) {
        fault("非阻塞设置失败");
        return false;
    }
    state_ = State::Waiting;
    armedAt_ = Clock::now();
    lastFrame_ = nextWrite_ = armedAt_;
    return true;
}

void PowerLink::stop()
{
    port_.close();
    targetValid_ = awaiting_ = false;
    state_ = State::Closed;
}

void PowerLink::fault(const std::string& reason)
{
    error_ = reason;
    stop();
    state_ = State::Fault;
}

void PowerLink::submit(const float* volts, Clock::time_point frameTime)
{
    if (!active() || frameTime < armedAt_) return;
    if (frameTime < lastFrame_ || frameTime-lastFrame_ > maxAge) {
        fault("实时帧数据过期");
        return;
    }
    lastFrame_ = frameTime;
    targetValid_ = volts != nullptr;
    if (!targetValid_) return;
    Values next;
    for (int i=0;i<4;++i) {
        if (!std::isfinite(volts[i]) || volts[i]<0.2f || volts[i]>14.0f) {
            fault("解算电压越界");
            return;
        }
        next[i] = static_cast<uint16_t>(std::lround(volts[i]*VOLTAGE_SCALE));
    }
    latest_ = next;
}

void PowerLink::send(Clock::time_point now)
{
    const auto reg = registers[index_];
    const auto value = batch_[index_];
    request_ = {{SLAVE_ADDR,FUNC_WRITE,uint8_t(reg>>8),uint8_t(reg),
                 uint8_t(value>>8),uint8_t(value),0,0}};
    const auto crc = ModbusComm::crc16(request_.data(),6);
    request_[6]=uint8_t(crc);
    request_[7]=uint8_t(crc>>8);
    if (tcflush(port_.fd_,TCIFLUSH)!=0 ||
        ::write(port_.fd_,request_.data(),8)!=8) {
        fault("串口写入失败");
        return;
    }
    received_=0;
    awaiting_=true;
    nextWrite_=now+minWriteInterval_;
    deadline_=now+timeout;
}

void PowerLink::receive(Clock::time_point now)
{
    if (now>=deadline_) {
        fault("电源应答超时");
        return;
    }
    const ssize_t n=::read(port_.fd_,reply_.data()+received_,reply_.size()-received_);
    if (n<0 && (errno==EAGAIN || errno==EINTR)) return;
    if (n<0) { fault("读取应答失败"); return; }
    received_+=n;
    if (received_ < 2) return;
    const bool exception=reply_[1]==(FUNC_WRITE | 0x80);
    const size_t expected=exception ? 5 : 8;
    if (received_<expected) return;
    if (received_!=expected || reply_[0]!=SLAVE_ADDR ||
        ModbusComm::crc16(reply_.data(),expected)!=0) {
        fault("地址或CRC错误");
        return;
    }
    if (exception) { fault("电源异常码 "+std::to_string(reply_[2])); return; }
    if (reply_!=request_) { fault("写入回执不匹配"); return; }
    awaiting_=false;
    // Wait for silence after the last byte of a validated reply, even in fast mode.
    nextWrite_=std::max(nextWrite_,now+rtuSilence);
    if (++index_==4) {
        confirmed_=batch_;
        ++groups_;
        state_=State::Confirmed;
    }
}

void PowerLink::tick(Clock::time_point now)
{
    if (!active()) return;
    if (now-lastFrame_>maxAge) { fault("实时帧超时"); return; }
    pollfd pfd{port_.fd_,POLLIN,0};
    int ready=::poll(&pfd,1,0);
    if (ready<0 && errno==EINTR) return;
    if (ready<0 || (pfd.revents & (POLLHUP | POLLERR | POLLNVAL))) {
        fault("串口连接中断");
        return;
    }
    if (awaiting_) { receive(now); return; }
    if (now<nextWrite_) return;
    if (state_!=State::Sending) {
        if (!targetValid_ || (groups_ && confirmed_==latest_)) return;
        batch_=latest_;
        index_=0;
        state_=State::Sending;
    }
    send(now);
}
} // namespace modbus
