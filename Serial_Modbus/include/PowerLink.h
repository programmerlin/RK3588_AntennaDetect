#pragma once

#include "ModbusComm.h"
#include <array>
#include <chrono>

namespace modbus {

// Single owner. Call tick() periodically. No sleeps or blocking reads/writes.
class PowerLink {
public:
    using Clock = std::chrono::steady_clock;
    using Values = std::array<uint16_t,4>;
    enum class State { Closed, Waiting, Sending, Confirmed, Fault };
    explicit PowerLink(const std::string& path,
                       std::chrono::milliseconds minWriteInterval = std::chrono::milliseconds(CHANNEL_INTERVAL_MS))
        : port_(path), minWriteInterval_(minWriteInterval) {}
    bool start();
    void stop();
    // A fresh frame with no valid target has no voltage setpoint.
    void submit(const float* volts, Clock::time_point frameTime);
    void tick(Clock::time_point now = Clock::now());
    bool active() const { return port_.isOpen(); }
    State state() const { return state_; }
    const std::string& error() const { return error_; }
    int acknowledged() const { return index_; }
    const Values& batch() const { return batch_; }
    unsigned groups() const { return groups_; }

private:
    void fault(const std::string& reason);
    void send(Clock::time_point now);
    void receive(Clock::time_point now);
    ModbusComm port_;
    const std::chrono::milliseconds minWriteInterval_;
    State state_ = State::Closed;
    std::string error_;
    Values latest_{}, batch_{}, confirmed_{};
    std::array<uint8_t,8> request_{}, reply_{};
    Clock::time_point armedAt_{}, lastFrame_{}, nextWrite_{}, deadline_{};
    bool targetValid_ = false, awaiting_ = false;
    size_t received_ = 0;
    int index_ = 0;
    unsigned groups_ = 0;
};

} // namespace modbus
