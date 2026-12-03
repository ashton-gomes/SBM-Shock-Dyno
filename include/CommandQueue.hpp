#pragma once
#include <stdint.h>

enum PendingCommand {
    CMD_NONE, CMD_START_TEST, CMD_STOP_ALL, CMD_JOG_FWD, CMD_JOG_REV,
    CMD_JOG_STOP, CMD_PRESET_15, CMD_PRESET_LOW, CMD_PRESET_HIGH,
    CMD_PRESET_SWEEP, CMD_TARE, CMD_ZERO_ENCODER, CMD_ZERO_AND_TARE,
    CMD_INCREASE_HZ, CMD_DECREASE_HZ,
};

// Preserve ordinary actions in order. Stops cancel queued actions and block
// new actions until the stop operation finishes, preventing unwanted restarts.
class CommandQueue {
public:
    static constexpr uint8_t CAPACITY = 32;
    bool push(PendingCommand command) {
        if (command == CMD_NONE) return true;
        if (command == CMD_STOP_ALL || command == CMD_JOG_STOP) {
            cancelled += count_; head_ = count_ = 0;
            if (urgent_ != CMD_STOP_ALL) urgent_ = command;
            return true;
        }
        if (stopping()) { ++cancelled; return false; }
        if (count_ == CAPACITY) { ++overflow; return false; }
        data_[(head_ + count_) % CAPACITY] = command; ++count_; return true;
    }
    PendingCommand pop() {
        if (activeStop_) return CMD_NONE;
        if (urgent_ != CMD_NONE) {
            const auto command = urgent_; urgent_ = CMD_NONE;
            activeStop_ = true; return command;
        }
        if (!count_) return CMD_NONE;
        const auto command = data_[head_]; head_ = (head_ + 1) % CAPACITY;
        --count_; return command;
    }
    void complete_stop() { activeStop_ = false; }
    bool stopping() const { return activeStop_ || urgent_ != CMD_NONE; }
    bool empty() const { return count_ == 0 && urgent_ == CMD_NONE; }
    bool has_jog() const {
        for (uint8_t i = 0; i < count_; ++i) {
            const auto command = data_[(head_ + i) % CAPACITY];
            if (command == CMD_JOG_FWD || command == CMD_JOG_REV) return true;
        }
        return false;
    }
    uint32_t overflow = 0, cancelled = 0;
private:
    PendingCommand data_[CAPACITY] = {};
    uint8_t head_ = 0, count_ = 0;
    PendingCommand urgent_ = CMD_NONE;
    bool activeStop_ = false;
};
