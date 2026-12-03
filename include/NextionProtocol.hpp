#pragma once
#include <stdint.h>

namespace nextion {
enum class EventType { Trigger, Slider, Page };
struct Event { EventType type; uint8_t id; uint16_t value; };

// Custom HMI packets: '#',length,'T',trigger. Slider accepts length=4 with
// uint16 payload inside the frame, and legacy length=2 + two raw payload bytes.
// Native Nextion return packets are consumed separately, never used as IDs.
class Parser {
public:
    static constexpr uint32_t TIMEOUT_MS = 25;
    bool feed(uint8_t byte, uint32_t now, Event& event) {
        lastByte_ = now;
        switch (state_) {
            case Idle:
                if (byte == '#') state_ = Length;
                else {
                    nativeRemaining_ = native_payload_size(byte);
                    if (nativeRemaining_ >= 0) {
                        state_ = Native; terminators_ = 0; nativeString_ = byte == 0x70;
                    } else if (byte != 0xff) ++noise;
                }
                break;
            case Length:
                if (byte == 2 || byte == 4) {
                    length_ = byte; used_ = 0; state_ = Payload;
                } else { ++malformed; state_ = byte == '#' ? Length : Idle; }
                break;
            case Payload:
                if (byte == '#' && (used_ == 0 || (used_ == 1 && payload_[0] == 'T'))) {
                    ++malformed; state_ = Length; break;
                }
                payload_[used_++] = byte;
                if (used_ == 2 && payload_[0] == 'T' && payload_[1] == 6) {
                    state_ = SliderLow;
                    break;
                }
                if (used_ == length_) {
                    state_ = Idle;
                    if (payload_[0] == 'T' && length_ == 2
                               && payload_[1] >= 1 && payload_[1] <= 14) {
                        return emit(event, EventType::Trigger, payload_[1], 0);
                    } else if (payload_[0] == 'P' && length_ == 2) {
                        return emit(event, EventType::Page, payload_[1], 0);
                    } else ++malformed;
                }
                break;
            case SliderLow:
                sliderLow_ = byte; state_ = SliderHigh; break;
            case SliderHigh:
                state_ = Idle;
                if (byte == 0 && sliderLow_ <= 100) {
                    return emit(event, EventType::Slider, 6, sliderLow_);
                }
                ++malformed;
                // A missing slider payload must not eat the next button header.
                if (sliderLow_ == '#' && (byte == 2 || byte == 4)) {
                    length_ = byte; used_ = 0; state_ = Payload;
                } else if (byte == '#') state_ = Length;
                break;
            case Native:
                if (nativeString_ || nativeRemaining_ == 0) {
                    if (byte == 0xff) {
                        if (++terminators_ == 3) { ++nativePackets; state_ = Idle; }
                    } else {
                        if (!nativeString_) {
                            ++malformed; state_ = byte == '#' ? Length : Idle;
                        }
                        terminators_ = 0;
                    }
                } else --nativeRemaining_;
                break;
        }
        return false;
    }
    // Expire only with empty RX: buffered bytes may have arrived while busy.
    void expire(uint32_t now) {
        if (state_ != Idle && now - lastByte_ >= TIMEOUT_MS) {
            state_ = Idle; ++timeouts;
        }
    }
    uint32_t accepted = 0, malformed = 0, timeouts = 0, nativePackets = 0, noise = 0;
private:
    enum State { Idle, Length, Payload, SliderLow, SliderHigh, Native };
    State state_ = Idle;
    uint8_t payload_[16] = {}, length_ = 0, used_ = 0, sliderLow_ = 0;
    int8_t nativeRemaining_ = 0;
    uint8_t terminators_ = 0;
    bool nativeString_ = false;
    uint32_t lastByte_ = 0;
    bool emit(Event& event, EventType type, uint8_t id, uint16_t value) {
        event = {type,id,value}; ++accepted; return true;
    }
    static int8_t native_payload_size(uint8_t code) {
        if (code == 0x65) return 3;
        if (code == 0x66) return 1;
        if (code == 0x67 || code == 0x68) return 5;
        if (code == 0x71) return 4;
        if (code == 0x70) return 0;
        if (code <= 0x24 || (code >= 0x86 && code <= 0x89)
            || code == 0xfd || code == 0xfe) return 0;
        return -1;
    }
};
}  // namespace nextion
