// Assembles newline-terminated console commands from a byte stream (USB or
// BLE). A line longer than N - 1 characters is reported once as TooLong and
// dropped whole, so its tail never runs as a command of its own.
#pragma once

#include <cstddef>
#include <cstdint>

namespace core {

template <size_t N>
class LineReader {
 public:
    enum class Result : uint8_t { None, Line, TooLong };

    Result feed(char c) {
        if (c != '\r' && c != '\n') {
            if (len_ < N - 1) buf_[len_++] = c;
            else overflow_ = true;
            return Result::None;
        }
        const bool overflow = overflow_;
        const bool blank = len_ == 0;
        buf_[len_] = '\0';
        len_ = 0;
        overflow_ = false;
        if (overflow) return Result::TooLong;
        return blank ? Result::None : Result::Line;
    }

    // The last complete line, valid until the next feed(). Writable, so the
    // command parser can split it in place.
    char* line() { return buf_; }

 private:
    char buf_[N] = {};
    size_t len_ = 0;
    bool overflow_ = false;
};

}  // namespace core
