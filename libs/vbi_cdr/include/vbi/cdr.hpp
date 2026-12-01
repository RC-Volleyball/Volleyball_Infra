#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace vbi::cdr {

inline constexpr std::array<uint8_t, 4> kCdrLeEncapsulation{0x00U, 0x01U, 0x00U, 0x00U};
inline constexpr std::size_t kEncapsulationSize = 4U;

/// Little-endian ROS 2 CDR (XCDR1) writer.
/// Alignment offsets are always computed relative to payload start (byte 4).
class CdrWriter {
  public:
    CdrWriter();

    void reset();
    void reserve(std::size_t total_bytes);

    [[nodiscard]] std::size_t size() const noexcept { return buf_.size(); }
    [[nodiscard]] std::size_t payload_offset() const noexcept {
        return buf_.size() >= kEncapsulationSize ? (buf_.size() - kEncapsulationSize) : 0U;
    }
    [[nodiscard]] const uint8_t* data() const noexcept { return buf_.data(); }
    [[nodiscard]] const std::vector<uint8_t>& bytes() const noexcept { return buf_; }
    [[nodiscard]] std::vector<uint8_t> take();

    void align(std::size_t alignment);

    void write_bool(bool value);
    void write_i8(int8_t value);
    void write_u8(uint8_t value);
    void write_i16(int16_t value);
    void write_u16(uint16_t value);
    void write_i32(int32_t value);
    void write_u32(uint32_t value);
    void write_i64(int64_t value);
    void write_u64(uint64_t value);
    void write_f32(float value);
    void write_f64(double value);

    bool write_string(std::string_view value);
    bool write_u8_sequence(const std::vector<uint8_t>& value);

    template <typename T, std::size_t N, typename WriteFn>
    void write_array(const std::array<T, N>& arr, WriteFn&& fn) {
        for (const auto& elem : arr) {
            fn(*this, elem);
        }
    }

    template <typename T, typename WriteFn>
    bool write_sequence(const std::vector<T>& vec, WriteFn&& fn) {
        if (vec.size() > static_cast<std::size_t>(std::numeric_limits<uint32_t>::max())) {
            return false;
        }
        write_u32(static_cast<uint32_t>(vec.size()));
        for (const auto& elem : vec) {
            fn(*this, elem);
        }
        return true;
    }

  private:
    std::vector<uint8_t> buf_;
};

/// Bounds-checked little-endian ROS 2 CDR (XCDR1) reader.
/// Every read fails cleanly without UB on truncated or malformed frames.
class CdrReader {
  public:
    CdrReader(const uint8_t* data, std::size_t size) noexcept;
    explicit CdrReader(const std::vector<uint8_t>& buffer) noexcept
        : CdrReader(buffer.data(), buffer.size()) {}

    [[nodiscard]] bool valid() const noexcept { return valid_; }
    [[nodiscard]] std::size_t offset() const noexcept { return pos_; }
    [[nodiscard]] std::size_t payload_offset() const noexcept {
        return pos_ >= kEncapsulationSize ? (pos_ - kEncapsulationSize) : 0U;
    }
    [[nodiscard]] std::size_t remaining() const noexcept {
        return (valid_ && pos_ <= size_) ? (size_ - pos_) : 0U;
    }
    [[nodiscard]] bool at_end() const noexcept { return valid_ && pos_ == size_; }

    [[nodiscard]] bool align(std::size_t alignment) noexcept;

    [[nodiscard]] bool read_bool(bool& out) noexcept;
    [[nodiscard]] bool read_i8(int8_t& out) noexcept;
    [[nodiscard]] bool read_u8(uint8_t& out) noexcept;
    [[nodiscard]] bool read_i16(int16_t& out) noexcept;
    [[nodiscard]] bool read_u16(uint16_t& out) noexcept;
    [[nodiscard]] bool read_i32(int32_t& out) noexcept;
    [[nodiscard]] bool read_u32(uint32_t& out) noexcept;
    [[nodiscard]] bool read_i64(int64_t& out) noexcept;
    [[nodiscard]] bool read_u64(uint64_t& out) noexcept;
    [[nodiscard]] bool read_f32(float& out) noexcept;
    [[nodiscard]] bool read_f64(double& out) noexcept;

    [[nodiscard]] bool read_string(std::string& out);
    [[nodiscard]] bool skip_string() noexcept;
    [[nodiscard]] bool read_u8_sequence(std::vector<uint8_t>& out);
    [[nodiscard]] bool skip_u8_sequence() noexcept;

    template <typename T, std::size_t N, typename ReadFn>
    [[nodiscard]] bool read_array(std::array<T, N>& arr, ReadFn&& fn) {
        for (std::size_t i = 0; i < N; ++i) {
            if (!fn(*this, arr[i])) {
                valid_ = false;
                return false;
            }
        }
        return true;
    }

    template <typename T, typename ReadFn>
    [[nodiscard]] bool read_sequence(std::vector<T>& vec, std::size_t min_elem_bytes, ReadFn&& fn) {
        uint32_t count = 0U;
        if (!read_u32(count)) {
            return false;
        }
        const std::size_t elem_min = (min_elem_bytes == 0U) ? 1U : min_elem_bytes;
        if (static_cast<std::size_t>(count) > remaining() / elem_min) {
            valid_ = false;
            return false;
        }
        vec.clear();
        vec.reserve(static_cast<std::size_t>(count));
        for (uint32_t i = 0U; i < count; ++i) {
            T elem{};
            if (!fn(*this, elem)) {
                valid_ = false;
                return false;
            }
            vec.push_back(std::move(elem));
        }
        return true;
    }

  private:
    const uint8_t* data_{nullptr};
    std::size_t size_{0U};
    std::size_t pos_{0U};
    bool valid_{false};
};

} // namespace vbi::cdr
