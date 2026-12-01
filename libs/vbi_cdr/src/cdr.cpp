#include "vbi/cdr.hpp"

#include <cstring>

namespace vbi::cdr {

CdrWriter::CdrWriter() { reset(); }

void CdrWriter::reset() {
    buf_.clear();
    buf_.insert(buf_.end(), kCdrLeEncapsulation.begin(), kCdrLeEncapsulation.end());
}

void CdrWriter::reserve(std::size_t total_bytes) { buf_.reserve(total_bytes); }

std::vector<uint8_t> CdrWriter::take() {
    std::vector<uint8_t> out = std::move(buf_);
    reset();
    return out;
}

void CdrWriter::align(std::size_t alignment) {
    if (alignment <= 1U) {
        return;
    }
    const std::size_t pay = payload_offset();
    const std::size_t rem = pay % alignment;
    if (rem != 0U) {
        buf_.insert(buf_.end(), alignment - rem, 0x00U);
    }
}

void CdrWriter::write_bool(bool value) { write_u8(value ? 1U : 0U); }

void CdrWriter::write_i8(int8_t value) { write_u8(static_cast<uint8_t>(value)); }

void CdrWriter::write_u8(uint8_t value) { buf_.push_back(value); }

void CdrWriter::write_i16(int16_t value) {
    uint16_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    write_u16(bits);
}

void CdrWriter::write_u16(uint16_t value) {
    align(2U);
    buf_.push_back(static_cast<uint8_t>(value & 0xFFU));
    buf_.push_back(static_cast<uint8_t>((value >> 8U) & 0xFFU));
}

void CdrWriter::write_i32(int32_t value) {
    uint32_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    write_u32(bits);
}

void CdrWriter::write_u32(uint32_t value) {
    align(4U);
    buf_.push_back(static_cast<uint8_t>(value & 0xFFU));
    buf_.push_back(static_cast<uint8_t>((value >> 8U) & 0xFFU));
    buf_.push_back(static_cast<uint8_t>((value >> 16U) & 0xFFU));
    buf_.push_back(static_cast<uint8_t>((value >> 24U) & 0xFFU));
}

void CdrWriter::write_i64(int64_t value) {
    uint64_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    write_u64(bits);
}

void CdrWriter::write_u64(uint64_t value) {
    align(8U);
    for (unsigned shift = 0U; shift < 64U; shift += 8U) {
        buf_.push_back(static_cast<uint8_t>((value >> shift) & 0xFFULL));
    }
}

void CdrWriter::write_f32(float value) {
    uint32_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    write_u32(bits);
}

void CdrWriter::write_f64(double value) {
    uint64_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    write_u64(bits);
}

bool CdrWriter::write_string(std::string_view value) {
    if (value.size() >= static_cast<std::size_t>(std::numeric_limits<uint32_t>::max())) {
        return false;
    }
    const uint32_t wire_len = static_cast<uint32_t>(value.size() + 1U);
    write_u32(wire_len);
    if (!value.empty()) {
        const auto* raw = reinterpret_cast<const uint8_t*>(value.data());
        buf_.insert(buf_.end(), raw, raw + value.size());
    }
    buf_.push_back(0x00U);
    return true;
}

bool CdrWriter::write_u8_sequence(const std::vector<uint8_t>& value) {
    if (value.size() > static_cast<std::size_t>(std::numeric_limits<uint32_t>::max())) {
        return false;
    }
    write_u32(static_cast<uint32_t>(value.size()));
    if (!value.empty()) {
        buf_.insert(buf_.end(), value.begin(), value.end());
    }
    return true;
}

CdrReader::CdrReader(const uint8_t* data, std::size_t size) noexcept : data_(data), size_(size) {
    if (data_ == nullptr || size_ < kEncapsulationSize) {
        return;
    }
    if (data_[0] != kCdrLeEncapsulation[0] || data_[1] != kCdrLeEncapsulation[1] ||
        data_[2] != kCdrLeEncapsulation[2] || data_[3] != kCdrLeEncapsulation[3]) {
        return;
    }
    pos_ = kEncapsulationSize;
    valid_ = true;
}

bool CdrReader::align(std::size_t alignment) noexcept {
    if (!valid_ || alignment == 0U) {
        valid_ = false;
        return false;
    }
    if (alignment == 1U) {
        return true;
    }
    const std::size_t pay = pos_ - kEncapsulationSize;
    const std::size_t rem = pay % alignment;
    const std::size_t pad = (rem == 0U) ? 0U : (alignment - rem);
    if (pad > remaining()) {
        valid_ = false;
        return false;
    }
    pos_ += pad;
    return true;
}

bool CdrReader::read_bool(bool& out) noexcept {
    uint8_t byte = 0U;
    if (!read_u8(byte)) {
        return false;
    }
    out = (byte != 0U);
    return true;
}

bool CdrReader::read_i8(int8_t& out) noexcept {
    uint8_t byte = 0U;
    if (!read_u8(byte)) {
        return false;
    }
    std::memcpy(&out, &byte, sizeof(out));
    return true;
}

bool CdrReader::read_u8(uint8_t& out) noexcept {
    if (!valid_ || remaining() < 1U) {
        valid_ = false;
        return false;
    }
    out = data_[pos_];
    ++pos_;
    return true;
}

bool CdrReader::read_i16(int16_t& out) noexcept {
    uint16_t bits = 0U;
    if (!read_u16(bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(out));
    return true;
}

bool CdrReader::read_u16(uint16_t& out) noexcept {
    if (!align(2U) || remaining() < 2U) {
        valid_ = false;
        return false;
    }
    out = static_cast<uint16_t>(static_cast<uint16_t>(data_[pos_]) |
                                (static_cast<uint16_t>(data_[pos_ + 1U]) << 8U));
    pos_ += 2U;
    return true;
}

bool CdrReader::read_i32(int32_t& out) noexcept {
    uint32_t bits = 0U;
    if (!read_u32(bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(out));
    return true;
}

bool CdrReader::read_u32(uint32_t& out) noexcept {
    if (!align(4U) || remaining() < 4U) {
        valid_ = false;
        return false;
    }
    out = static_cast<uint32_t>(data_[pos_]) | (static_cast<uint32_t>(data_[pos_ + 1U]) << 8U) |
          (static_cast<uint32_t>(data_[pos_ + 2U]) << 16U) |
          (static_cast<uint32_t>(data_[pos_ + 3U]) << 24U);
    pos_ += 4U;
    return true;
}

bool CdrReader::read_i64(int64_t& out) noexcept {
    uint64_t bits = 0U;
    if (!read_u64(bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(out));
    return true;
}

bool CdrReader::read_u64(uint64_t& out) noexcept {
    if (!align(8U) || remaining() < 8U) {
        valid_ = false;
        return false;
    }
    uint64_t val = 0U;
    for (std::size_t i = 0U; i < 8U; ++i) {
        val |= (static_cast<uint64_t>(data_[pos_ + i]) << (i * 8U));
    }
    out = val;
    pos_ += 8U;
    return true;
}

bool CdrReader::read_f32(float& out) noexcept {
    uint32_t bits = 0U;
    if (!read_u32(bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(out));
    return true;
}

bool CdrReader::read_f64(double& out) noexcept {
    uint64_t bits = 0U;
    if (!read_u64(bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(out));
    return true;
}

bool CdrReader::read_string(std::string& out) {
    uint32_t len = 0U;
    if (!read_u32(len)) {
        return false;
    }
    if (len == 0U || static_cast<std::size_t>(len) > remaining()) {
        valid_ = false;
        return false;
    }
    const std::size_t str_bytes = static_cast<std::size_t>(len) - 1U;
    if (data_[pos_ + str_bytes] != 0U) {
        valid_ = false;
        return false;
    }
    out.assign(reinterpret_cast<const char*>(data_ + pos_), str_bytes);
    pos_ += static_cast<std::size_t>(len);
    return true;
}

bool CdrReader::skip_string() noexcept {
    uint32_t len = 0U;
    if (!read_u32(len)) {
        return false;
    }
    if (len == 0U || static_cast<std::size_t>(len) > remaining()) {
        valid_ = false;
        return false;
    }
    if (data_[pos_ + static_cast<std::size_t>(len) - 1U] != 0U) {
        valid_ = false;
        return false;
    }
    pos_ += static_cast<std::size_t>(len);
    return true;
}

bool CdrReader::read_u8_sequence(std::vector<uint8_t>& out) {
    uint32_t count = 0U;
    if (!read_u32(count)) {
        return false;
    }
    if (static_cast<std::size_t>(count) > remaining()) {
        valid_ = false;
        return false;
    }
    out.assign(data_ + pos_, data_ + pos_ + static_cast<std::size_t>(count));
    pos_ += static_cast<std::size_t>(count);
    return true;
}

bool CdrReader::skip_u8_sequence() noexcept {
    uint32_t count = 0U;
    if (!read_u32(count)) {
        return false;
    }
    if (static_cast<std::size_t>(count) > remaining()) {
        valid_ = false;
        return false;
    }
    pos_ += static_cast<std::size_t>(count);
    return true;
}

} // namespace vbi::cdr
