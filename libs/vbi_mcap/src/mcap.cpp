#include "vbi/mcap.hpp"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstring>
#include <limits>
#include <system_error>
#include <unistd.h>

#if defined(VBI_MCAP_HAVE_ZSTD) && VBI_MCAP_HAVE_ZSTD
#include <zstd.h>
#endif

namespace vbi::mcap {
namespace {

constexpr std::array<uint32_t, 256> make_crc32_table() noexcept {
    std::array<uint32_t, 256> table{};
    for (uint32_t i = 0U; i < 256U; ++i) {
        uint32_t c = i;
        for (int k = 0; k < 8; ++k) {
            if ((c & 1U) != 0U) {
                c = 0xEDB88320U ^ (c >> 1U);
            } else {
                c >>= 1U;
            }
        }
        table[i] = c;
    }
    return table;
}

constexpr std::array<uint32_t, 256> kCrc32Table = make_crc32_table();
constexpr std::size_t kIoBufferBytes = 65536U;
constexpr std::size_t kMessageHeaderBytes = 22U;
constexpr std::size_t kFooterBodyBytes = 20U;
constexpr std::size_t kFooterRecordTotalBytes = 1U + 8U + kFooterBodyBytes + 8U;

void append_u8(std::vector<uint8_t>& out, uint8_t v) { out.push_back(v); }

void append_u16(std::vector<uint8_t>& out, uint16_t v) {
    out.push_back(static_cast<uint8_t>(v & 0xFFU));
    out.push_back(static_cast<uint8_t>((v >> 8U) & 0xFFU));
}

void append_u32(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>(v & 0xFFU));
    out.push_back(static_cast<uint8_t>((v >> 8U) & 0xFFU));
    out.push_back(static_cast<uint8_t>((v >> 16U) & 0xFFU));
    out.push_back(static_cast<uint8_t>((v >> 24U) & 0xFFU));
}

void append_u64(std::vector<uint8_t>& out, uint64_t v) {
    for (unsigned shift = 0U; shift < 64U; shift += 8U) {
        out.push_back(static_cast<uint8_t>((v >> shift) & 0xFFU));
    }
}

void encode_u16(uint8_t* dst, uint16_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

void encode_u32(uint8_t* dst, uint32_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    dst[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    dst[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

void encode_u64(uint8_t* dst, uint64_t v) noexcept {
    for (std::size_t i = 0U; i < 8U; ++i) {
        dst[i] = static_cast<uint8_t>((v >> (i * 8U)) & 0xFFU);
    }
}

uint16_t decode_u16(const uint8_t* src) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(src[0]) |
                                 (static_cast<uint16_t>(src[1]) << 8U));
}

uint32_t decode_u32(const uint8_t* src) noexcept {
    return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8U) |
           (static_cast<uint32_t>(src[2]) << 16U) | (static_cast<uint32_t>(src[3]) << 24U);
}

uint64_t decode_u64(const uint8_t* src) noexcept {
    uint64_t v = 0U;
    for (std::size_t i = 0U; i < 8U; ++i) {
        v |= (static_cast<uint64_t>(src[i]) << (i * 8U));
    }
    return v;
}

bool append_string(std::vector<uint8_t>& out, std::string_view s) {
    if (s.size() > std::numeric_limits<uint32_t>::max()) {
        return false;
    }
    append_u32(out, static_cast<uint32_t>(s.size()));
    out.insert(out.end(), s.begin(), s.end());
    return true;
}

bool append_bytes(std::vector<uint8_t>& out, const std::vector<uint8_t>& b) {
    if (b.size() > std::numeric_limits<uint32_t>::max()) {
        return false;
    }
    append_u32(out, static_cast<uint32_t>(b.size()));
    out.insert(out.end(), b.begin(), b.end());
    return true;
}

bool append_string_map(std::vector<uint8_t>& out, const std::map<std::string, std::string>& m) {
    std::vector<uint8_t> tmp;
    for (const auto& kv : m) {
        if (!append_string(tmp, kv.first) || !append_string(tmp, kv.second)) {
            return false;
        }
    }
    if (tmp.size() > std::numeric_limits<uint32_t>::max()) {
        return false;
    }
    append_u32(out, static_cast<uint32_t>(tmp.size()));
    out.insert(out.end(), tmp.begin(), tmp.end());
    return true;
}

bool append_u16_u64_map(std::vector<uint8_t>& out, const std::map<uint16_t, uint64_t>& m) {
    const std::size_t byte_len = m.size() * 10U;
    if (byte_len > std::numeric_limits<uint32_t>::max()) {
        return false;
    }
    append_u32(out, static_cast<uint32_t>(byte_len));
    for (const auto& kv : m) {
        append_u16(out, kv.first);
        append_u64(out, kv.second);
    }
    return true;
}

class ByteReader {
  public:
    ByteReader(const uint8_t* data, std::size_t len) noexcept : data_(data), len_(len) {}

    [[nodiscard]] std::size_t remaining() const noexcept { return len_ - pos_; }
    [[nodiscard]] std::size_t position() const noexcept { return pos_; }
    [[nodiscard]] const uint8_t* current() const noexcept { return data_ + pos_; }

    bool read_u8(uint8_t& out) noexcept {
        if (remaining() < 1U) {
            return false;
        }
        out = data_[pos_++];
        return true;
    }

    bool read_u16(uint16_t& out) noexcept {
        if (remaining() < 2U) {
            return false;
        }
        out = decode_u16(data_ + pos_);
        pos_ += 2U;
        return true;
    }

    bool read_u32(uint32_t& out) noexcept {
        if (remaining() < 4U) {
            return false;
        }
        out = decode_u32(data_ + pos_);
        pos_ += 4U;
        return true;
    }

    bool read_u64(uint64_t& out) noexcept {
        if (remaining() < 8U) {
            return false;
        }
        out = decode_u64(data_ + pos_);
        pos_ += 8U;
        return true;
    }

    bool read_string(std::string& out) {
        uint32_t slen = 0U;
        if (!read_u32(slen) || remaining() < slen) {
            return false;
        }
        out.assign(reinterpret_cast<const char*>(data_ + pos_), slen);
        pos_ += slen;
        return true;
    }

    bool read_bytes(std::vector<uint8_t>& out) {
        uint32_t blen = 0U;
        if (!read_u32(blen) || remaining() < blen) {
            return false;
        }
        out.assign(data_ + pos_, data_ + pos_ + blen);
        pos_ += blen;
        return true;
    }

    bool read_string_map(std::map<std::string, std::string>& out) {
        out.clear();
        uint32_t mlen = 0U;
        if (!read_u32(mlen) || remaining() < mlen) {
            return false;
        }
        ByteReader sub(data_ + pos_, mlen);
        pos_ += mlen;
        while (sub.remaining() > 0U) {
            std::string k;
            std::string v;
            if (!sub.read_string(k) || !sub.read_string(v)) {
                return false;
            }
            out[std::move(k)] = std::move(v);
        }
        return true;
    }

    bool read_u16_u64_map(std::map<uint16_t, uint64_t>& out) {
        out.clear();
        uint32_t mlen = 0U;
        if (!read_u32(mlen) || remaining() < mlen || (mlen % 10U) != 0U) {
            return false;
        }
        ByteReader sub(data_ + pos_, mlen);
        pos_ += mlen;
        while (sub.remaining() > 0U) {
            uint16_t k = 0U;
            uint64_t v = 0U;
            if (!sub.read_u16(k) || !sub.read_u64(v)) {
                return false;
            }
            out[k] = v;
        }
        return true;
    }

    bool read_u64_slice(const uint8_t*& ptr, std::size_t& slice_len) noexcept {
        uint64_t blen = 0U;
        if (!read_u64(blen) || blen > remaining() ||
            blen > static_cast<uint64_t>(std::numeric_limits<std::size_t>::max())) {
            return false;
        }
        slice_len = static_cast<std::size_t>(blen);
        ptr = data_ + pos_;
        pos_ += slice_len;
        return true;
    }

    bool skip(std::size_t n) noexcept {
        if (remaining() < n) {
            return false;
        }
        pos_ += n;
        return true;
    }

  private:
    const uint8_t* data_;
    std::size_t len_;
    std::size_t pos_{0U};
};

Status encode_schema(const Schema& s, std::vector<uint8_t>& body) {
    body.clear();
    append_u16(body, s.id);
    if (!append_string(body, s.name) || !append_string(body, s.encoding) ||
        !append_bytes(body, s.data)) {
        return Status::Error("schema field exceeds uint32 length");
    }
    return Status::Ok();
}

Status encode_channel(const Channel& ch, std::vector<uint8_t>& body) {
    body.clear();
    append_u16(body, ch.id);
    append_u16(body, ch.schema_id);
    if (!append_string(body, ch.topic) || !append_string(body, ch.message_encoding) ||
        !append_string_map(body, ch.metadata)) {
        return Status::Error("channel field exceeds uint32 length");
    }
    return Status::Ok();
}

Status encode_statistics(const Statistics& st, std::vector<uint8_t>& body) {
    body.clear();
    append_u64(body, st.message_count);
    append_u16(body, st.schema_count);
    append_u32(body, st.channel_count);
    append_u32(body, st.attachment_count);
    append_u32(body, st.metadata_count);
    append_u32(body, st.chunk_count);
    append_u64(body, st.message_start_time);
    append_u64(body, st.message_end_time);
    if (!append_u16_u64_map(body, st.channel_message_counts)) {
        return Status::Error("statistics channel map exceeds uint32 length");
    }
    return Status::Ok();
}

Status encode_chunk_index(const ChunkIndex& ci, std::vector<uint8_t>& body) {
    body.clear();
    append_u64(body, ci.message_start_time);
    append_u64(body, ci.message_end_time);
    append_u64(body, ci.chunk_start_offset);
    append_u64(body, ci.chunk_length);
    if (!append_u16_u64_map(body, ci.message_index_offsets)) {
        return Status::Error("chunk_index message_index_offsets exceeds uint32 length");
    }
    append_u64(body, ci.message_index_length);
    if (!append_string(body, ci.compression)) {
        return Status::Error("chunk_index compression exceeds uint32 length");
    }
    append_u64(body, ci.compressed_size);
    append_u64(body, ci.uncompressed_size);
    return Status::Ok();
}

Status encode_message_index(uint16_t channel_id,
                            std::vector<std::pair<uint64_t, uint64_t>>& entries,
                            std::vector<uint8_t>& body) {
    body.clear();
    std::stable_sort(entries.begin(), entries.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
    const std::size_t arr_bytes = entries.size() * 16U;
    if (arr_bytes > std::numeric_limits<uint32_t>::max()) {
        return Status::Error("message_index records exceed uint32 length");
    }
    append_u16(body, channel_id);
    append_u32(body, static_cast<uint32_t>(arr_bytes));
    for (const auto& kv : entries) {
        append_u64(body, kv.first);
        append_u64(body, kv.second);
    }
    return Status::Ok();
}

void encode_summary_offset(const SummaryOffset& so, std::vector<uint8_t>& body) {
    body.clear();
    append_u8(body, so.group_opcode);
    append_u64(body, so.group_start);
    append_u64(body, so.group_length);
}

Status encode_metadata(const Metadata& meta, std::vector<uint8_t>& body) {
    body.clear();
    if (!append_string(body, meta.name) || !append_string_map(body, meta.metadata)) {
        return Status::Error("metadata field exceeds uint32 length");
    }
    return Status::Ok();
}

Status encode_metadata_index(const MetadataIndex& mi, std::vector<uint8_t>& body) {
    body.clear();
    append_u64(body, mi.offset);
    append_u64(body, mi.length);
    if (!append_string(body, mi.name)) {
        return Status::Error("metadata_index name exceeds uint32 length");
    }
    return Status::Ok();
}

Status encode_attachment(const Attachment& att, bool compute_crc, std::vector<uint8_t>& body) {
    body.clear();
    append_u64(body, att.log_time);
    append_u64(body, att.create_time);
    if (!append_string(body, att.name) || !append_string(body, att.media_type)) {
        return Status::Error("attachment header string exceeds uint32 length");
    }
    append_u64(body, static_cast<uint64_t>(att.data.size()));
    body.insert(body.end(), att.data.begin(), att.data.end());
    const uint32_t att_crc = compute_crc ? crc32(body.data(), body.size()) : att.crc;
    append_u32(body, att_crc);
    return Status::Ok();
}

Status encode_attachment_index(const AttachmentIndex& ai, std::vector<uint8_t>& body) {
    body.clear();
    append_u64(body, ai.offset);
    append_u64(body, ai.length);
    append_u64(body, ai.log_time);
    append_u64(body, ai.create_time);
    append_u64(body, ai.data_size);
    if (!append_string(body, ai.name) || !append_string(body, ai.media_type)) {
        return Status::Error("attachment_index string exceeds uint32 length");
    }
    return Status::Ok();
}

Status decode_header(const uint8_t* data, std::size_t len, Header& out) {
    ByteReader r(data, len);
    if (!r.read_string(out.profile) || !r.read_string(out.library) || r.remaining() != 0U) {
        return Status::Error("malformed Header record");
    }
    return Status::Ok();
}

Status decode_schema(const uint8_t* data, std::size_t len, Schema& out) {
    ByteReader r(data, len);
    if (!r.read_u16(out.id) || !r.read_string(out.name) || !r.read_string(out.encoding) ||
        !r.read_bytes(out.data) || r.remaining() != 0U) {
        return Status::Error("malformed Schema record");
    }
    if (out.id == 0U) {
        return Status::Error("invalid Schema id 0");
    }
    return Status::Ok();
}

Status decode_channel(const uint8_t* data, std::size_t len, Channel& out) {
    ByteReader r(data, len);
    if (!r.read_u16(out.id) || !r.read_u16(out.schema_id) || !r.read_string(out.topic) ||
        !r.read_string(out.message_encoding) || !r.read_string_map(out.metadata) ||
        r.remaining() != 0U) {
        return Status::Error("malformed Channel record");
    }
    return Status::Ok();
}

Status decode_message(const uint8_t* data, std::size_t len, Message& out) {
    if (len < kMessageHeaderBytes) {
        return Status::Error("truncated Message record");
    }
    ByteReader r(data, len);
    if (!r.read_u16(out.channel_id) || !r.read_u32(out.sequence) || !r.read_u64(out.log_time) ||
        !r.read_u64(out.publish_time)) {
        return Status::Error("malformed Message header");
    }
    const std::size_t payload_len = r.remaining();
    out.data.assign(r.current(), r.current() + payload_len);
    return Status::Ok();
}

Status decode_statistics(const uint8_t* data, std::size_t len, Statistics& out) {
    ByteReader r(data, len);
    if (!r.read_u64(out.message_count) || !r.read_u16(out.schema_count) ||
        !r.read_u32(out.channel_count) || !r.read_u32(out.attachment_count) ||
        !r.read_u32(out.metadata_count) || !r.read_u32(out.chunk_count) ||
        !r.read_u64(out.message_start_time) || !r.read_u64(out.message_end_time) ||
        !r.read_u16_u64_map(out.channel_message_counts) || r.remaining() != 0U) {
        return Status::Error("malformed Statistics record");
    }
    return Status::Ok();
}

Status decode_chunk_index(const uint8_t* data, std::size_t len, ChunkIndex& out) {
    ByteReader r(data, len);
    if (!r.read_u64(out.message_start_time) || !r.read_u64(out.message_end_time) ||
        !r.read_u64(out.chunk_start_offset) || !r.read_u64(out.chunk_length) ||
        !r.read_u16_u64_map(out.message_index_offsets) || !r.read_u64(out.message_index_length) ||
        !r.read_string(out.compression) || !r.read_u64(out.compressed_size) ||
        !r.read_u64(out.uncompressed_size) || r.remaining() != 0U) {
        return Status::Error("malformed ChunkIndex record");
    }
    return Status::Ok();
}

Status decompress_and_verify_chunk(const uint8_t* body, std::size_t body_len,
                                   std::vector<uint8_t>& out_records) {
    ByteReader r(body, body_len);
    uint64_t start_t = 0U;
    uint64_t end_t = 0U;
    uint64_t uncomp_size = 0U;
    uint32_t uncomp_crc = 0U;
    std::string compression;
    const uint8_t* comp_ptr = nullptr;
    std::size_t comp_len = 0U;
    if (!r.read_u64(start_t) || !r.read_u64(end_t) || !r.read_u64(uncomp_size) ||
        !r.read_u32(uncomp_crc) || !r.read_string(compression) ||
        !r.read_u64_slice(comp_ptr, comp_len) || r.remaining() != 0U) {
        return Status::Error("malformed Chunk record");
    }
    (void)start_t;
    (void)end_t;

    if (uncomp_size > 512ULL * 1024ULL * 1024ULL) {
        return Status::Error("Chunk uncompressed_size exceeds 512 MiB safety limit");
    }

    if (compression.empty() || compression == "none") {
        if (comp_len != uncomp_size) {
            return Status::Error("Chunk uncompressed_size mismatch");
        }
        out_records.assign(comp_ptr, comp_ptr + comp_len);
    } else if (compression == "zstd") {
#if defined(VBI_MCAP_HAVE_ZSTD) && VBI_MCAP_HAVE_ZSTD
        out_records.resize(static_cast<std::size_t>(uncomp_size));
        if (uncomp_size > 0U || comp_len > 0U) {
            const std::size_t dres =
                ZSTD_decompress(out_records.data(), out_records.size(), comp_ptr, comp_len);
            if (ZSTD_isError(dres) || dres != uncomp_size) {
                return Status::Error("Chunk zstd decompression failed or size mismatch");
            }
        }
#else
        return Status::Error("zstd chunk compression not supported (built without libzstd)");
#endif
    } else {
        return Status::Error("compressed chunks are not supported: " + compression);
    }

    if (uncomp_crc != 0U && crc32(out_records.data(), out_records.size()) != uncomp_crc) {
        return Status::Error("Chunk uncompressed CRC-32 mismatch");
    }
    return Status::Ok();
}

Status decode_summary_offset(const uint8_t* data, std::size_t len, SummaryOffset& out) {
    ByteReader r(data, len);
    if (!r.read_u8(out.group_opcode) || !r.read_u64(out.group_start) ||
        !r.read_u64(out.group_length) || r.remaining() != 0U) {
        return Status::Error("malformed SummaryOffset record");
    }
    return Status::Ok();
}

Status decode_metadata(const uint8_t* data, std::size_t len, Metadata& out) {
    ByteReader r(data, len);
    if (!r.read_string(out.name) || !r.read_string_map(out.metadata) || r.remaining() != 0U) {
        return Status::Error("malformed Metadata record");
    }
    return Status::Ok();
}

Status decode_metadata_index(const uint8_t* data, std::size_t len, MetadataIndex& out) {
    ByteReader r(data, len);
    if (!r.read_u64(out.offset) || !r.read_u64(out.length) || !r.read_string(out.name) ||
        r.remaining() != 0U) {
        return Status::Error("malformed MetadataIndex record");
    }
    return Status::Ok();
}

Status decode_attachment(const uint8_t* data, std::size_t len, bool validate_crc, Attachment& out) {
    ByteReader r(data, len);
    const uint8_t* payload_ptr = nullptr;
    std::size_t payload_len = 0U;
    if (!r.read_u64(out.log_time) || !r.read_u64(out.create_time) || !r.read_string(out.name) ||
        !r.read_string(out.media_type) || !r.read_u64_slice(payload_ptr, payload_len)) {
        return Status::Error("malformed Attachment record");
    }
    const std::size_t crc_input_len = r.position();
    if (!r.read_u32(out.crc) || r.remaining() != 0U) {
        return Status::Error("malformed Attachment CRC trailer");
    }
    if (validate_crc && out.crc != 0U) {
        if (crc32(data, crc_input_len) != out.crc) {
            return Status::Error("MCAP attachment CRC-32 mismatch");
        }
    }
    if (payload_len > 0U && payload_ptr != nullptr) {
        out.data.assign(payload_ptr, payload_ptr + payload_len);
    } else {
        out.data.clear();
    }
    return Status::Ok();
}

Status decode_attachment_index(const uint8_t* data, std::size_t len, AttachmentIndex& out) {
    ByteReader r(data, len);
    if (!r.read_u64(out.offset) || !r.read_u64(out.length) || !r.read_u64(out.log_time) ||
        !r.read_u64(out.create_time) || !r.read_u64(out.data_size) || !r.read_string(out.name) ||
        !r.read_string(out.media_type) || r.remaining() != 0U) {
        return Status::Error("malformed AttachmentIndex record");
    }
    return Status::Ok();
}

Status fseek_u64(std::FILE* f, uint64_t offset) {
    if (offset > static_cast<uint64_t>(std::numeric_limits<off_t>::max())) {
        return Status::Error("file offset exceeds off_t range");
    }
    if (::fseeko(f, static_cast<off_t>(offset), SEEK_SET) != 0) {
        return Status::Error(std::string("fseeko failed: ") + std::strerror(errno));
    }
    return Status::Ok();
}

void fsync_parent_dir(const std::filesystem::path& target) noexcept {
    const auto parent = target.parent_path();
    const std::filesystem::path dir = parent.empty() ? std::filesystem::path(".") : parent;
    std::FILE* df = std::fopen(dir.c_str(), "rb");
    if (df != nullptr) {
        (void)::fsync(::fileno(df));
        std::fclose(df);
    }
}

std::string_view trim(std::string_view s) noexcept {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\r')) {
        s.remove_prefix(1U);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\r')) {
        s.remove_suffix(1U);
    }
    return s;
}

std::string_view strip_comment(std::string_view s) noexcept {
    bool in_single = false;
    bool in_double = false;
    for (std::size_t i = 0U; i < s.size(); ++i) {
        const char c = s[i];
        if (c == '\'' && !in_double) {
            in_single = !in_single;
        } else if (c == '"' && !in_single) {
            in_double = !in_double;
        } else if (c == '#' && !in_single && !in_double) {
            return s.substr(0U, i);
        }
    }
    return s;
}

bool unquote_yaml_scalar(std::string_view raw, std::string& out) {
    raw = trim(raw);
    if (raw.size() >= 2U && ((raw.front() == '"' && raw.back() == '"') ||
                             (raw.front() == '\'' && raw.back() == '\''))) {
        out.assign(raw.substr(1U, raw.size() - 2U));
        return true;
    }
    if (!raw.empty() &&
        (raw.front() == '"' || raw.front() == '\'' || raw.back() == '"' || raw.back() == '\'')) {
        return false;
    }
    out.assign(raw);
    return true;
}

bool parse_strict_u64(std::string_view raw, uint64_t& out) {
    std::string unquoted;
    if (!unquote_yaml_scalar(raw, unquoted) || unquoted.empty()) {
        return false;
    }
    for (char c : unquoted) {
        if (c < '0' || c > '9') {
            return false;
        }
    }
    const char* begin = unquoted.data();
    const char* end = begin + unquoted.size();
    auto [ptr, ec] = std::from_chars(begin, end, out);
    return ec == std::errc{} && ptr == end;
}

bool parse_strict_nonneg_double(std::string_view raw, double& out) {
    std::string unquoted;
    if (!unquote_yaml_scalar(raw, unquoted) || unquoted.empty()) {
        return false;
    }
    errno = 0;
    char* endptr = nullptr;
    const double val = std::strtod(unquoted.c_str(), &endptr);
    if (errno != 0 || endptr != unquoted.c_str() + unquoted.size() || !std::isfinite(val) ||
        val < 0.0) {
        return false;
    }
    out = val;
    return true;
}

bool parse_strict_bool(std::string_view raw, bool& out) {
    std::string unquoted;
    if (!unquote_yaml_scalar(raw, unquoted)) {
        return false;
    }
    if (unquoted == "true") {
        out = true;
        return true;
    }
    if (unquoted == "false") {
        out = false;
        return true;
    }
    return false;
}

Status assign_topic_field(TopicProfileEntry& entry, std::string_view key, std::string_view val,
                          std::size_t line_no) {
    if (key == "name") {
        if (!unquote_yaml_scalar(val, entry.name) || entry.name.empty()) {
            return Status::Error("invalid topic 'name' at line " + std::to_string(line_no));
        }
    } else if (key == "required") {
        if (!parse_strict_bool(val, entry.required)) {
            return Status::Error("invalid topic 'required' boolean at line " +
                                 std::to_string(line_no));
        }
    } else if (key == "schema") {
        if (!unquote_yaml_scalar(val, entry.schema)) {
            return Status::Error("invalid topic 'schema' at line " + std::to_string(line_no));
        }
    } else if (key == "encoding") {
        if (!unquote_yaml_scalar(val, entry.encoding)) {
            return Status::Error("invalid topic 'encoding' at line " + std::to_string(line_no));
        }
    } else {
        return Status::Error("unknown topic field '" + std::string(key) + "' at line " +
                             std::to_string(line_no));
    }
    return Status::Ok();
}

Status parse_flow_topic_map(std::string_view flow, TopicProfileEntry& entry, std::size_t line_no) {
    flow = trim(flow);
    if (flow.size() < 2U || flow.front() != '{' || flow.back() != '}') {
        return Status::Error("malformed inline topic map at line " + std::to_string(line_no));
    }
    flow = flow.substr(1U, flow.size() - 2U);
    std::size_t pos = 0U;
    while (pos <= flow.size()) {
        std::size_t comma = std::string_view::npos;
        bool in_single = false;
        bool in_double = false;
        for (std::size_t i = pos; i < flow.size(); ++i) {
            const char c = flow[i];
            if (c == '\'' && !in_double) {
                in_single = !in_single;
            } else if (c == '"' && !in_single) {
                in_double = !in_double;
            } else if (c == ',' && !in_single && !in_double) {
                comma = i;
                break;
            }
        }
        const std::string_view raw_item =
            (comma == std::string_view::npos) ? flow.substr(pos) : flow.substr(pos, comma - pos);
        const std::string_view item = trim(raw_item);
        if (!item.empty()) {
            const std::size_t colon = item.find(':');
            if (colon == std::string_view::npos) {
                return Status::Error("missing ':' in inline topic map at line " +
                                     std::to_string(line_no));
            }
            const std::string_view k = trim(item.substr(0U, colon));
            const std::string_view v = trim(item.substr(colon + 1U));
            Status st = assign_topic_field(entry, k, v, line_no);
            if (!st) {
                return st;
            }
        } else if (comma != std::string_view::npos) {
            return Status::Error("empty entry in inline topic map at line " +
                                 std::to_string(line_no));
        }
        if (comma == std::string_view::npos) {
            break;
        }
        pos = comma + 1U;
    }
    return Status::Ok();
}

} // namespace

void Crc32::update(const uint8_t* data, std::size_t len) noexcept {
    if (data == nullptr || len == 0U) {
        return;
    }
    uint32_t c = state_;
    for (std::size_t i = 0U; i < len; ++i) {
        c = kCrc32Table[(c ^ data[i]) & 0xFFU] ^ (c >> 8U);
    }
    state_ = c;
}

void Crc32::update(uint8_t byte) noexcept {
    state_ = kCrc32Table[(state_ ^ byte) & 0xFFU] ^ (state_ >> 8U);
}

uint32_t crc32(const uint8_t* data, std::size_t len) noexcept {
    Crc32 hasher;
    hasher.update(data, len);
    return hasher.finalize();
}

Writer::~Writer() {
    if (file_ != nullptr) {
        abort();
    }
}

void Writer::cleanup_open_handle() noexcept {
    if (file_ != nullptr) {
        std::fclose(file_);
        file_ = nullptr;
    }
}

void Writer::reset_chunk_state() noexcept {
    chunk_buf_.clear();
    chunk_msg_offsets_.clear();
    chunk_has_messages_ = false;
    chunk_start_time_ = 0U;
    chunk_end_time_ = 0U;
}

void Writer::abort() noexcept {
    const bool remove_partial = (file_ != nullptr) && opts_.atomic_partial && !write_path_.empty();
    cleanup_open_handle();
    if (remove_partial) {
        std::error_code ec;
        std::filesystem::remove(write_path_, ec);
    }
    pos_ = 0U;
    resolved_compression_.clear();
    schemas_.clear();
    channels_.clear();
    schema_order_.clear();
    channel_order_.clear();
    chunk_indexes_.clear();
    attachment_indexes_.clear();
    metadata_indexes_.clear();
    reset_chunk_state();
    stats_ = Statistics{};
}

void Writer::append_record_to_chunk(RecordOpcode opcode, const std::vector<uint8_t>& body) {
    uint8_t hdr[9];
    hdr[0] = static_cast<uint8_t>(opcode);
    encode_u64(hdr + 1, static_cast<uint64_t>(body.size()));
    chunk_buf_.insert(chunk_buf_.end(), hdr, hdr + sizeof(hdr));
    chunk_buf_.insert(chunk_buf_.end(), body.begin(), body.end());
}

Status Writer::flush_chunk() {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }
    if (chunk_buf_.empty()) {
        return Status::Ok();
    }

    const uint64_t start_t = chunk_has_messages_ ? chunk_start_time_ : 0U;
    const uint64_t end_t = chunk_has_messages_ ? chunk_end_time_ : 0U;
    const uint64_t uncomp_size = static_cast<uint64_t>(chunk_buf_.size());
    const uint32_t uncomp_crc =
        opts_.compute_data_crc ? crc32(chunk_buf_.data(), chunk_buf_.size()) : 0U;

    const uint8_t* rec_ptr = chunk_buf_.data();
    std::size_t rec_len = chunk_buf_.size();
    std::vector<uint8_t> compressed_buf;

#if defined(VBI_MCAP_HAVE_ZSTD) && VBI_MCAP_HAVE_ZSTD
    if (resolved_compression_ == "zstd") {
        const std::size_t bound = ZSTD_compressBound(chunk_buf_.size());
        if (ZSTD_isError(bound)) {
            return Status::Error("zstd compress bound failed");
        }
        compressed_buf.resize(bound);
        const std::size_t csize = ZSTD_compress(compressed_buf.data(), compressed_buf.size(),
                                                chunk_buf_.data(), chunk_buf_.size(), 1);
        if (ZSTD_isError(csize)) {
            return Status::Error(std::string("zstd compression failed: ") +
                                 ZSTD_getErrorName(csize));
        }
        compressed_buf.resize(csize);
        rec_ptr = compressed_buf.data();
        rec_len = compressed_buf.size();
    }
#endif

    std::vector<uint8_t> chunk_prefix;
    append_u64(chunk_prefix, start_t);
    append_u64(chunk_prefix, end_t);
    append_u64(chunk_prefix, uncomp_size);
    append_u32(chunk_prefix, uncomp_crc);
    if (!append_string(chunk_prefix, resolved_compression_)) {
        return Status::Error("chunk compression name exceeds uint32 length");
    }
    append_u64(chunk_prefix, static_cast<uint64_t>(rec_len));

    const uint64_t chunk_start_offset = pos_;
    uint8_t rec_hdr[9];
    rec_hdr[0] = static_cast<uint8_t>(RecordOpcode::kChunk);
    encode_u64(rec_hdr + 1, static_cast<uint64_t>(chunk_prefix.size() + rec_len));
    Status st = write_raw(rec_hdr, sizeof(rec_hdr), true, false);
    if (!st) {
        return st;
    }
    st = write_raw(chunk_prefix.data(), chunk_prefix.size(), true, false);
    if (!st) {
        return st;
    }
    st = write_raw(rec_ptr, rec_len, true, false);
    if (!st) {
        return st;
    }
    const uint64_t chunk_length = pos_ - chunk_start_offset;

    const uint64_t msg_idx_start = pos_;
    std::map<uint16_t, uint64_t> msg_idx_offsets;
    std::vector<uint8_t> idx_body;
    for (auto& kv : chunk_msg_offsets_) {
        if (kv.second.empty()) {
            continue;
        }
        msg_idx_offsets[kv.first] = pos_;
        st = encode_message_index(kv.first, kv.second, idx_body);
        if (!st) {
            return st;
        }
        st = write_record(RecordOpcode::kMessageIndex, idx_body, true, false);
        if (!st) {
            return st;
        }
    }
    const uint64_t msg_idx_len = pos_ - msg_idx_start;

    ChunkIndex ci;
    ci.message_start_time = start_t;
    ci.message_end_time = end_t;
    ci.chunk_start_offset = chunk_start_offset;
    ci.chunk_length = chunk_length;
    ci.message_index_offsets = std::move(msg_idx_offsets);
    ci.message_index_length = msg_idx_len;
    ci.compression = resolved_compression_;
    ci.compressed_size = static_cast<uint64_t>(rec_len);
    ci.uncompressed_size = uncomp_size;
    chunk_indexes_.push_back(std::move(ci));
    ++stats_.chunk_count;

    reset_chunk_state();
    return Status::Ok();
}

Status Writer::write_raw(const uint8_t* data, std::size_t len, bool update_data_crc,
                         bool update_summary_crc) {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }
    if (len == 0U) {
        return Status::Ok();
    }
    if (std::fwrite(data, 1U, len, file_) != len) {
        return Status::Error(std::string("fwrite failed: ") + std::strerror(errno));
    }
    if (update_data_crc && opts_.compute_data_crc) {
        data_crc_.update(data, len);
    }
    if (update_summary_crc && opts_.compute_summary_crc) {
        summary_crc_.update(data, len);
    }
    pos_ += len;
    return Status::Ok();
}

Status Writer::write_record(RecordOpcode opcode, const std::vector<uint8_t>& body,
                            bool update_data_crc, bool update_summary_crc) {
    uint8_t hdr[9];
    hdr[0] = static_cast<uint8_t>(opcode);
    encode_u64(hdr + 1, static_cast<uint64_t>(body.size()));
    Status st = write_raw(hdr, sizeof(hdr), update_data_crc, update_summary_crc);
    if (!st) {
        return st;
    }
    return write_raw(body.data(), body.size(), update_data_crc, update_summary_crc);
}

Status Writer::write_message_record(uint16_t channel_id, uint32_t sequence, uint64_t log_time,
                                    uint64_t publish_time, const uint8_t* data, std::size_t size) {
    if (size > 0U && data == nullptr) {
        return Status::Error("null message payload with non-zero size");
    }
    uint8_t hdr[31];
    hdr[0] = static_cast<uint8_t>(RecordOpcode::kMessage);
    encode_u64(hdr + 1, static_cast<uint64_t>(kMessageHeaderBytes) + size);
    encode_u16(hdr + 9, channel_id);
    encode_u32(hdr + 11, sequence);
    encode_u64(hdr + 15, log_time);
    encode_u64(hdr + 23, publish_time);

    if (opts_.use_chunks) {
        const uint64_t rel_offset = static_cast<uint64_t>(chunk_buf_.size());
        chunk_buf_.insert(chunk_buf_.end(), hdr, hdr + sizeof(hdr));
        if (size > 0U) {
            chunk_buf_.insert(chunk_buf_.end(), data, data + size);
        }
        chunk_msg_offsets_[channel_id].emplace_back(log_time, rel_offset);
        if (!chunk_has_messages_) {
            chunk_has_messages_ = true;
            chunk_start_time_ = log_time;
            chunk_end_time_ = log_time;
        } else {
            chunk_start_time_ = std::min(chunk_start_time_, log_time);
            chunk_end_time_ = std::max(chunk_end_time_, log_time);
        }
        if (opts_.chunk_size_bytes > 0U && chunk_buf_.size() >= opts_.chunk_size_bytes) {
            return flush_chunk();
        }
        return Status::Ok();
    }

    Status st = write_raw(hdr, sizeof(hdr), true, false);
    if (!st) {
        return st;
    }
    return write_raw(data, size, true, false);
}

Status Writer::open(const std::filesystem::path& path, const WriterOptions& opts) {
    if (file_ != nullptr) {
        return Status::Error("writer already open");
    }
    if (path.empty()) {
        return Status::Error("output path cannot be empty");
    }

    if (opts.compression == "auto") {
#if defined(VBI_MCAP_HAVE_ZSTD) && VBI_MCAP_HAVE_ZSTD
        resolved_compression_ = "zstd";
#else
        resolved_compression_.clear();
#endif
    } else if (opts.compression == "none" || opts.compression.empty()) {
        resolved_compression_.clear();
    } else if (opts.compression == "zstd") {
#if defined(VBI_MCAP_HAVE_ZSTD) && VBI_MCAP_HAVE_ZSTD
        resolved_compression_ = "zstd";
#else
        return Status::Error("zstd compression requested but vbi_mcap built without libzstd");
#endif
    } else {
        return Status::Error("unsupported MCAP compression mode: " + opts.compression);
    }

    opts_ = opts;
    final_path_ = path;
    write_path_ = opts_.atomic_partial ? std::filesystem::path(path.string() + ".partial") : path;

    std::error_code ec;
    const auto parent = write_path_.parent_path();
    if (!parent.empty()) {
        std::filesystem::create_directories(parent, ec);
        if (ec) {
            return Status::Error("failed to create output directory '" + parent.string() +
                                 "': " + ec.message());
        }
    }

    file_ = std::fopen(write_path_.c_str(), "wb");
    if (file_ == nullptr) {
        return Status::Error("failed to open '" + write_path_.string() +
                             "': " + std::strerror(errno));
    }
    std::setvbuf(file_, nullptr, _IOFBF, kIoBufferBytes);

    pos_ = 0U;
    data_crc_.reset();
    summary_crc_.reset();
    next_schema_id_ = 1U;
    next_channel_id_ = 1U;
    schemas_.clear();
    channels_.clear();
    schema_order_.clear();
    channel_order_.clear();
    chunk_indexes_.clear();
    attachment_indexes_.clear();
    metadata_indexes_.clear();
    reset_chunk_state();
    stats_ = Statistics{};

    // Leading MCAP magic is part of data_section_crc per MCAP v0 spec.
    Status st = write_raw(kMagic.data(), kMagic.size(), true, false);
    if (!st) {
        abort();
        return st;
    }

    std::vector<uint8_t> body;
    if (!append_string(body, opts_.profile) || !append_string(body, opts_.library)) {
        abort();
        return Status::Error("header strings exceed uint32 length");
    }
    st = write_record(RecordOpcode::kHeader, body, true, false);
    if (!st) {
        abort();
        return st;
    }
    return Status::Ok();
}

Status Writer::add_schema(Schema& schema) {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }
    if (schema.id == 0U) {
        while (schemas_.find(next_schema_id_) != schemas_.end()) {
            if (next_schema_id_ == std::numeric_limits<uint16_t>::max()) {
                return Status::Error("schema id space exhausted");
            }
            ++next_schema_id_;
        }
        schema.id = next_schema_id_;
        if (next_schema_id_ < std::numeric_limits<uint16_t>::max()) {
            ++next_schema_id_;
        }
    } else if (schemas_.find(schema.id) != schemas_.end()) {
        return Status::Error("duplicate schema id " + std::to_string(schema.id));
    }

    std::vector<uint8_t> body;
    Status st = encode_schema(schema, body);
    if (!st) {
        return st;
    }
    if (opts_.use_chunks) {
        append_record_to_chunk(RecordOpcode::kSchema, body);
    } else {
        st = write_record(RecordOpcode::kSchema, body, true, false);
        if (!st) {
            return st;
        }
    }
    schemas_.emplace(schema.id, schema);
    schema_order_.push_back(schema.id);
    stats_.schema_count = static_cast<uint16_t>(schemas_.size());
    return Status::Ok();
}

Status Writer::add_channel(Channel& channel) {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }
    if (channel.id == 0U) {
        while (channels_.find(next_channel_id_) != channels_.end()) {
            if (next_channel_id_ == std::numeric_limits<uint16_t>::max()) {
                return Status::Error("channel id space exhausted");
            }
            ++next_channel_id_;
        }
        channel.id = next_channel_id_;
        if (next_channel_id_ < std::numeric_limits<uint16_t>::max()) {
            ++next_channel_id_;
        }
    }
    return add_channel_with_id(channel);
}

Status Writer::add_channel_with_id(const Channel& channel) {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }
    if (channel.schema_id != 0U && schemas_.find(channel.schema_id) == schemas_.end()) {
        return Status::Error("unknown schema id " + std::to_string(channel.schema_id));
    }
    if (channels_.find(channel.id) != channels_.end()) {
        return Status::Error("duplicate channel id " + std::to_string(channel.id));
    }

    std::vector<uint8_t> body;
    Status st = encode_channel(channel, body);
    if (!st) {
        return st;
    }
    if (opts_.use_chunks) {
        append_record_to_chunk(RecordOpcode::kChannel, body);
    } else {
        st = write_record(RecordOpcode::kChannel, body, true, false);
        if (!st) {
            return st;
        }
    }
    channels_.emplace(channel.id, channel);
    channel_order_.push_back(channel.id);
    stats_.channel_count = static_cast<uint32_t>(channels_.size());
    return Status::Ok();
}

Status Writer::write_message(const Message& msg) {
    return write_message(msg.channel_id, msg.sequence, msg.log_time, msg.publish_time,
                         msg.data.data(), msg.data.size());
}

Status Writer::write_message(uint16_t channel_id, uint32_t sequence, uint64_t log_time,
                             uint64_t publish_time, const uint8_t* data, std::size_t size) {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }
    if (channels_.find(channel_id) == channels_.end()) {
        return Status::Error("unknown channel id " + std::to_string(channel_id));
    }

    Status st = write_message_record(channel_id, sequence, log_time, publish_time, data, size);
    if (!st) {
        return st;
    }

    if (stats_.message_count == 0U) {
        stats_.message_start_time = log_time;
        stats_.message_end_time = log_time;
    } else {
        stats_.message_start_time = std::min(stats_.message_start_time, log_time);
        stats_.message_end_time = std::max(stats_.message_end_time, log_time);
    }
    ++stats_.message_count;
    ++stats_.channel_message_counts[channel_id];
    return Status::Ok();
}

Status Writer::add_metadata(const Metadata& metadata) {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }
    if (opts_.use_chunks && !chunk_buf_.empty()) {
        Status cst = flush_chunk();
        if (!cst) {
            return cst;
        }
    }
    std::vector<uint8_t> body;
    Status st = encode_metadata(metadata, body);
    if (!st) {
        return st;
    }
    const uint64_t rec_offset = pos_;
    st = write_record(RecordOpcode::kMetadata, body, true, false);
    if (!st) {
        return st;
    }
    MetadataIndex mi;
    mi.offset = rec_offset;
    mi.length = pos_ - rec_offset;
    mi.name = metadata.name;
    metadata_indexes_.push_back(std::move(mi));
    ++stats_.metadata_count;
    return Status::Ok();
}

Status Writer::add_attachment(const Attachment& attachment) {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }
    if (opts_.use_chunks && !chunk_buf_.empty()) {
        Status cst = flush_chunk();
        if (!cst) {
            return cst;
        }
    }
    std::vector<uint8_t> body;
    Status st = encode_attachment(attachment, opts_.compute_data_crc, body);
    if (!st) {
        return st;
    }
    const uint64_t rec_offset = pos_;
    st = write_record(RecordOpcode::kAttachment, body, true, false);
    if (!st) {
        return st;
    }
    AttachmentIndex ai;
    ai.offset = rec_offset;
    ai.length = pos_ - rec_offset;
    ai.log_time = attachment.log_time;
    ai.create_time = attachment.create_time;
    ai.data_size = static_cast<uint64_t>(attachment.data.size());
    ai.name = attachment.name;
    ai.media_type = attachment.media_type;
    attachment_indexes_.push_back(std::move(ai));
    ++stats_.attachment_count;
    return Status::Ok();
}

Status Writer::close() {
    if (file_ == nullptr) {
        return Status::Error("writer is not open");
    }

    if (opts_.use_chunks) {
        Status cst = flush_chunk();
        if (!cst) {
            abort();
            return cst;
        }
    }

    const uint32_t data_crc_val = opts_.compute_data_crc ? data_crc_.finalize() : 0U;
    std::vector<uint8_t> body;
    append_u32(body, data_crc_val);
    Status st = write_record(RecordOpcode::kDataEnd, body, false, false);
    if (!st) {
        abort();
        return st;
    }

    const uint64_t summary_start = pos_;
    summary_crc_.reset();
    std::vector<SummaryOffset> offsets;

    if (!schema_order_.empty()) {
        const uint64_t group_start = pos_;
        for (const uint16_t sid : schema_order_) {
            st = encode_schema(schemas_.at(sid), body);
            if (!st) {
                abort();
                return st;
            }
            st = write_record(RecordOpcode::kSchema, body, false, true);
            if (!st) {
                abort();
                return st;
            }
        }
        offsets.push_back(SummaryOffset{static_cast<uint8_t>(RecordOpcode::kSchema), group_start,
                                        pos_ - group_start});
    }

    if (!channel_order_.empty()) {
        const uint64_t group_start = pos_;
        for (const uint16_t cid : channel_order_) {
            st = encode_channel(channels_.at(cid), body);
            if (!st) {
                abort();
                return st;
            }
            st = write_record(RecordOpcode::kChannel, body, false, true);
            if (!st) {
                abort();
                return st;
            }
        }
        offsets.push_back(SummaryOffset{static_cast<uint8_t>(RecordOpcode::kChannel), group_start,
                                        pos_ - group_start});
    }

    if (!chunk_indexes_.empty()) {
        const uint64_t group_start = pos_;
        for (const auto& ci : chunk_indexes_) {
            st = encode_chunk_index(ci, body);
            if (!st) {
                abort();
                return st;
            }
            st = write_record(RecordOpcode::kChunkIndex, body, false, true);
            if (!st) {
                abort();
                return st;
            }
        }
        offsets.push_back(SummaryOffset{static_cast<uint8_t>(RecordOpcode::kChunkIndex),
                                        group_start, pos_ - group_start});
    }

    if (!attachment_indexes_.empty()) {
        const uint64_t group_start = pos_;
        for (const auto& ai : attachment_indexes_) {
            st = encode_attachment_index(ai, body);
            if (!st) {
                abort();
                return st;
            }
            st = write_record(RecordOpcode::kAttachmentIndex, body, false, true);
            if (!st) {
                abort();
                return st;
            }
        }
        offsets.push_back(SummaryOffset{static_cast<uint8_t>(RecordOpcode::kAttachmentIndex),
                                        group_start, pos_ - group_start});
    }

    if (!metadata_indexes_.empty()) {
        const uint64_t group_start = pos_;
        for (const auto& mi : metadata_indexes_) {
            st = encode_metadata_index(mi, body);
            if (!st) {
                abort();
                return st;
            }
            st = write_record(RecordOpcode::kMetadataIndex, body, false, true);
            if (!st) {
                abort();
                return st;
            }
        }
        offsets.push_back(SummaryOffset{static_cast<uint8_t>(RecordOpcode::kMetadataIndex),
                                        group_start, pos_ - group_start});
    }

    {
        const uint64_t stats_start = pos_;
        st = encode_statistics(stats_, body);
        if (!st) {
            abort();
            return st;
        }
        st = write_record(RecordOpcode::kStatistics, body, false, true);
        if (!st) {
            abort();
            return st;
        }
        offsets.push_back(SummaryOffset{static_cast<uint8_t>(RecordOpcode::kStatistics),
                                        stats_start, pos_ - stats_start});
    }

    const uint64_t summary_offset_start = pos_;
    for (const auto& so : offsets) {
        encode_summary_offset(so, body);
        st = write_record(RecordOpcode::kSummaryOffset, body, false, true);
        if (!st) {
            abort();
            return st;
        }
    }

    uint8_t footer_prefix[25];
    footer_prefix[0] = static_cast<uint8_t>(RecordOpcode::kFooter);
    encode_u64(footer_prefix + 1, kFooterBodyBytes);
    encode_u64(footer_prefix + 9, summary_start);
    encode_u64(footer_prefix + 17, summary_offset_start);
    st = write_raw(footer_prefix, sizeof(footer_prefix), false, true);
    if (!st) {
        abort();
        return st;
    }

    const uint32_t summary_crc_val = opts_.compute_summary_crc ? summary_crc_.finalize() : 0U;
    uint8_t crc_bytes[4];
    encode_u32(crc_bytes, summary_crc_val);
    st = write_raw(crc_bytes, sizeof(crc_bytes), false, false);
    if (!st) {
        abort();
        return st;
    }

    st = write_raw(kMagic.data(), kMagic.size(), false, false);
    if (!st) {
        abort();
        return st;
    }

    if (std::fflush(file_) != 0) {
        const std::string err = std::strerror(errno);
        abort();
        return Status::Error("fflush failed: " + err);
    }
    if (opts_.fsync_on_close) {
        const int fd = ::fileno(file_);
        if (fd >= 0 && ::fsync(fd) != 0 && errno != EINVAL) {
            const std::string err = std::strerror(errno);
            abort();
            return Status::Error("fsync failed: " + err);
        }
    }
    if (std::fclose(file_) != 0) {
        file_ = nullptr;
        if (opts_.atomic_partial) {
            std::error_code ec;
            std::filesystem::remove(write_path_, ec);
        }
        return Status::Error(std::string("fclose failed: ") + std::strerror(errno));
    }
    file_ = nullptr;

    if (opts_.verify_on_close) {
        Reader verifier;
        Status vst = verifier.open(write_path_, ReaderOptions{true, true});
        if (!vst) {
            if (opts_.atomic_partial) {
                std::error_code ec;
                std::filesystem::remove(write_path_, ec);
            }
            return Status::Error("post-write MCAP verification failed: " + vst.message);
        }
    }

    if (opts_.atomic_partial) {
        std::error_code ec;
        std::filesystem::rename(write_path_, final_path_, ec);
        if (ec) {
            std::filesystem::remove(write_path_, ec);
            return Status::Error("atomic rename failed: " + ec.message());
        }
        if (opts_.fsync_on_close) {
            fsync_parent_dir(final_path_);
        }
    }

    return Status::Ok();
}

Reader::~Reader() { close(); }

Reader::Reader(Reader&& other) noexcept
    : file_(other.file_), file_size_(other.file_size_), data_end_offset_(other.data_end_offset_),
      data_limit_(other.data_limit_), header_(std::move(other.header_)), footer_(other.footer_),
      data_end_(other.data_end_), statistics_(std::move(other.statistics_)),
      schemas_(std::move(other.schemas_)), channels_(std::move(other.channels_)),
      chunk_indexes_(std::move(other.chunk_indexes_)),
      attachments_(std::move(other.attachments_)),
      attachment_indexes_(std::move(other.attachment_indexes_)),
      metadata_(std::move(other.metadata_)),
      metadata_indexes_(std::move(other.metadata_indexes_)),
      summary_offsets_(std::move(other.summary_offsets_)) {
    other.file_ = nullptr;
    other.file_size_ = 0U;
    other.data_end_offset_ = 0U;
    other.data_limit_ = 0U;
}

Reader& Reader::operator=(Reader&& other) noexcept {
    if (this != &other) {
        close();
        file_ = other.file_;
        file_size_ = other.file_size_;
        data_end_offset_ = other.data_end_offset_;
        data_limit_ = other.data_limit_;
        header_ = std::move(other.header_);
        footer_ = other.footer_;
        data_end_ = other.data_end_;
        statistics_ = std::move(other.statistics_);
        schemas_ = std::move(other.schemas_);
        channels_ = std::move(other.channels_);
        chunk_indexes_ = std::move(other.chunk_indexes_);
        attachments_ = std::move(other.attachments_);
        attachment_indexes_ = std::move(other.attachment_indexes_);
        metadata_ = std::move(other.metadata_);
        metadata_indexes_ = std::move(other.metadata_indexes_);
        summary_offsets_ = std::move(other.summary_offsets_);
        other.file_ = nullptr;
        other.file_size_ = 0U;
        other.data_end_offset_ = 0U;
        other.data_limit_ = 0U;
    }
    return *this;
}

void Reader::close() noexcept {
    if (file_ != nullptr) {
        std::fclose(file_);
        file_ = nullptr;
    }
    file_size_ = 0U;
    data_end_offset_ = 0U;
    data_limit_ = 0U;
    header_ = Header{};
    footer_ = Footer{};
    data_end_ = DataEnd{};
    statistics_.reset();
    schemas_.clear();
    channels_.clear();
    chunk_indexes_.clear();
    attachments_.clear();
    attachment_indexes_.clear();
    metadata_.clear();
    metadata_indexes_.clear();
    summary_offsets_.clear();
}

Status Reader::read_at(uint64_t offset, uint8_t* dst, std::size_t len) const {
    if (file_ == nullptr) {
        return Status::Error("reader is not open");
    }
    if (offset > file_size_ || len > (file_size_ - offset)) {
        return Status::Error("unexpected EOF reading MCAP file");
    }
    if (len == 0U) {
        return Status::Ok();
    }
    Status st = fseek_u64(file_, offset);
    if (!st) {
        return st;
    }
    if (std::fread(dst, 1U, len, file_) != len) {
        return Status::Error("fread failed or hit EOF");
    }
    return Status::Ok();
}

Status Reader::open(const std::filesystem::path& path, const ReaderOptions& opts) {
    close();

    std::error_code ec;
    const auto sz = std::filesystem::file_size(path, ec);
    if (ec) {
        return Status::Error("failed to stat '" + path.string() + "': " + ec.message());
    }
    if (sz < kMagic.size() + kFooterRecordTotalBytes) {
        return Status::Error("file too small to be valid MCAP");
    }
    file_size_ = sz;

    file_ = std::fopen(path.c_str(), "rb");
    if (file_ == nullptr) {
        close();
        return Status::Error("failed to open '" + path.string() + "': " + std::strerror(errno));
    }
    std::setvbuf(file_, nullptr, _IOFBF, kIoBufferBytes);

    std::array<uint8_t, 8> magic_buf{};
    Status st = read_at(0U, magic_buf.data(), magic_buf.size());
    if (!st) {
        close();
        return st;
    }
    if (magic_buf != kMagic) {
        close();
        return Status::Error("invalid leading MCAP magic");
    }

    const uint64_t footer_offset = file_size_ - kFooterRecordTotalBytes;
    uint8_t footer_buf[kFooterRecordTotalBytes];
    st = read_at(footer_offset, footer_buf, sizeof(footer_buf));
    if (!st) {
        close();
        return st;
    }
    if (std::memcmp(footer_buf + 1 + 8 + kFooterBodyBytes, kMagic.data(), kMagic.size()) != 0) {
        close();
        return Status::Error("invalid trailing MCAP magic");
    }
    if (footer_buf[0] != static_cast<uint8_t>(RecordOpcode::kFooter) ||
        decode_u64(footer_buf + 1) != kFooterBodyBytes) {
        close();
        return Status::Error("invalid MCAP Footer record");
    }

    footer_.summary_start = decode_u64(footer_buf + 9);
    footer_.summary_offset_start = decode_u64(footer_buf + 17);
    footer_.summary_crc = decode_u32(footer_buf + 25);

    if (footer_.summary_start != 0U &&
        (footer_.summary_start < kMagic.size() || footer_.summary_start > footer_offset)) {
        close();
        return Status::Error("footer summary_start out of bounds");
    }
    if (footer_.summary_offset_start != 0U && (footer_.summary_offset_start < kMagic.size() ||
                                               footer_.summary_offset_start > footer_offset)) {
        close();
        return Status::Error("footer summary_offset_start out of bounds");
    }
    if (footer_.summary_start != 0U && footer_.summary_offset_start != 0U &&
        footer_.summary_offset_start < footer_.summary_start) {
        close();
        return Status::Error("footer summary_offset_start precedes summary_start");
    }

    if (opts.validate_crcs && footer_.summary_crc != 0U) {
        const uint64_t crc_start =
            (footer_.summary_start != 0U)
                ? footer_.summary_start
                : ((footer_.summary_offset_start != 0U) ? footer_.summary_offset_start
                                                        : footer_offset);
        const uint64_t crc_end = footer_offset + 25U;
        Crc32 crc;
        std::vector<uint8_t> chunk(kIoBufferBytes);
        uint64_t cur = crc_start;
        while (cur < crc_end) {
            const std::size_t n =
                static_cast<std::size_t>(std::min<uint64_t>(chunk.size(), crc_end - cur));
            st = read_at(cur, chunk.data(), n);
            if (!st) {
                close();
                return st;
            }
            crc.update(chunk.data(), n);
            cur += n;
        }
        if (crc.finalize() != footer_.summary_crc) {
            close();
            return Status::Error("MCAP summary CRC-32 mismatch");
        }
    }

    if (footer_.summary_start != 0U) {
        const uint64_t summary_end =
            (footer_.summary_offset_start != 0U) ? footer_.summary_offset_start : footer_offset;
        st = parse_summary_section(footer_.summary_start, summary_end);
        if (!st) {
            close();
            return st;
        }
    }
    if (footer_.summary_offset_start != 0U) {
        st = parse_summary_offset_section(footer_.summary_offset_start, footer_offset);
        if (!st) {
            close();
            return st;
        }
    }

    data_limit_ =
        (footer_.summary_start != 0U)
            ? footer_.summary_start
            : ((footer_.summary_offset_start != 0U) ? footer_.summary_offset_start : footer_offset);

    st = validate_and_locate_data_end(opts);
    if (!st) {
        close();
        return st;
    }
    return Status::Ok();
}

Status Reader::parse_summary_section(uint64_t summary_start, uint64_t summary_end) {
    uint64_t cur = summary_start;
    while (cur < summary_end) {
        if (summary_end - cur < 9U) {
            return Status::Error("truncated record header in Summary section");
        }
        uint8_t rh[9];
        Status st = read_at(cur, rh, sizeof(rh));
        if (!st) {
            return st;
        }
        const uint8_t op = rh[0];
        const uint64_t blen = decode_u64(rh + 1);
        cur += 9U;
        if (blen > summary_end - cur) {
            return Status::Error("Summary record length exceeds Summary section");
        }
        std::vector<uint8_t> body(static_cast<std::size_t>(blen));
        if (blen > 0U) {
            st = read_at(cur, body.data(), body.size());
            if (!st) {
                return st;
            }
        }
        cur += blen;

        if (op == static_cast<uint8_t>(RecordOpcode::kSchema)) {
            Schema s;
            st = decode_schema(body.data(), body.size(), s);
            if (!st) {
                return st;
            }
            schemas_[s.id] = std::move(s);
        } else if (op == static_cast<uint8_t>(RecordOpcode::kChannel)) {
            Channel ch;
            st = decode_channel(body.data(), body.size(), ch);
            if (!st) {
                return st;
            }
            channels_[ch.id] = std::move(ch);
        } else if (op == static_cast<uint8_t>(RecordOpcode::kChunkIndex)) {
            ChunkIndex ci;
            st = decode_chunk_index(body.data(), body.size(), ci);
            if (!st) {
                return st;
            }
            chunk_indexes_.push_back(std::move(ci));
        } else if (op == static_cast<uint8_t>(RecordOpcode::kAttachmentIndex)) {
            AttachmentIndex ai;
            st = decode_attachment_index(body.data(), body.size(), ai);
            if (!st) {
                return st;
            }
            attachment_indexes_.push_back(std::move(ai));
        } else if (op == static_cast<uint8_t>(RecordOpcode::kMetadataIndex)) {
            MetadataIndex mi;
            st = decode_metadata_index(body.data(), body.size(), mi);
            if (!st) {
                return st;
            }
            metadata_indexes_.push_back(std::move(mi));
        } else if (op == static_cast<uint8_t>(RecordOpcode::kStatistics)) {
            Statistics stats;
            st = decode_statistics(body.data(), body.size(), stats);
            if (!st) {
                return st;
            }
            statistics_ = std::move(stats);
        }
    }
    return Status::Ok();
}

Status Reader::parse_summary_offset_section(uint64_t offset_start, uint64_t offset_end) {
    uint64_t cur = offset_start;
    while (cur < offset_end) {
        if (offset_end - cur < 9U) {
            return Status::Error("truncated record header in SummaryOffset section");
        }
        uint8_t rh[9];
        Status st = read_at(cur, rh, sizeof(rh));
        if (!st) {
            return st;
        }
        const uint8_t op = rh[0];
        const uint64_t blen = decode_u64(rh + 1);
        cur += 9U;
        if (blen > offset_end - cur) {
            return Status::Error("SummaryOffset record length exceeds section");
        }
        std::vector<uint8_t> body(static_cast<std::size_t>(blen));
        if (blen > 0U) {
            st = read_at(cur, body.data(), body.size());
            if (!st) {
                return st;
            }
        }
        cur += blen;
        if (op != static_cast<uint8_t>(RecordOpcode::kSummaryOffset)) {
            return Status::Error("unexpected opcode in SummaryOffset section");
        }
        SummaryOffset so;
        st = decode_summary_offset(body.data(), body.size(), so);
        if (!st) {
            return st;
        }
        summary_offsets_.push_back(so);
    }
    return Status::Ok();
}

Status Reader::validate_and_locate_data_end(const ReaderOptions& opts) {
    uint64_t cur = kMagic.size();
    bool saw_header = false;
    bool saw_data_end = false;
    Crc32 crc;
    if (opts.validate_crcs) {
        crc.update(kMagic.data(), kMagic.size());
    }
    std::vector<uint8_t> buf(kIoBufferBytes);

    while (cur < data_limit_) {
        if (data_limit_ - cur < 9U) {
            return Status::Error("truncated record header in Data section");
        }
        uint8_t rh[9];
        Status st = read_at(cur, rh, sizeof(rh));
        if (!st) {
            return st;
        }
        const uint8_t op = rh[0];
        const uint64_t blen = decode_u64(rh + 1);

        if (!saw_header) {
            if (op != static_cast<uint8_t>(RecordOpcode::kHeader)) {
                return Status::Error("first MCAP record after magic is not Header");
            }
            if (blen > data_limit_ - (cur + 9U)) {
                return Status::Error("Header record length exceeds Data section");
            }
            std::vector<uint8_t> hbody(static_cast<std::size_t>(blen));
            if (blen > 0U) {
                st = read_at(cur + 9U, hbody.data(), hbody.size());
                if (!st) {
                    return st;
                }
            }
            st = decode_header(hbody.data(), hbody.size(), header_);
            if (!st) {
                return st;
            }
            saw_header = true;
            if (opts.validate_crcs) {
                crc.update(rh, sizeof(rh));
                crc.update(hbody.data(), hbody.size());
            }
            cur += 9U + blen;
            continue;
        }

        if (op == static_cast<uint8_t>(RecordOpcode::kDataEnd)) {
            if (blen != 4U || data_limit_ - (cur + 9U) < 4U) {
                return Status::Error("malformed DataEnd record");
            }
            uint8_t crc_bytes[4];
            st = read_at(cur + 9U, crc_bytes, sizeof(crc_bytes));
            if (!st) {
                return st;
            }
            data_end_.data_section_crc = decode_u32(crc_bytes);
            data_end_offset_ = cur;
            saw_data_end = true;
            if (cur + 13U != data_limit_) {
                return Status::Error("unexpected trailing bytes between DataEnd and Summary");
            }
            if (opts.validate_crcs && data_end_.data_section_crc != 0U) {
                if (crc.finalize() != data_end_.data_section_crc) {
                    return Status::Error("MCAP data section CRC-32 mismatch");
                }
            }
            break;
        }

        if (blen > data_limit_ - (cur + 9U)) {
            return Status::Error("Data record length exceeds Data section");
        }

        if (opts.validate_crcs) {
            crc.update(rh, sizeof(rh));
            uint64_t rem = blen;
            uint64_t rpos = cur + 9U;
            while (rem > 0U) {
                const std::size_t n = static_cast<std::size_t>(std::min<uint64_t>(buf.size(), rem));
                st = read_at(rpos, buf.data(), n);
                if (!st) {
                    return st;
                }
                crc.update(buf.data(), n);
                rpos += n;
                rem -= n;
            }
        }

        if ((op == static_cast<uint8_t>(RecordOpcode::kSchema) ||
             op == static_cast<uint8_t>(RecordOpcode::kChannel) ||
             op == static_cast<uint8_t>(RecordOpcode::kMetadata)) &&
            blen <= 16U * 1024U * 1024U) {
            std::vector<uint8_t> body(static_cast<std::size_t>(blen));
            if (blen > 0U) {
                st = read_at(cur + 9U, body.data(), body.size());
                if (!st) {
                    return st;
                }
            }
            if (op == static_cast<uint8_t>(RecordOpcode::kSchema)) {
                Schema s;
                st = decode_schema(body.data(), body.size(), s);
                if (!st) {
                    return st;
                }
                schemas_[s.id] = std::move(s);
            } else if (op == static_cast<uint8_t>(RecordOpcode::kChannel)) {
                Channel ch;
                st = decode_channel(body.data(), body.size(), ch);
                if (!st) {
                    return st;
                }
                channels_[ch.id] = std::move(ch);
            } else {
                Metadata meta;
                st = decode_metadata(body.data(), body.size(), meta);
                if (!st) {
                    return st;
                }
                metadata_.push_back(std::move(meta));
            }
        } else if (op == static_cast<uint8_t>(RecordOpcode::kAttachment) &&
                   blen <= 64U * 1024U * 1024U) {
            std::vector<uint8_t> body(static_cast<std::size_t>(blen));
            if (blen > 0U) {
                st = read_at(cur + 9U, body.data(), body.size());
                if (!st) {
                    return st;
                }
            }
            Attachment att;
            st = decode_attachment(body.data(), body.size(), opts.validate_crcs, att);
            if (!st) {
                return st;
            }
            attachments_.push_back(std::move(att));
        }

        cur += 9U + blen;
    }

    if (!saw_header) {
        return Status::Error("missing MCAP Header record");
    }
    if (!saw_data_end) {
        if (opts.require_data_end) {
            return Status::Error("missing MCAP DataEnd record");
        }
        data_end_offset_ = data_limit_;
    }
    return Status::Ok();
}

Status Reader::process_record_bytes(uint8_t opcode, const uint8_t* body, std::size_t body_len,
                                    const MessageCallback* cb, const ReadFilter& filter,
                                    bool& keep_going) const {
    keep_going = true;
    if (opcode == static_cast<uint8_t>(RecordOpcode::kSchema)) {
        Schema s;
        Status st = decode_schema(body, body_len, s);
        if (!st) {
            return st;
        }
        schemas_[s.id] = std::move(s);
        return Status::Ok();
    }
    if (opcode == static_cast<uint8_t>(RecordOpcode::kChannel)) {
        Channel ch;
        Status st = decode_channel(body, body_len, ch);
        if (!st) {
            return st;
        }
        channels_[ch.id] = std::move(ch);
        return Status::Ok();
    }
    if (opcode == static_cast<uint8_t>(RecordOpcode::kMessage)) {
        Message msg;
        Status st = decode_message(body, body_len, msg);
        if (!st) {
            return st;
        }
        auto ch_it = channels_.find(msg.channel_id);
        if (ch_it == channels_.end()) {
            return Status::Error("Message references unknown channel id " +
                                 std::to_string(msg.channel_id));
        }
        const Channel& ch = ch_it->second;
        if (!filter.topics.empty() && filter.topics.find(ch.topic) == filter.topics.end()) {
            return Status::Ok();
        }
        const uint64_t ts = filter.use_publish_time ? msg.publish_time : msg.log_time;
        if (filter.start_time_ns.has_value() && ts < *filter.start_time_ns) {
            return Status::Ok();
        }
        if (filter.end_time_ns.has_value() && ts > *filter.end_time_ns) {
            return Status::Ok();
        }
        const Schema* schema_ptr = nullptr;
        if (ch.schema_id != 0U) {
            auto s_it = schemas_.find(ch.schema_id);
            if (s_it != schemas_.end()) {
                schema_ptr = &s_it->second;
            }
        }
        if (cb != nullptr && !(*cb)(msg, ch, schema_ptr)) {
            keep_going = false;
        }
        return Status::Ok();
    }
    if (opcode == static_cast<uint8_t>(RecordOpcode::kChunk)) {
        std::vector<uint8_t> records;
        Status cst = decompress_and_verify_chunk(body, body_len, records);
        if (!cst) {
            return cst;
        }
        std::size_t off = 0U;
        while (off < records.size()) {
            if (records.size() - off < 9U) {
                return Status::Error("truncated record inside Chunk");
            }
            const uint8_t inner_op = records[off];
            const uint64_t inner_len = decode_u64(records.data() + off + 1U);
            off += 9U;
            if (inner_len > records.size() - off) {
                return Status::Error("inner Chunk record length out of bounds");
            }
            Status st =
                process_record_bytes(inner_op, records.data() + off,
                                     static_cast<std::size_t>(inner_len), cb, filter, keep_going);
            if (!st || !keep_going) {
                return st;
            }
            off += static_cast<std::size_t>(inner_len);
        }
    }
    return Status::Ok();
}

Status Reader::read_messages(const MessageCallback& cb, const ReadFilter& filter) const {
    if (file_ == nullptr) {
        return Status::Error("reader is not open");
    }
    uint64_t cur = kMagic.size();
    std::vector<uint8_t> body;
    while (cur < data_end_offset_) {
        if (data_end_offset_ - cur < 9U) {
            return Status::Error("truncated record header in Data section");
        }
        uint8_t rh[9];
        Status st = read_at(cur, rh, sizeof(rh));
        if (!st) {
            return st;
        }
        const uint8_t op = rh[0];
        const uint64_t blen = decode_u64(rh + 1);
        cur += 9U;
        if (blen > data_end_offset_ - cur) {
            return Status::Error("record length exceeds DataEnd offset");
        }
        if (blen > std::numeric_limits<std::size_t>::max()) {
            return Status::Error("record exceeds addressable memory");
        }
        if (op == static_cast<uint8_t>(RecordOpcode::kHeader) ||
            op == static_cast<uint8_t>(RecordOpcode::kDataEnd) ||
            op == static_cast<uint8_t>(RecordOpcode::kMessageIndex) ||
            op == static_cast<uint8_t>(RecordOpcode::kAttachment) ||
            op == static_cast<uint8_t>(RecordOpcode::kMetadata)) {
            cur += blen;
            continue;
        }
        body.resize(static_cast<std::size_t>(blen));
        if (blen > 0U) {
            st = read_at(cur, body.data(), body.size());
            if (!st) {
                return st;
            }
        }
        cur += blen;

        bool keep_going = true;
        st = process_record_bytes(op, body.data(), body.size(), &cb, filter, keep_going);
        if (!st) {
            return st;
        }
        if (!keep_going) {
            break;
        }
    }
    return Status::Ok();
}

Status Reader::open_stream(MessageStream& stream) const {
    if (file_ == nullptr) {
        return Status::Error("reader is not open");
    }
    stream.offset_ = kMagic.size();
    stream.chunk_buf_.clear();
    stream.chunk_pos_ = 0U;
    stream.in_chunk_ = false;
    stream.eof_ = false;
    return Status::Ok();
}

Status Reader::next(MessageStream& stream, Message& out_msg, const Channel*& out_channel,
                    const Schema*& out_schema, bool& has_more) const {
    has_more = false;
    out_channel = nullptr;
    out_schema = nullptr;
    if (file_ == nullptr) {
        return Status::Error("reader is not open");
    }
    if (stream.eof_) {
        return Status::Ok();
    }

    auto handle_msg = [&](const uint8_t* body, std::size_t len) -> Status {
        Status st = decode_message(body, len, out_msg);
        if (!st) {
            return st;
        }
        auto ch_it = channels_.find(out_msg.channel_id);
        if (ch_it == channels_.end()) {
            return Status::Error("Message references unknown channel id " +
                                 std::to_string(out_msg.channel_id));
        }
        out_channel = &ch_it->second;
        if (out_channel->schema_id != 0U) {
            auto s_it = schemas_.find(out_channel->schema_id);
            if (s_it != schemas_.end()) {
                out_schema = &s_it->second;
            }
        }
        has_more = true;
        return Status::Ok();
    };

    std::vector<uint8_t> body;
    while (true) {
        if (stream.in_chunk_) {
            while (stream.chunk_pos_ < stream.chunk_buf_.size()) {
                if (stream.chunk_buf_.size() - stream.chunk_pos_ < 9U) {
                    return Status::Error("truncated record inside Chunk");
                }
                const uint8_t inner_op = stream.chunk_buf_[stream.chunk_pos_];
                const uint64_t inner_len =
                    decode_u64(stream.chunk_buf_.data() + stream.chunk_pos_ + 1U);
                stream.chunk_pos_ += 9U;
                if (inner_len > stream.chunk_buf_.size() - stream.chunk_pos_) {
                    return Status::Error("inner Chunk record length out of bounds");
                }
                const uint8_t* inner_body = stream.chunk_buf_.data() + stream.chunk_pos_;
                stream.chunk_pos_ += static_cast<std::size_t>(inner_len);

                if (inner_op == static_cast<uint8_t>(RecordOpcode::kSchema)) {
                    Schema s;
                    Status st = decode_schema(inner_body, static_cast<std::size_t>(inner_len), s);
                    if (!st) {
                        return st;
                    }
                    schemas_[s.id] = std::move(s);
                } else if (inner_op == static_cast<uint8_t>(RecordOpcode::kChannel)) {
                    Channel ch;
                    Status st = decode_channel(inner_body, static_cast<std::size_t>(inner_len), ch);
                    if (!st) {
                        return st;
                    }
                    channels_[ch.id] = std::move(ch);
                } else if (inner_op == static_cast<uint8_t>(RecordOpcode::kMessage)) {
                    return handle_msg(inner_body, static_cast<std::size_t>(inner_len));
                }
            }
            stream.in_chunk_ = false;
            stream.chunk_buf_.clear();
            stream.chunk_pos_ = 0U;
        }

        if (stream.offset_ >= data_end_offset_) {
            stream.eof_ = true;
            return Status::Ok();
        }
        if (data_end_offset_ - stream.offset_ < 9U) {
            return Status::Error("truncated record header in Data section");
        }
        uint8_t rh[9];
        Status st = read_at(stream.offset_, rh, sizeof(rh));
        if (!st) {
            return st;
        }
        const uint8_t op = rh[0];
        const uint64_t blen = decode_u64(rh + 1);
        stream.offset_ += 9U;
        if (blen > data_end_offset_ - stream.offset_) {
            return Status::Error("record length exceeds DataEnd offset");
        }
        if (op == static_cast<uint8_t>(RecordOpcode::kHeader) ||
            op == static_cast<uint8_t>(RecordOpcode::kDataEnd) ||
            op == static_cast<uint8_t>(RecordOpcode::kMessageIndex) ||
            op == static_cast<uint8_t>(RecordOpcode::kAttachment) ||
            op == static_cast<uint8_t>(RecordOpcode::kMetadata)) {
            stream.offset_ += blen;
            continue;
        }
        body.resize(static_cast<std::size_t>(blen));
        if (blen > 0U) {
            st = read_at(stream.offset_, body.data(), body.size());
            if (!st) {
                return st;
            }
        }
        stream.offset_ += blen;

        if (op == static_cast<uint8_t>(RecordOpcode::kSchema)) {
            Schema s;
            st = decode_schema(body.data(), body.size(), s);
            if (!st) {
                return st;
            }
            schemas_[s.id] = std::move(s);
        } else if (op == static_cast<uint8_t>(RecordOpcode::kChannel)) {
            Channel ch;
            st = decode_channel(body.data(), body.size(), ch);
            if (!st) {
                return st;
            }
            channels_[ch.id] = std::move(ch);
        } else if (op == static_cast<uint8_t>(RecordOpcode::kMessage)) {
            return handle_msg(body.data(), body.size());
        } else if (op == static_cast<uint8_t>(RecordOpcode::kChunk)) {
            Status cst = decompress_and_verify_chunk(body.data(), body.size(), stream.chunk_buf_);
            if (!cst) {
                return cst;
            }
            stream.chunk_pos_ = 0U;
            stream.in_chunk_ = true;
        }
    }
}

Status parse_record_profile_yaml(std::string_view content, RecordProfile& out) {
    out = RecordProfile{};
    bool in_topics = false;
    std::size_t line_no = 0U;
    std::size_t pos = 0U;

    while (pos <= content.size()) {
        const std::size_t nl = content.find('\n', pos);
        const std::string_view raw_line =
            (nl == std::string_view::npos) ? content.substr(pos) : content.substr(pos, nl - pos);
        ++line_no;
        pos = (nl == std::string_view::npos) ? content.size() + 1U : nl + 1U;

        const std::string_view no_comment = strip_comment(raw_line);
        std::size_t indent = 0U;
        while (indent < no_comment.size() && no_comment[indent] == ' ') {
            ++indent;
        }
        if (indent < no_comment.size() && no_comment[indent] == '\t') {
            return Status::Error("tabs are not allowed in profile YAML at line " +
                                 std::to_string(line_no));
        }
        const std::string_view clean = trim(no_comment);
        if (clean.empty()) {
            continue;
        }

        if (indent == 0U && clean.front() != '-') {
            in_topics = false;
            const std::size_t colon = clean.find(':');
            if (colon == std::string_view::npos) {
                return Status::Error("expected 'key: value' at line " + std::to_string(line_no));
            }
            const std::string_view key = trim(clean.substr(0U, colon));
            const std::string_view val = trim(clean.substr(colon + 1U));
            if (key == "topics") {
                if (!val.empty() && val != "[]") {
                    return Status::Error("'topics' must introduce a YAML list at line " +
                                         std::to_string(line_no));
                }
                in_topics = (val.empty());
            } else if (key == "max_queue_bytes") {
                uint64_t v = 0U;
                if (!parse_strict_u64(val, v)) {
                    return Status::Error("invalid max_queue_bytes at line " +
                                         std::to_string(line_no));
                }
                out.max_queue_bytes = v;
            } else if (key == "split_bytes") {
                uint64_t v = 0U;
                if (!parse_strict_u64(val, v)) {
                    return Status::Error("invalid split_bytes at line " + std::to_string(line_no));
                }
                out.split_bytes = v;
            } else if (key == "event_before_sec") {
                double v = 0.0;
                if (!parse_strict_nonneg_double(val, v)) {
                    return Status::Error("invalid event_before_sec at line " +
                                         std::to_string(line_no));
                }
                out.event_before_sec = v;
            } else if (key == "event_after_sec") {
                double v = 0.0;
                if (!parse_strict_nonneg_double(val, v)) {
                    return Status::Error("invalid event_after_sec at line " +
                                         std::to_string(line_no));
                }
                out.event_after_sec = v;
            } else if (key == "trigger_topic") {
                std::string v;
                if (!unquote_yaml_scalar(val, v) || v.empty()) {
                    return Status::Error("invalid trigger_topic at line " +
                                         std::to_string(line_no));
                }
                out.trigger_topic = std::move(v);
            } else {
                return Status::Error("unknown profile key '" + std::string(key) + "' at line " +
                                     std::to_string(line_no));
            }
            continue;
        }

        if (!in_topics) {
            return Status::Error("unexpected indented line outside 'topics:' at line " +
                                 std::to_string(line_no));
        }

        if (clean.front() == '-') {
            if (clean.size() > 1U && clean[1] != ' ' && clean[1] != '{') {
                return Status::Error("malformed list item '-' at line " + std::to_string(line_no));
            }
            out.topics.emplace_back();
            const std::string_view rest = trim(clean.substr(1U));
            if (rest.empty()) {
                continue;
            }
            if (rest.front() == '{') {
                Status st = parse_flow_topic_map(rest, out.topics.back(), line_no);
                if (!st) {
                    return st;
                }
            } else {
                const std::size_t colon = rest.find(':');
                if (colon == std::string_view::npos) {
                    return Status::Error("expected 'key: value' after '-' at line " +
                                         std::to_string(line_no));
                }
                Status st = assign_topic_field(out.topics.back(), trim(rest.substr(0U, colon)),
                                               trim(rest.substr(colon + 1U)), line_no);
                if (!st) {
                    return st;
                }
            }
        } else {
            if (out.topics.empty()) {
                return Status::Error("topic property before any '-' item at line " +
                                     std::to_string(line_no));
            }
            const std::size_t colon = clean.find(':');
            if (colon == std::string_view::npos) {
                return Status::Error("expected 'key: value' at line " + std::to_string(line_no));
            }
            Status st = assign_topic_field(out.topics.back(), trim(clean.substr(0U, colon)),
                                           trim(clean.substr(colon + 1U)), line_no);
            if (!st) {
                return st;
            }
        }
    }

    for (std::size_t i = 0U; i < out.topics.size(); ++i) {
        if (out.topics[i].name.empty()) {
            return Status::Error("topic entry #" + std::to_string(i + 1U) + " is missing 'name'");
        }
    }
    return Status::Ok();
}

Status load_record_profile_yaml(const std::filesystem::path& path, RecordProfile& out) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (f == nullptr) {
        return Status::Error("failed to open profile '" + path.string() +
                             "': " + std::strerror(errno));
    }
    std::string buf;
    char tmp[4096];
    while (true) {
        const std::size_t n = std::fread(tmp, 1U, sizeof(tmp), f);
        if (n > 0U) {
            buf.append(tmp, n);
        }
        if (n < sizeof(tmp)) {
            if (std::ferror(f)) {
                std::fclose(f);
                return Status::Error("error reading profile '" + path.string() + "'");
            }
            break;
        }
    }
    std::fclose(f);
    return parse_record_profile_yaml(buf, out);
}

} // namespace vbi::mcap
